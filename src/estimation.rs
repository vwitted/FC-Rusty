// estimation.rs — Linear 8-state position/velocity Kalman filter
//
// State:   x = [px, py, pz, vx, vy, vz, b, gd]
//          px..vz  NED position (m) and velocity (m/s)
//          b       baro altitude error, m: the baro reads (-pz + b), so a
//                  positive b means the baro reads HIGH
//          gd      NED down-coordinate of the ground below the vehicle, m
//                  (positive = ground below the origin); height above
//                  ground is gd - pz
// Input:   u = [ax, ay, az]                (m/s², world NED kinematic accel)
// Measure: z_gps   = [px, py, pz]          (NED position, m)
//          z_baro  = -pz + b               (altitude positive up, m)
//          z_range = gd - pz               (vertical height above ground, m)
//
// b and gd are decoupled from the kinematic states unless their process
// noise and initial variance are non-zero or a range is fused. With the
// default zero baro-bias noise, b stays exactly 0 and the filter is the
// 6-state filter it replaced.
//
// The attitude solution lives *outside* this filter — the MEKF
// (attitude_mekf.rs) provides it, so by the time the caller asks this KF
// to predict, it has already rotated the body-frame specific force into
// the world frame and added gravity. That reduction makes the position filter **linear**, which
// is both cheap enough to run every PID tick and well-conditioned for
// fixed-gain firmware use.
//
// Dynamics (constant-accel-between-samples):
//     p_{k+1} = p_k + v_k·dt + ½·a_k·dt²
//     v_{k+1} = v_k +            a_k·dt
//
//     F = [ I₃   dt·I₃ ]        G = [ ½dt²·I₃ ]
//         [ 0    I₃   ]             [  dt·I₃  ]
//
// Process noise is the CWNA (continuous white-noise acceleration) model
// with spectral density σ_a²:
//     Q = σ_a² · [ ¼dt⁴·I₃   ½dt³·I₃ ]
//                [ ½dt³·I₃     dt²·I₃ ]
//
// b and gd are random walks (identity in F):
//     Q_b  = baro_bias_rw² · dt
//     Q_gd = terrain_sigma_per_sqrt_m² · |v_horizontal| · dt
// so the ground estimate loosens with distance travelled, not with time:
// hovering over one spot, the ground below does not change.
//
// Joseph-form updates are not used (we're f32 fixed-dimension, not
// quadruple-product-deep), but covariance symmetry is enforced after
// each update for numerical hygiene.

use nalgebra::{Matrix3, SMatrix, SVector, Vector2, Vector3};

/// Full state length.
pub const KF_NX: usize = 8;
/// Kinematic states [px, py, pz, vx, vy, vz].
pub const KF_NKIN: usize = 6;
/// Index of the baro altitude error.
pub const IDX_BARO_BIAS: usize = 6;
/// Index of the ground down-coordinate.
pub const IDX_GROUND_D: usize = 7;
/// Cap on the ground variance, m². Without range fusion it grows with
/// distance and is otherwise unused; the cap keeps it finite.
const GROUND_VAR_MAX: f32 = 1.0e6;

/// Noise parameters for `PosKf`. One definition shared by the firmware's
/// `pos_kf_task` and the host evaluation loop (`sim::est_eval`), so a value
/// tuned in simulation is the value that flies.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PosKfParams {
    /// Process-noise spectral density on acceleration (m²/s³ as σ, m/s²).
    /// Loose enough to track gust transients without treating baro noise
    /// as truth.
    pub sigma_a: f32,
    /// Base 1σ GPS horizontal position noise (m), before HDOP scaling.
    pub sigma_gps_h: f32,
    /// Base 1σ GPS vertical position noise (m), before HDOP scaling.
    pub sigma_gps_v: f32,
    /// 1σ baro altitude noise (m): SPL06/DPS310 at 1x OSR plus headroom.
    pub sigma_baro: f32,
    /// Process-noise σ (m/s²) for a predict step that coasts on zero
    /// acceleration because the accelerometer window clipped. Large, so
    /// baro and GPS carry the state; at the normal σ_a a coasting filter is
    /// too confident to follow the aircraft and the altitude loop goes
    /// unstable (measured: 4/4 diverged at 2 m/s², 0/4 from 12 to 24).
    pub coast_sigma_a: f32,
    /// Baro-error random walk, m/√s. 0 freezes b at 0 (baro taken as
    /// unbiased, the 6-state behaviour).
    pub baro_bias_rw: f32,
    /// Initial 1σ of the baro error, m.
    pub baro_bias_init_sigma: f32,
    /// Ground-height random walk per metre travelled horizontally, m/√m.
    pub terrain_sigma_per_sqrt_m: f32,
}

impl PosKfParams {
    /// What `pos_kf_task` in main.rs constructs.
    pub const FIRMWARE: PosKfParams = PosKfParams {
        sigma_a: 0.5,
        sigma_gps_h: 2.0,
        sigma_gps_v: 5.0,
        sigma_baro: 0.3,
        coast_sigma_a: 16.0,
        // Range fusion, ITERATIONS.md row 24. Only takes effect while
        // ranges are fused (RangeFusionParams::live_s).
        baro_bias_rw: 0.03,
        baro_bias_init_sigma: 0.0,
        terrain_sigma_per_sqrt_m: 0.15,
    };
}

impl Default for PosKfParams {
    fn default() -> Self {
        Self::FIRMWARE
    }
}

/// Rangefinder fusion settings, shared by `pos_kf_task` and the host
/// evaluation loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeFusionParams {
    /// Innovation gate, in innovation standard deviations.
    pub gate_sigma: f32,
    /// Consecutive gate failures that agree with each other (implied
    /// ground within `reseed_agree_m`) before the ground estimate is
    /// re-seeded from the range, treating the change as a terrain step.
    pub reseed_count: u8,
    pub reseed_agree_m: f32,
    /// The baro error accrues process noise only while a range was fused
    /// within this many seconds. Without a rangefinder the baro error
    /// stays frozen.
    pub live_s: f32,
    /// Assumed measurement-to-delivery latency, s. R is inflated by
    /// (vz * latency)^2 instead of delay-compensating the update.
    pub latency_s: f32,
    /// Ranges whose boresight is more than this far from vertical are not
    /// fused, deg.
    pub max_tilt_deg: f32,
}

impl RangeFusionParams {
    pub const FIRMWARE: RangeFusionParams = RangeFusionParams {
        gate_sigma: 5.0,
        reseed_count: 3,
        reseed_agree_m: 1.5,
        live_s: 5.0,
        latency_s: 0.25,
        max_tilt_deg: 30.0,
    };
}

/// Vertical height above ground from a slant range. `q_body_to_ned` is
/// [w, x, y, z]; `boresight_body` is the unit boresight in the FRD body
/// frame ([0, 0, 1] for a downward mount). Returns (vertical, cos of the
/// boresight angle from vertical), or None beyond `max_tilt_deg`.
pub fn range_to_vertical(
    slant_m: f32,
    q_body_to_ned: [f32; 4],
    boresight_body: [f32; 3],
    max_tilt_deg: f32,
) -> Option<(f32, f32)> {
    let [w, x, y, z] = q_body_to_ned;
    let [bx, by, bz] = boresight_body;
    // Down component of R(q)·b: third row of the rotation matrix.
    let down = 2.0 * (x * z - w * y) * bx
        + 2.0 * (y * z + w * x) * by
        + (1.0 - 2.0 * (x * x + y * y)) * bz;
    if down < libm::cosf(max_tilt_deg * core::f32::consts::PI / 180.0) {
        return None;
    }
    Some((slant_m * down, down))
}

/// Outcome of one `PosKf::update_range` call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeFuse {
    Fused,
    /// Outside the gate; ignored.
    Rejected,
    /// Outside the gate for `reseed_count` agreeing samples: the ground
    /// estimate was re-seeded from the range.
    Reseeded,
}

/// Linear position/velocity Kalman filter.
pub struct PosKf {
    /// State estimate [px, py, pz, vx, vy, vz, b, gd] (see file header).
    pub x: SVector<f32, KF_NX>,
    /// State covariance.
    pub p_cov: SMatrix<f32, KF_NX, KF_NX>,

    /// Process-noise spectral density on acceleration (m²/s³).
    sigma_a: f32,
    /// 1σ GPS horizontal position noise (m).
    sigma_gps_h: f32,
    /// 1σ GPS vertical position noise (m). Usually larger than horizontal.
    sigma_gps_v: f32,
    /// 1σ baro altitude noise (m).
    sigma_baro: f32,
    /// Baro-error random walk, m/√s.
    baro_bias_rw: f32,
    /// Ground-height random walk per metre travelled, m/√m.
    terrain_sigma_per_sqrt_m: f32,
    /// Seconds since a range was last fused (infinite before the first).
    range_age_s: f32,
    /// How long after a fused range the baro error keeps accruing noise.
    range_live_s: f32,
    /// Consecutive agreeing gate failures, and the ground they imply.
    range_fail_run: u8,
    range_fail_ground: f32,
}

impl PosKf {
    /// Create a filter seeded at a known position with tight velocity
    /// uncertainty. Typical use is to call `new_at(...)` with the
    /// take-off position and let the sensors dial the estimate in.
    pub fn new_at(
        position_ned: [f32; 3],
        sigma_a: f32,
        sigma_gps_h: f32,
        sigma_gps_v: f32,
        sigma_baro: f32,
    ) -> Self {
        let mut x = SVector::<f32, KF_NX>::zeros();
        x[0] = position_ned[0];
        x[1] = position_ned[1];
        x[2] = position_ned[2];

        // Moderate initial position uncertainty, small velocity uncertainty.
        // The GPS will dominate the position variance within a few fixes.
        let mut p_cov = SMatrix::<f32, KF_NX, KF_NX>::zeros();
        p_cov[(0, 0)] = 4.0; // 2 m σ
        p_cov[(1, 1)] = 4.0;
        p_cov[(2, 2)] = 4.0;
        p_cov[(3, 3)] = 0.25; // 0.5 m/s σ
        p_cov[(4, 4)] = 0.25;
        p_cov[(5, 5)] = 0.25;
        // b: exactly 0 and frozen (no noise). gd: the ground is taken to
        // be at the origin's height (the origin is set on the ground at
        // arm) with zero variance; it only loosens with distance.

        Self {
            x,
            p_cov,
            sigma_a,
            sigma_gps_h,
            sigma_gps_v,
            sigma_baro,
            baro_bias_rw: 0.0,
            terrain_sigma_per_sqrt_m: PosKfParams::FIRMWARE.terrain_sigma_per_sqrt_m,
            range_age_s: f32::INFINITY,
            range_live_s: RangeFusionParams::FIRMWARE.live_s,
            range_fail_run: 0,
            range_fail_ground: 0.0,
        }
    }

    /// `new_at` with the noise figures taken from a `PosKfParams`.
    pub fn with_params(position_ned: [f32; 3], p: &PosKfParams) -> Self {
        let mut kf =
            Self::new_at(position_ned, p.sigma_a, p.sigma_gps_h, p.sigma_gps_v, p.sigma_baro);
        kf.baro_bias_rw = p.baro_bias_rw;
        kf.terrain_sigma_per_sqrt_m = p.terrain_sigma_per_sqrt_m;
        kf.p_cov[(IDX_BARO_BIAS, IDX_BARO_BIAS)] = p.baro_bias_init_sigma * p.baro_bias_init_sigma;
        kf
    }

    /// Current best kinematic estimate [px, py, pz, vx, vy, vz].
    pub fn state(&self) -> [f32; KF_NKIN] {
        [self.x[0], self.x[1], self.x[2], self.x[3], self.x[4], self.x[5]]
    }

    /// Estimated baro altitude error, m (positive: baro reads high).
    pub fn baro_bias(&self) -> f32 {
        self.x[IDX_BARO_BIAS]
    }

    /// Estimated height above the ground, m, and its 1σ.
    pub fn height_above_ground(&self) -> (f32, f32) {
        let (z, g) = (2, IDX_GROUND_D);
        let var = self.p_cov[(g, g)] + self.p_cov[(z, z)] - 2.0 * self.p_cov[(g, z)];
        (self.x[g] - self.x[z], libm::sqrtf(var.max(0.0)))
    }

    /// Altitude in the "positive-up" convention used by the altitude
    /// controller.
    pub fn altitude_up(&self) -> f32 {
        -self.x[2]
    }

    /// Vertical velocity in the "positive-up" convention.
    pub fn vz_up(&self) -> f32 {
        -self.x[5]
    }

    /// Horizontal ground speed (m/s).
    pub fn ground_speed(&self) -> f32 {
        libm::sqrtf(self.x[3] * self.x[3] + self.x[4] * self.x[4])
    }

    /// Predict step. `accel_world_ned` is the current kinematic
    /// acceleration in the world frame — the caller is responsible
    /// for rotating body-frame specific force by the attitude and
    /// adding gravity before calling this.
    pub fn predict(&mut self, accel_world_ned: [f32; 3], dt: f32) {
        self.predict_with_sigma(accel_world_ned, dt, self.sigma_a);
    }

    /// `predict` with a per-call process-noise σ (m/s²). For steps whose
    /// acceleration input is known to be poor -- coasting on zero through
    /// an accelerometer fault -- so the covariance admits it and the
    /// position updates regain authority.
    pub fn predict_with_sigma(&mut self, accel_world_ned: [f32; 3], dt: f32, sigma_a: f32) {
        // --- State mean: x ← F·x + G·u ---
        let ax = accel_world_ned[0];
        let ay = accel_world_ned[1];
        let az = accel_world_ned[2];

        let px = self.x[0] + self.x[3] * dt + 0.5 * ax * dt * dt;
        let py = self.x[1] + self.x[4] * dt + 0.5 * ay * dt * dt;
        let pz = self.x[2] + self.x[5] * dt + 0.5 * az * dt * dt;
        let vx = self.x[3] + ax * dt;
        let vy = self.x[4] + ay * dt;
        let vz = self.x[5] + az * dt;

        self.x[0] = px;
        self.x[1] = py;
        self.x[2] = pz;
        self.x[3] = vx;
        self.x[4] = vy;
        self.x[5] = vz;

        // --- Covariance: P ← F·P·F^T + Q ---
        // Exploit the block structure to avoid building the full 6×6
        // F matrix. Partition P into 3×3 blocks:
        //   P = [ Ppp  Ppv ]
        //       [ Pvp  Pvv ]
        // With F = [ I dt·I; 0 I ]:
        //   Ppp' = Ppp + dt·(Pvp + Ppv) + dt²·Pvv
        //   Ppv' = Ppv + dt·Pvv
        //   Pvp' = Pvp + dt·Pvv
        //   Pvv' = Pvv
        let ppp = self.p_cov.fixed_view::<3, 3>(0, 0).into_owned();
        let ppv = self.p_cov.fixed_view::<3, 3>(0, 3).into_owned();
        let pvp = self.p_cov.fixed_view::<3, 3>(3, 0).into_owned();
        let pvv = self.p_cov.fixed_view::<3, 3>(3, 3).into_owned();

        let ppp_new: Matrix3<f32> = ppp + dt * (pvp + ppv) + dt * dt * pvv;
        let ppv_new: Matrix3<f32> = ppv + dt * pvv;
        let pvp_new: Matrix3<f32> = pvp + dt * pvv;
        let pvv_new: Matrix3<f32> = pvv;

        self.p_cov.fixed_view_mut::<3, 3>(0, 0).copy_from(&ppp_new);
        self.p_cov.fixed_view_mut::<3, 3>(0, 3).copy_from(&ppv_new);
        self.p_cov.fixed_view_mut::<3, 3>(3, 0).copy_from(&pvp_new);
        self.p_cov.fixed_view_mut::<3, 3>(3, 3).copy_from(&pvv_new);

        // Cross terms with b and gd (identity in F): only the position
        // rows change, Ppe' = Ppe + dt·Pve, and the transpose. Zero while
        // b and gd are decoupled, so the 6-state result is unchanged.
        for e in KF_NKIN..KF_NX {
            for i in 0..3 {
                let v = self.p_cov[(i, e)] + dt * self.p_cov[(i + 3, e)];
                self.p_cov[(i, e)] = v;
                self.p_cov[(e, i)] = v;
            }
        }

        // --- CWNA process noise ---
        //   Qpp = σ_a²·¼·dt⁴·I   Qpv = σ_a²·½·dt³·I
        //   Qvp = σ_a²·½·dt³·I   Qvv = σ_a²·    dt²·I
        let s = sigma_a * sigma_a;
        let q_pp = 0.25 * dt * dt * dt * dt * s;
        let q_pv = 0.5 * dt * dt * dt * s;
        let q_vv = dt * dt * s;

        for i in 0..3 {
            self.p_cov[(i, i)] += q_pp;
            self.p_cov[(i + 3, i + 3)] += q_vv;
            self.p_cov[(i, i + 3)] += q_pv;
            self.p_cov[(i + 3, i)] += q_pv;
        }

        let (b, g) = (IDX_BARO_BIAS, IDX_GROUND_D);
        // The baro error is only observable against a range (GPS height
        // is too coarse to separate it from altitude usefully), so it
        // loosens only while ranges are arriving. Without a rangefinder
        // it stays frozen and the filter is the 6-state one.
        if self.range_age_s < self.range_live_s {
            self.p_cov[(b, b)] += self.baro_bias_rw * self.baro_bias_rw * dt;
        }
        self.range_age_s += dt;
        let travelled = libm::sqrtf(self.x[3] * self.x[3] + self.x[4] * self.x[4]) * dt;
        let q_g = self.terrain_sigma_per_sqrt_m * self.terrain_sigma_per_sqrt_m * travelled;
        self.p_cov[(g, g)] = (self.p_cov[(g, g)] + q_g).min(GROUND_VAR_MAX);

        self.symmetrise();
    }

    /// GPS position measurement update using the σ baked into the
    /// filter at construction time.
    pub fn update_gps(&mut self, z_gps_ned: [f32; 3]) {
        self.update_gps_scaled(z_gps_ned, self.sigma_gps_h, self.sigma_gps_v);
    }

    /// GPS position measurement update with per-call σ override.
    ///
    /// Lets callers scale the R-matrix per fix — typically by HDOP, so
    /// a hdop=1.0 fix weighs in fully while a hdop=2.5 fix is treated
    /// as proportionally noisier. The state-machine sigma fields stay
    /// untouched.
    pub fn update_gps_scaled(
        &mut self,
        z_gps_ned: [f32; 3],
        sigma_h: f32,
        sigma_v: f32,
    ) {
        // H = [ I₃ | 0₃ ]  so H·x picks off [px, py, pz].
        let z = Vector3::from_column_slice(&z_gps_ned);
        let y = z - Vector3::new(self.x[0], self.x[1], self.x[2]);

        // S = H·P·H^T + R = Ppp + R
        let ppp = self.p_cov.fixed_view::<3, 3>(0, 0).into_owned();
        let mut s = ppp;
        s[(0, 0)] += sigma_h * sigma_h;
        s[(1, 1)] += sigma_h * sigma_h;
        s[(2, 2)] += sigma_v * sigma_v;

        let s_inv = match s.try_inverse() {
            Some(m) => m,
            None => return, // degenerate; skip update rather than blow up
        };

        // K = P·H^T · S^-1  — P·H^T is the first 3 columns of P (both
        // Ppp and Pvp blocks).
        let p_ht = self.p_cov.fixed_view::<KF_NX, 3>(0, 0).into_owned();
        let k: SMatrix<f32, KF_NX, 3> = p_ht * s_inv;

        // x ← x + K·y
        self.x += k * y;

        // P ← (I - K·H)·P  = P − K·H·P = P − K·[Ppp_row_block]
        // where H·P picks the first three rows of P.
        let h_p = self.p_cov.fixed_view::<3, KF_NX>(0, 0).into_owned();
        self.p_cov -= k * h_p;

        self.symmetrise();
    }

    /// GPS horizontal-velocity measurement update.
    ///
    /// `vn`, `ve` are NED ground-velocity components (m/s), typically
    /// derived from NMEA RMC/VTG ground speed × course over ground.
    /// Vertical GPS velocity is intentionally *not* fused — it is noisy
    /// on consumer modules and the baro channel already constrains
    /// vz via cross-covariance with pz.
    ///
    /// This path is independent of position fusion and of GPS home
    /// latching. It can run as soon as the receiver reports a fix —
    /// useful for damping pre-home dead-reckoning drift from O(t²) to
    /// O(t), and for keeping a rough velocity solution alive during
    /// position dropouts.
    /// Fuse GPS horizontal velocity with the default noise figure.
    ///
    /// 1σ GPS horizontal-velocity noise. Consumer modules quote
    /// 0.05–0.1 m/s on ground speed; 0.3 leaves headroom for the
    /// course-induced cross-axis error at low speeds.
    pub const SIGMA_GPS_VEL_DEFAULT: f32 = 0.3;

    pub fn update_gps_velocity(&mut self, vn: f32, ve: f32) {
        self.update_gps_velocity_scaled(vn, ve, Self::SIGMA_GPS_VEL_DEFAULT);
    }

    /// Fuse GPS horizontal velocity with an explicit 1σ.
    ///
    /// Separate from `update_gps_velocity` so a UBX receiver's own sAcc
    /// can be used instead of a fixed constant: a fix the receiver rates
    /// at 0.05 m/s and one it rates at 0.8 m/s should not move the
    /// filter by the same amount, and a constant says they do.
    ///
    /// NOTE for callers: the gain here is 6x2, so `x += K*y` corrects the
    /// POSITION states as well as the velocity ones, through the
    /// position/velocity cross-covariance. Fusing a bad velocity moves
    /// the position estimate directly -- this is not a velocity-only
    /// operation, and it must be quality-gated accordingly.
    pub fn update_gps_velocity_scaled(&mut self, vn: f32, ve: f32, sigma: f32) {
        let sigma_gps_vel = if sigma.is_finite() && sigma > 0.0 {
            sigma
        } else {
            Self::SIGMA_GPS_VEL_DEFAULT
        };

        // H = picks vn (state 3) and ve (state 4) out of the 6-state
        // vector. y = z − H·x.
        let y = Vector2::new(vn - self.x[3], ve - self.x[4]);

        // S = H·P·H^T + R = P[3:5, 3:5] + σ²·I₂
        let p_vv = self.p_cov.fixed_view::<2, 2>(3, 3).into_owned();
        let mut s = p_vv;
        s[(0, 0)] += sigma_gps_vel * sigma_gps_vel;
        s[(1, 1)] += sigma_gps_vel * sigma_gps_vel;

        let s_inv = match s.try_inverse() {
            Some(m) => m,
            None => return,
        };

        // K = P·H^T · S^-1.  P·H^T is columns 3..5 of P (6×2).
        let p_ht = self.p_cov.fixed_view::<KF_NX, 2>(0, 3).into_owned();
        let k: SMatrix<f32, KF_NX, 2> = p_ht * s_inv;

        // x ← x + K·y
        self.x += k * y;

        // P ← P − K·H·P  (H·P is rows 3..5 of P, 2×6)
        let h_p = self.p_cov.fixed_view::<2, KF_NX>(3, 0).into_owned();
        self.p_cov -= k * h_p;

        self.symmetrise();
    }

    /// Barometer altitude measurement update.
    ///
    /// `altitude_up` is the baro altitude relative to the reference
    /// pressure, metres, positive up. Modelled as (-pz + b); written here
    /// in the NED form -altitude_up = pz - b, which keeps the arithmetic
    /// identical to the 6-state filter while b is frozen at 0.
    pub fn update_baro(&mut self, altitude_up: f32) {
        self.update_two_term(2, 1.0, IDX_BARO_BIAS, -1.0, -altitude_up, self.sigma_baro);
    }

    /// Scalar update for a measurement z = ci*x[i] + cj*x[j] with 1σ
    /// `sigma`. Returns the innovation and its variance (y, S), or None
    /// if S is degenerate and the update was skipped.
    fn update_two_term(
        &mut self,
        i: usize,
        ci: f32,
        j: usize,
        cj: f32,
        z: f32,
        sigma: f32,
    ) -> Option<(f32, f32)> {
        let y = z - (ci * self.x[i] + cj * self.x[j]);

        // P·H^T, and S = H·P·H^T + R.
        let mut p_ht = SVector::<f32, KF_NX>::zeros();
        for k in 0..KF_NX {
            p_ht[k] = ci * self.p_cov[(k, i)] + cj * self.p_cov[(k, j)];
        }
        let s = ci * p_ht[i] + cj * p_ht[j] + sigma * sigma;
        if s.abs() < 1e-12 {
            return None;
        }
        let s_inv = 1.0 / s;

        // K = P·H^T · S^-1
        let mut k = SVector::<f32, KF_NX>::zeros();
        for r in 0..KF_NX {
            k[r] = p_ht[r] * s_inv;
        }

        // x ← x + K·y
        for r in 0..KF_NX {
            self.x[r] += k[r] * y;
        }

        // P ← P − K·(H·P); H·P is the row combination ci*row_i + cj*row_j.
        let mut h_p = [0.0f32; KF_NX];
        for c in 0..KF_NX {
            h_p[c] = ci * self.p_cov[(i, c)] + cj * self.p_cov[(j, c)];
        }
        for r in 0..KF_NX {
            for c in 0..KF_NX {
                self.p_cov[(r, c)] -= k[r] * h_p[c];
            }
        }

        self.symmetrise();
        Some((y, s))
    }

    /// Seconds since a range was last fused or re-seeded the ground
    /// (infinite before the first).
    pub fn range_age_s(&self) -> f32 {
        self.range_age_s
    }

    /// Height above ground is usable: a range was fused within
    /// `max_age_s` and the estimate's 1σ is under `max_sigma_m`.
    pub fn hagl_valid(&self, max_age_s: f32, max_sigma_m: f32) -> bool {
        self.range_age_s <= max_age_s && self.height_above_ground().1 <= max_sigma_m
    }

    /// At arm the baro reference is re-anchored and the origin is the
    /// vehicle on the ground, so the baro error and the ground height are
    /// both known to be zero. Clears their values, variances and
    /// cross-covariances.
    pub fn reset_ground_and_baro_error(&mut self) {
        for idx in [IDX_BARO_BIAS, IDX_GROUND_D] {
            self.x[idx] = 0.0;
            for i in 0..KF_NX {
                self.p_cov[(idx, i)] = 0.0;
                self.p_cov[(i, idx)] = 0.0;
            }
        }
        self.range_fail_run = 0;
    }

    /// Set how long after a fused range the baro error keeps accruing
    /// process noise (RangeFusionParams::live_s).
    pub fn set_range_live_s(&mut self, live_s: f32) {
        self.range_live_s = live_s;
    }

    /// Rangefinder update. `hagl_m` is the VERTICAL height of the vehicle
    /// above the ground (after tilt correction, see `range_to_vertical`),
    /// with 1σ `sigma_m`. Modelled as gd - pz.
    ///
    /// Innovations outside `gate_sigma` are ignored, so an isolated false
    /// return moves nothing. After `reseed_count` consecutive failures
    /// that imply the same ground (within `reseed_agree_m`), the ground
    /// estimate is re-seeded from the range: a terrain step. A re-seed
    /// never moves the kinematic states.
    pub fn update_range(&mut self, hagl_m: f32, sigma_m: f32, p: &RangeFusionParams) -> RangeFuse {
        let (z, g) = (2, IDX_GROUND_D);
        let y = hagl_m - (self.x[g] - self.x[z]);
        let s = self.p_cov[(g, g)] + self.p_cov[(z, z)] - 2.0 * self.p_cov[(g, z)] + sigma_m * sigma_m;
        if y * y <= p.gate_sigma * p.gate_sigma * s {
            self.range_fail_run = 0;
            if self.update_two_term(g, 1.0, z, -1.0, hagl_m, sigma_m).is_some() {
                self.range_age_s = 0.0;
            }
            return RangeFuse::Fused;
        }

        let implied = hagl_m + self.x[z];
        if self.range_fail_run > 0 && (implied - self.range_fail_ground).abs() <= p.reseed_agree_m {
            self.range_fail_run = self.range_fail_run.saturating_add(1);
        } else {
            self.range_fail_run = 1;
        }
        self.range_fail_ground = implied;
        if self.range_fail_run < p.reseed_count {
            return RangeFuse::Rejected;
        }

        // gd := pz + hagl, so cov(gd, ·) = cov(pz, ·) and
        // var(gd) = var(pz) + σ².
        self.range_fail_run = 0;
        self.x[g] = implied;
        for i in 0..KF_NX {
            if i != g {
                let c = self.p_cov[(z, i)];
                self.p_cov[(g, i)] = c;
                self.p_cov[(i, g)] = c;
            }
        }
        self.p_cov[(g, g)] = self.p_cov[(z, z)] + sigma_m * sigma_m;
        self.range_age_s = 0.0;
        RangeFuse::Reseeded
    }

    /// Force P to be symmetric after an update (combats f32 drift).
    fn symmetrise(&mut self) {
        for i in 0..KF_NX {
            for j in (i + 1)..KF_NX {
                let avg = 0.5 * (self.p_cov[(i, j)] + self.p_cov[(j, i)]);
                self.p_cov[(i, j)] = avg;
                self.p_cov[(j, i)] = avg;
            }
        }
    }
}

// ---- GPS ground velocity → NED ----

/// Ground speed below which the receiver's course is treated as
/// meaningless and the velocity reported as zero, m/s.
pub const GPS_VEL_DEADBAND_MS: f32 = 0.3;

/// NED horizontal velocity from receiver ground speed and course over
/// ground, as fused by `pos_kf_task` and differentiated by `gps_accel`.
/// Zero below `GPS_VEL_DEADBAND_MS`, where course is noise.
pub fn gps_velocity_ned(ground_speed_ms: f32, course_deg: f32) -> (f32, f32) {
    if ground_speed_ms < GPS_VEL_DEADBAND_MS {
        (0.0, 0.0)
    } else {
        let crs = course_deg.to_radians();
        (ground_speed_ms * libm::cosf(crs), ground_speed_ms * libm::sinf(crs))
    }
}

// ---- Geodetic → local NED ----

/// Convert a WGS84 geodetic fix to a local NED offset from a reference
/// ("home") point using the equirectangular flat-earth approximation.
/// Accuracy is sub-metre out to ~1 km from the reference, which covers
/// every sane GPS-rescue scenario — for longer ranges this biases
/// east-west distance via the meridian-convergence cosine.
///
/// Inputs in degrees (lat/lon) and metres above MSL (alt). The returned
/// triple is `[north, east, down]` in metres — ready to hand to
/// `PosKf::update_gps`. Down is `-(alt - alt_ref)` so that the baro's
/// positive-up boot reference and the GPS's MSL reference stay
/// consistent when `alt_ref` is latched at the same instant as the home
/// point.
pub fn geodetic_to_local_ned(
    lat: f64,
    lon: f64,
    alt_msl: f32,
    lat_ref: f64,
    lon_ref: f64,
    alt_ref_msl: f32,
) -> [f32; 3] {
    // WGS84 equatorial radius. Using a single-radius spherical model
    // (vs the full ellipsoid) leaves ~0.2 % error in N at mid-latitudes
    // — well below GPS noise at rescue ranges.
    const R_EARTH: f64 = 6_378_137.0;
    const DEG2RAD: f64 = core::f64::consts::PI / 180.0;

    let lat_ref_rad = lat_ref * DEG2RAD;
    let dlat = (lat - lat_ref) * DEG2RAD;
    let dlon = (lon - lon_ref) * DEG2RAD;

    let north = (dlat * R_EARTH) as f32;
    let east = (dlon * R_EARTH * libm::cos(lat_ref_rad)) as f32;
    let down = -(alt_msl - alt_ref_msl);

    [north, east, down]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Zero accel + a stream of perfect GPS fixes at the true position
    /// should drive the estimate toward the truth and shrink covariance.
    #[test]
    fn gps_updates_converge_to_truth() {
        let mut kf = PosKf::new_at([0.0, 0.0, -5.0], 0.5, 2.0, 5.0, 0.3);

        // Inject 20 noise-free fixes at a different truth.
        let truth = [10.0, -7.0, -3.0];
        for _ in 0..20 {
            kf.predict([0.0, 0.0, 0.0], 0.1);
            kf.update_gps(truth);
        }

        assert!((kf.x[0] - truth[0]).abs() < 0.5, "x={}", kf.x[0]);
        assert!((kf.x[1] - truth[1]).abs() < 0.5, "y={}", kf.x[1]);
        assert!((kf.x[2] - truth[2]).abs() < 0.5, "z={}", kf.x[2]);
    }

    /// Velocity updates should converge the velocity state to the truth and
    /// shrink its variance, even without any position fixes.
    #[test]
    fn velocity_updates_converge_without_gps_position() {
        let mut kf = PosKf::new_at([0.0, 0.0, 0.0], 0.5, 2.0, 5.0, 0.3);

        // Inject 30 noise-free velocity measurements at constant cruise.
        // No update_gps() — pure velocity fusion, no position anchor.
        let truth = (3.0_f32, -2.0_f32);
        for _ in 0..30 {
            kf.predict([0.0, 0.0, 0.0], 0.1);
            kf.update_gps_velocity(truth.0, truth.1);
        }

        assert!((kf.x[3] - truth.0).abs() < 0.2, "vn={}", kf.x[3]);
        assert!((kf.x[4] - truth.1).abs() < 0.2, "ve={}", kf.x[4]);

        // Velocity covariance should have shrunk well below initial.
        assert!(kf.p_cov[(3, 3)] < 0.1, "P_vn={}", kf.p_cov[(3, 3)]);
        assert!(kf.p_cov[(4, 4)] < 0.1, "P_ve={}", kf.p_cov[(4, 4)]);
    }

    /// Velocity fusion should not touch the vertical channels (vz, pz).
    #[test]
    fn velocity_updates_dont_touch_vertical() {
        let mut kf = PosKf::new_at([0.0, 0.0, -3.0], 0.1, 2.0, 5.0, 0.3);
        // Seed a non-zero vz via prediction.
        kf.predict([0.0, 0.0, 1.0], 0.5); // vz = 0.5 m/s
        let vz_before = kf.x[5];
        let pz_before = kf.x[2];

        kf.update_gps_velocity(2.0, 0.0);

        // Horizontal velocity should respond, vertical should not.
        assert!(kf.x[3].abs() > 0.0);
        assert!((kf.x[5] - vz_before).abs() < 1e-3, "vz drifted: {} → {}", vz_before, kf.x[5]);
        assert!((kf.x[2] - pz_before).abs() < 0.05, "pz changed by velocity update");
    }

    /// Baro updates should fix altitude without touching horizontal position.
    #[test]
    fn baro_only_updates_altitude() {
        let mut kf = PosKf::new_at([0.0, 0.0, 0.0], 0.5, 2.0, 5.0, 0.3);
        // Simulate steady hover 5 m above ground.
        for _ in 0..50 {
            kf.predict([0.0, 0.0, 0.0], 0.02);
            kf.update_baro(5.0);
        }
        assert!((kf.altitude_up() - 5.0).abs() < 0.3);
        assert!(kf.x[0].abs() < 0.01);
        assert!(kf.x[1].abs() < 0.01);
    }

    /// With the default zero baro-bias noise, b stays exactly 0 and the
    /// ground state is untouched by baro and GPS.
    #[test]
    fn frozen_bias_stays_zero_and_ground_is_decoupled() {
        let mut kf = PosKf::with_params([0.0, 0.0, -5.0], &PosKfParams::FIRMWARE);
        for k in 0..500 {
            kf.predict([0.1, 0.0, 0.0], 0.01);
            kf.update_baro(5.7);
            if k % 10 == 0 {
                kf.update_gps([0.0, 0.0, -3.0]);
            }
        }
        assert_eq!(kf.baro_bias(), 0.0);
        assert_eq!(kf.x[IDX_GROUND_D], 0.0);
        for i in 0..KF_NKIN {
            assert_eq!(kf.p_cov[(i, IDX_BARO_BIAS)], 0.0);
            assert_eq!(kf.p_cov[(i, IDX_GROUND_D)], 0.0);
        }
        // Moving horizontally loosens the ground estimate.
        assert!(kf.p_cov[(IDX_GROUND_D, IDX_GROUND_D)] > 0.0);
    }

    /// Sign convention: a baro reading 1 m HIGH against an accurate
    /// altitude reference gives b -> +1 and leaves altitude on truth.
    #[test]
    fn baro_reading_high_gives_positive_bias() {
        let p = PosKfParams { baro_bias_rw: 0.01, baro_bias_init_sigma: 2.0, ..PosKfParams::FIRMWARE };
        let mut kf = PosKf::with_params([0.0, 0.0, -10.0], &p);
        for k in 0..20_000 {
            kf.predict([0.0; 3], 0.01);
            kf.update_baro(11.0);
            if k % 10 == 0 {
                kf.update_gps_scaled([0.0, 0.0, -10.0], 2.0, 0.5);
            }
        }
        assert!((kf.baro_bias() - 1.0).abs() < 0.1, "b = {}", kf.baro_bias());
        assert!((kf.altitude_up() - 10.0).abs() < 0.1, "alt = {}", kf.altitude_up());
    }

    // ---- Rangefinder fusion ----

    const RF: RangeFusionParams = RangeFusionParams::FIRMWARE;

    /// Sign convention: 10 m up over ground 2 m up reads 8 m; the ground
    /// estimate goes to gd = -2 (2 m above the origin, NED down) and the
    /// altitude is unchanged.
    #[test]
    fn range_over_raised_ground_moves_ground_not_altitude() {
        let mut kf = PosKf::with_params([0.0, 0.0, -10.0], &PosKfParams::FIRMWARE);
        // Flown 40 m north first, so the ground is uncertain.
        for _ in 0..400 {
            kf.x[3] = 1.0;
            kf.predict([0.0; 3], 0.1);
            kf.x[0] = 0.0;
            kf.update_baro(10.0);
        }
        for _ in 0..30 {
            kf.predict([0.0; 3], 0.01);
            kf.update_baro(10.0);
            kf.update_range(8.0, 0.35, &RF);
        }
        assert!((kf.x[IDX_GROUND_D] + 2.0).abs() < 0.2, "gd = {}", kf.x[IDX_GROUND_D]);
        assert!((kf.altitude_up() - 10.0).abs() < 0.1, "alt = {}", kf.altitude_up());
        let (h, _) = kf.height_above_ground();
        assert!((h - 8.0).abs() < 0.2, "hagl = {h}");
    }

    /// Baro reading 1 m high, range true, ground known: b -> +1.
    #[test]
    fn range_corrects_baro_error() {
        let p = PosKfParams { baro_bias_rw: 0.05, ..PosKfParams::FIRMWARE };
        let mut kf = PosKf::with_params([0.0, 0.0, -20.0], &p);
        for k in 0..30_000 {
            kf.predict([0.0; 3], 0.01);
            kf.update_baro(21.0);
            if k % 33 == 0 {
                kf.update_range(20.0, 0.35, &RF);
            }
        }
        assert!((kf.baro_bias() - 1.0).abs() < 0.1, "b = {}", kf.baro_bias());
        assert!((kf.altitude_up() - 20.0).abs() < 0.1, "alt = {}", kf.altitude_up());
    }

    /// Without ranges the baro error accrues no noise, even with a
    /// non-zero random walk configured.
    #[test]
    fn baro_error_frozen_without_ranges() {
        let p = PosKfParams { baro_bias_rw: 0.05, ..PosKfParams::FIRMWARE };
        let mut kf = PosKf::with_params([0.0, 0.0, -20.0], &p);
        for _ in 0..1000 {
            kf.predict([0.0; 3], 0.01);
            kf.update_baro(21.0);
        }
        assert_eq!(kf.p_cov[(IDX_BARO_BIAS, IDX_BARO_BIAS)], 0.0);
        assert_eq!(kf.baro_bias(), 0.0);
    }

    /// An isolated false return is ignored entirely.
    #[test]
    fn isolated_false_return_is_rejected() {
        let mut kf = PosKf::with_params([0.0, 0.0, -20.0], &PosKfParams::FIRMWARE);
        for _ in 0..20 {
            kf.predict([0.0; 3], 0.01);
            kf.update_range(20.0, 0.35, &RF);
        }
        let before = kf.x;
        assert_eq!(kf.update_range(9.0, 0.35, &RF), RangeFuse::Rejected);
        assert_eq!(kf.x, before);
        assert_eq!(kf.update_range(20.0, 0.35, &RF), RangeFuse::Fused);
    }

    /// A terrain step re-seeds the ground after `reseed_count` agreeing
    /// samples, without moving altitude.
    #[test]
    fn terrain_step_reseeds_ground_only() {
        let mut kf = PosKf::with_params([0.0, 0.0, -25.0], &PosKfParams::FIRMWARE);
        for _ in 0..20 {
            kf.predict([0.0; 3], 0.01);
            kf.update_range(25.0, 0.35, &RF);
        }
        let alt = kf.altitude_up();
        assert_eq!(kf.update_range(19.0, 0.35, &RF), RangeFuse::Rejected);
        assert_eq!(kf.update_range(19.1, 0.35, &RF), RangeFuse::Rejected);
        assert_eq!(kf.update_range(18.9, 0.35, &RF), RangeFuse::Reseeded);
        assert_eq!(kf.altitude_up(), alt);
        assert!((kf.x[IDX_GROUND_D] + 6.1).abs() < 0.2, "gd = {}", kf.x[IDX_GROUND_D]);
        assert_eq!(kf.update_range(19.0, 0.35, &RF), RangeFuse::Fused);
    }

    #[test]
    fn arm_reset_clears_ground_and_baro_error() {
        let p = PosKfParams { baro_bias_rw: 0.05, ..PosKfParams::FIRMWARE };
        let mut kf = PosKf::with_params([0.0, 0.0, -20.0], &p);
        for _ in 0..500 {
            kf.x[3] = 2.0;
            kf.predict([0.0; 3], 0.01);
            kf.update_baro(21.0);
            kf.update_range(18.0, 0.35, &RF);
        }
        assert!(kf.baro_bias() != 0.0 && kf.x[IDX_GROUND_D] != 0.0);
        assert!(kf.hagl_valid(1.0, 1.0));
        kf.reset_ground_and_baro_error();
        assert_eq!((kf.baro_bias(), kf.x[IDX_GROUND_D]), (0.0, 0.0));
        for i in 0..KF_NX {
            assert_eq!(kf.p_cov[(i, IDX_BARO_BIAS)], 0.0);
            assert_eq!(kf.p_cov[(IDX_GROUND_D, i)], 0.0);
        }
    }

    /// Tilt correction: level is identity; 20 deg roll scales by cos 20;
    /// beyond the limit nothing is returned.
    #[test]
    fn range_tilt_correction() {
        let down = [0.0, 0.0, 1.0];
        let (v, c) = range_to_vertical(10.0, [1.0, 0.0, 0.0, 0.0], down, 30.0).unwrap();
        assert!((v - 10.0).abs() < 1e-6 && (c - 1.0).abs() < 1e-6);
        let h = 10.0f32.to_radians();
        let q20 = [libm::cosf(h), libm::sinf(h), 0.0, 0.0]; // 20 deg roll
        let (v, _) = range_to_vertical(10.0, q20, down, 30.0).unwrap();
        assert!((v - 10.0 * libm::cosf(20.0f32.to_radians())).abs() < 1e-4, "v = {v}");
        let h = 20.0f32.to_radians();
        let q40 = [libm::cosf(h), 0.0, libm::sinf(h), 0.0]; // 40 deg pitch
        assert!(range_to_vertical(10.0, q40, down, 30.0).is_none());
    }

    /// Predict alone — constant horizontal accel for 1 s — should
    /// move the state like simple kinematics.
    #[test]
    fn predict_integrates_kinematics() {
        let mut kf = PosKf::new_at([0.0, 0.0, 0.0], 0.01, 2.0, 5.0, 0.3);
        let dt = 0.01;
        for _ in 0..100 {
            kf.predict([1.0, 0.0, 0.0], dt); // 1 m/s² for 1 s
        }
        // Expected: vx = 1.0 m/s, px = 0.5 m
        assert!((kf.x[3] - 1.0).abs() < 1e-3, "vx={}", kf.x[3]);
        assert!((kf.x[0] - 0.5).abs() < 1e-3, "px={}", kf.x[0]);
    }

    /// Home reference returns exactly zero NED.
    #[test]
    fn geodetic_at_home_is_zero() {
        let ned = geodetic_to_local_ned(
            51.5074, -0.1278, 50.0,   // London
            51.5074, -0.1278, 50.0,
        );
        assert!(ned[0].abs() < 1e-3);
        assert!(ned[1].abs() < 1e-3);
        assert!(ned[2].abs() < 1e-3);
    }

    /// A 1° latitude step is ~111 km north.
    #[test]
    fn geodetic_lat_step_is_111km_north() {
        let ned = geodetic_to_local_ned(
            52.5074, -0.1278, 50.0,
            51.5074, -0.1278, 50.0,
        );
        // R_earth * 1° = 111_319 m, roughly.
        assert!(ned[0] > 110_000.0 && ned[0] < 112_000.0, "n={}", ned[0]);
        assert!(ned[1].abs() < 1.0, "e={}", ned[1]);
    }

    /// At latitude 60° a 1° longitude step is ~55 km (cos(60°) scaling).
    #[test]
    fn geodetic_lon_step_scales_by_cos_lat() {
        // Move 1° east of a reference at 60°N.
        let ned = geodetic_to_local_ned(
            60.0, 11.0, 0.0,
            60.0, 10.0, 0.0,
        );
        // 111_319 · cos(60°) ≈ 55_659 m.
        assert!(ned[1] > 55_000.0 && ned[1] < 56_500.0, "e={}", ned[1]);
        assert!(ned[0].abs() < 1.0, "n={}", ned[0]);
    }

    /// Altitude delta maps to −(alt − alt_ref) in the z channel.
    #[test]
    fn geodetic_alt_goes_to_ned_down() {
        let ned = geodetic_to_local_ned(
            51.5074, -0.1278, 60.0,   // 10 m above ref
            51.5074, -0.1278, 50.0,
        );
        assert!((ned[2] - (-10.0)).abs() < 0.01, "d={}", ned[2]);
    }

    /// Small-offset round-trip sanity at a typical GPS rescue range.
    #[test]
    fn geodetic_100m_range_is_accurate() {
        // ~100 m north, ~100 m east at equator.
        let dlat_deg = 100.0 / 111_319.0;
        let dlon_deg = 100.0 / 111_319.0; // cos(0) = 1 at equator
        let ned = geodetic_to_local_ned(
            dlat_deg, dlon_deg, 0.0,
            0.0, 0.0, 0.0,
        );
        assert!((ned[0] - 100.0).abs() < 0.1, "n={}", ned[0]);
        assert!((ned[1] - 100.0).abs() < 0.1, "e={}", ned[1]);
    }

    /// Covariance must stay positive semi-definite after updates (diag ≥ 0).
    #[test]
    fn covariance_stays_nonnegative() {
        let mut kf = PosKf::new_at([0.0, 0.0, -5.0], 0.5, 2.0, 5.0, 0.3);
        for i in 0..500 {
            kf.predict([0.1, -0.1, 0.0], 0.005);
            if i % 20 == 0 {
                kf.update_gps([0.0, 0.0, -5.0]);
            }
            if i % 4 == 0 {
                kf.update_baro(5.0);
            }
            for d in 0..KF_NX {
                assert!(kf.p_cov[(d, d)] >= -1e-6, "P[{d},{d}]={}", kf.p_cov[(d, d)]);
            }
        }
    }

    /// Passing the filter's own sigmas to `update_gps_scaled` should
    /// produce an identical post-fuse state to `update_gps`.
    #[test]
    fn update_gps_scaled_matches_update_gps_at_default_sigmas() {
        let init = [1.0, -0.5, -2.0];
        let measurement = [3.0, 1.0, -5.0];

        let mut kf_a = PosKf::new_at(init, 0.5, 2.0, 5.0, 0.3);
        let mut kf_b = PosKf::new_at(init, 0.5, 2.0, 5.0, 0.3);

        kf_a.update_gps(measurement);
        kf_b.update_gps_scaled(measurement, 2.0, 5.0);

        for i in 0..KF_NX {
            assert!(
                (kf_a.x[i] - kf_b.x[i]).abs() < 1e-6,
                "state[{i}] diverged: {} vs {}", kf_a.x[i], kf_b.x[i],
            );
            for j in 0..KF_NX {
                assert!(
                    (kf_a.p_cov[(i, j)] - kf_b.p_cov[(i, j)]).abs() < 1e-6,
                    "P[{i},{j}] diverged",
                );
            }
        }
    }

    /// A noisier (larger-sigma) fix should pull the state less than a
    /// tighter one given the same measurement and starting condition.
    #[test]
    fn update_gps_scaled_high_sigma_pulls_less() {
        let init = [0.0, 0.0, 0.0];
        let measurement = [10.0, 0.0, 0.0];

        let mut kf_tight = PosKf::new_at(init, 0.5, 2.0, 5.0, 0.3);
        let mut kf_loose = PosKf::new_at(init, 0.5, 2.0, 5.0, 0.3);

        kf_tight.update_gps_scaled(measurement, 2.0, 5.0);
        kf_loose.update_gps_scaled(measurement, 20.0, 50.0);

        // Both should move toward the measurement, but the loose one
        // less so. Compare absolute deltas from the starting position.
        assert!(
            kf_tight.x[0] > kf_loose.x[0],
            "tight {} should exceed loose {}", kf_tight.x[0], kf_loose.x[0],
        );
        assert!(kf_loose.x[0] >= 0.0 && kf_loose.x[0] < kf_tight.x[0]);
    }
}
