// attitude_mekf.rs — Multiplicative Extended Kalman Filter for attitude
//
// Fuses the ICM-42688P gyro (high-rate, low-bias at short timescales
// but drifts) and accelerometer (noisy, but has an absolute gravity
// reference) into a quaternion attitude estimate plus a running gyro
// bias estimate.
//
// Conventions (match the rest of the codebase — see `drivers/icm42688.rs`):
//   - Body frame: X-forward, Y-right, Z-down (aerospace NED).
//   - Nav  frame: North-East-Down. Gravity is +g on the nav Z axis.
//   - Quaternion q rotates body → nav:  v_nav = R(q) · v_body.
//   - At rest, body accel reads ≈ (0, 0, −1) g  (specific force = −gravity).
//
// State (6-DOF error-state MEKF):
//   - Nominal quaternion q  (4-vector, always renormalised; error is tracked
//     in the 3-vector δθ representing a small body-frame rotation).
//   - Nominal gyro bias b (rad/s, body frame).
//   Error vector is [δθ; δb] ∈ R⁶, with covariance P ∈ R⁶ˣ⁶.
//
// Predict: runs every IMU sample (8 kHz).
//   ω  = ω_meas − b
//   q ← q ⊗ [1, ω·dt/2]  (first-order, renormalise each step)
//   F  = I + dt · [[ −[ω]×,  −I₃ ],
//                  [    0,     0  ]]
//   P ← F P Fᵀ + Q · dt      (Q on body-frame error, bias random walk)
//
// Update (accel gravity reference): decimated — runs every N-th sample.
//   h(q) = R(q)ᵀ · [0,0,1]     (unit gravity in body; matches −a_body_unit)
//   H    = [ [h]×, 0 ]          (body-frame error convention)
//   z    = −a_body / ‖a_body‖
//   Innovation-gated: skipped if ‖a_body‖ in g deviates from 1 by more
//   than `accel_gate` — rejects high-g and free-fall, and a small
//   dead-band suppresses update-chatter during hover.
//
// Update (mag heading reference): runs at the magnetometer rate (100 Hz
// for the LIS2MDL). By default heading only (update_mag_heading). With
// `mag_heading_only` off, the same shape as the accel update:
//   h(q) = R(q)ᵀ · m_ref_nav   (unit reference field rotated into body)
//   H    = [ [h]×, 0 ]          (body-frame error convention)
//   z    = m_body / ‖m_body‖
//   Innovation-gated: skipped if the normalised innovation magnitude
//   exceeds `mag_gate`. The reference field is a *unit* vector; magnitude
//   information is discarded, so hard-iron / scale errors don't leak into
//   attitude. Yaw becomes fully observable once this update is fusing;
//   roll/pitch are jointly constrained by accel+mag (the accel update
//   dominates because gravity is a much stiffer reference at 1 g).
//
// Output units (caller's responsibility to convert):
//   `euler()` returns radians; main.rs converts to degrees for ImuData.
//   Accel input is in g; main.rs converts g → m/s² at the ImuData boundary.

use core::f32::consts::FRAC_PI_2;
use nalgebra::{Matrix3, SMatrix, Vector3};

/// Earth gravity used at the MEKF input/output boundary (ISO 2533).
pub const G_MPS2: f32 = 9.80665;

/// IMU samples per accel update: 8 kHz predict / 100 Hz update. Shared by
/// main.rs's `mekf_task` and the host evaluation loop (`sim::est_eval`).
pub const ACCEL_DECIMATION: u32 = 80;

/// True when any axis of a raw accelerometer sample sits at the i16 rail,
/// i.e. the true specific force exceeded full scale (+/-16 g on the
/// ICM-42688P as configured). A clipped sample, and anything filtered or
/// averaged from it, is biased: vibration riding on the 1 g offset clips
/// asymmetrically, which shifts the mean.
pub fn accel_counts_saturated(counts: &[i16; 3]) -> bool {
    counts.iter().any(|&c| c == i16::MAX || c == i16::MIN)
}

/// Largest body-z specific force a multirotor can produce IN POWERED
/// FLIGHT, g.
///
/// While the motors produce thrust it acts along body -z in every attitude,
/// so body-z specific force is -T/m <= 0 plus drag; free fall reads ~0. A
/// sustained window mean above this, while flying, is a sensor fault: a
/// sign-inverted or mis-mapped z axis reads +1 g at hover.
///
/// NOT true without thrust. On the bench upside down, on its back after a
/// crash, or rotated through all axes for mag calibration, the accelerometer
/// correctly reads up to +1 g on z. Callers must gate on armed; see
/// `accel_window_excluded`.
pub const SF_Z_MAX_G: f32 = 0.5;

/// Consecutive accel-update windows (10 ms each) that must violate
/// `SF_Z_MAX_G` before the accelerometer is excluded. A single window can
/// be an impact or the first sample landing on a vibration peak; a mounting
/// or sign fault persists. Measured on accel_sign_z: 2 and 3 recover 4/4,
/// 10 recovers late (38 deg RMS).
pub const SF_INVARIANT_PERSIST: u32 = 3;

/// Whether a window-mean accelerometer reading (body FRD/NED, g) violates
/// the powered-flight specific-force invariant. See `SF_Z_MAX_G`.
pub fn specific_force_implausible(mean_accel_g: [f32; 3]) -> bool {
    mean_accel_g[2] > SF_Z_MAX_G
}

/// Whether this accel-update window is excluded from the MEKF (and the
/// PosKF coasts). `clipped`: a raw sample in the window hit full scale --
/// invalid in any state. `sf_run`: consecutive windows failing
/// `specific_force_implausible`. That invariant holds only in powered
/// flight, so it acts only while `armed`: disarmed, an inverted board is a
/// legitimate +1 g and must keep its accel update, or the arming gate's
/// level check would be fed an estimate pulled toward level.
pub fn accel_window_excluded(clipped: bool, sf_run: u32, armed: bool) -> bool {
    clipped || (armed && sf_run >= SF_INVARIANT_PERSIST)
}

/// Measurement σ for thrust-axis aiding this window, or None for no aid.
/// The thrust model needs thrust, so never while disarmed; it needs a fresh
/// GPS acceleration. Strong (`THRUST_AID_SIGMA`) when the accel window is
/// excluded and it is the only tilt reference, weak
/// (`THRUST_AID_SIGMA_VALID`) beside a valid accel update.
pub fn thrust_aid_sigma(window_excluded: bool, armed: bool, gps_accel_fresh: bool) -> Option<f32> {
    if !armed || !gps_accel_fresh {
        None
    } else if window_excluded {
        Some(THRUST_AID_SIGMA)
    } else {
        Some(THRUST_AID_SIGMA_VALID)
    }
}

/// Measurement σ (unit-vector scale) for thrust-axis aiding. Measured in
/// sim-eval: 0.2..0.8 is a plateau (accel_saturation 6.7 -> 0.9..1.1 deg,
/// accel_sign_z 6.7 -> 2.7..3.0 deg); 0.03 over-trusts the lagged GPS figure.
pub const THRUST_AID_SIGMA: f32 = 0.3;

/// Thrust-axis aiding σ alongside a VALID accel update: a weak second tilt
/// reference. During manoeuvres the accelerometer reads the thrust axis and
/// says little about tilt; the GPS-implied axis does not share that blind
/// spot. Weak because in hover it is the worse reference (drag bias, GPS
/// lag). Measured in sim-eval: airmode_transitions 4.77 -> 3.86 deg RMS
/// (held-out seeds -4 %), at a nominal-hover cost of +0.9 %, inside the 1 %
/// noise floor; 1.0 and 1.5 cost more than the floor.
pub const THRUST_AID_SIGMA_VALID: f32 = 2.0;

/// World (NED) direction of the body +z axis implied by a multirotor's
/// thrust model and a GPS-derived acceleration: m·a = thrust + m·g with
/// thrust along body -z, so R·e3 = (g·e3 - a)/|g·e3 - a|. Independent of
/// the accelerometer and of the attitude estimate. Valid only in powered
/// flight (see `thrust_aid_sigma`). Biased by aerodynamic drag: holding
/// station in wind needs tilt with a = 0, which this reads as level.
/// `accel_ned` is horizontal GPS acceleration, m/s².
pub fn thrust_axis_nav(accel_ned: [f32; 2]) -> [f32; 3] {
    let v = [-accel_ned[0], -accel_ned[1], G_MPS2];
    let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    [v[0] / n, v[1] / n, v[2] / n]
}

/// Mean of the accelerometer over one accel-update window.
///
/// The accel update runs at 1/ACCEL_DECIMATION of the IMU rate. Taking
/// one sample per window point-samples the stream, so anything the front-end
/// low-pass passes above the update Nyquist (50 Hz) aliases straight into
/// the update: 20 g of prop vibration at 237 Hz leaves ~0.2 g through the
/// 25 Hz Butterworth, which is ~12 deg of apparent tilt per sample. A
/// boxcar over the window nulls every multiple of the update rate and
/// attenuates the rest by roughly 1/(pi*f*T).
#[derive(Debug, Clone, Copy, Default)]
pub struct AccelDecimator {
    sum: [f32; 3],
    n: u32,
}

impl AccelDecimator {
    pub const fn new() -> Self {
        Self { sum: [0.0; 3], n: 0 }
    }

    /// Accumulate one sample (any consistent unit).
    pub fn push(&mut self, a: [f32; 3]) {
        for i in 0..3 {
            self.sum[i] += a[i];
        }
        self.n += 1;
    }

    /// Mean since the last take, and reset. `fallback` (normally the
    /// current sample) when nothing was accumulated.
    pub fn take(&mut self, fallback: [f32; 3]) -> [f32; 3] {
        if self.n == 0 {
            return fallback;
        }
        let k = 1.0 / self.n as f32;
        let m = [self.sum[0] * k, self.sum[1] * k, self.sum[2] * k];
        *self = Self::new();
        m
    }
}

/// Tuning knobs. Defaults are sane starting points for the ICM-42688P
/// at 8 kHz ODR; expect to re-tune `sigma_a` and `accel_gate` once
/// prop wash / vibration is known on the target airframe.
#[derive(Clone, Copy, Debug)]
pub struct MekfParams {
    /// Gyro white noise, rad/s/√Hz. ICM-42688P datasheet: ~0.0038 rad/s/√Hz
    /// (= 0.22 °/s/√Hz) at ±2000 dps, 8 kHz. Slightly inflated for margin.
    pub sigma_g: f32,
    /// Gyro bias random walk, rad/s/√Hz. Small — bias drifts slowly.
    pub sigma_bw: f32,
    /// Accel measurement noise (unit-vector scale).
    pub sigma_a: f32,
    /// Reject accel update if |‖a‖g − 1| > this. 0.3 rejects >1.3g / <0.7g.
    pub accel_gate: f32,
    /// Mag measurement noise (unit-vector scale). LIS2MDL HR+LPF is ~3
    /// mgauss RMS on a nominal ~500 mgauss field → noise/signal ≈ 0.006;
    /// inflated here to cover hard/soft-iron and motor-current disturbance.
    pub sigma_m: f32,
    /// Reject mag update if the unit-vector innovation magnitude
    /// (‖z − h‖) exceeds this. ~0.5 corresponds to a ~30° deviation
    /// from the reference direction — rejects severe local disturbance
    /// (current-carrying wires, ferrous structure) without choking the
    /// filter during normal manoeuvring.
    pub mag_gate: f32,
    /// Initial attitude 1σ (rad) on [roll, pitch, yaw].
    pub init_sigma_att: [f32; 3],
    /// Initial bias 1σ (rad/s) per axis.
    pub init_sigma_bias: f32,
    /// Accel-update σ grows with body rate: σ = sigma_a·(1 + gain·|ω|),
    /// ω in rad/s. Rotation brings centripetal and tangential specific
    /// force the gravity model does not have, and during manoeuvres the
    /// accelerometer reads the thrust axis rather than gravity. Zero in
    /// steady hover, so station-keeping is unaffected. Measured in sim-eval:
    /// gain 3 cuts nominal tilt RMS 2.45 -> 1.35 deg and altitude_steps
    /// 6.2 -> 2.0; 4 and 5 over-trust the gyro in the GPS dropout.
    pub accel_r_rate_gain: f32,
    /// Let the magnetometer correct heading and nothing else. Iron and motor
    /// current bend the measured field by a few degrees, and the update would
    /// otherwise take that for tilt: in a turn `accel_r_rate_gain` leaves the
    /// accelerometer with a tenth of the magnetometer's weight.
    pub mag_heading_only: bool,
}

impl Default for MekfParams {
    fn default() -> Self {
        Self {
            sigma_g:    0.005,   // rad/s/√Hz  — slightly above datasheet
            sigma_bw:   1.0e-5,  // rad/s/√Hz  — slow bias walk
            // Unit vector. 0.3 with the accel window mean and GPS-accel tau
            // 0.35 s, tuned in sim-eval (sim/ITERATIONS.md, iteration 23);
            // was 0.08. Trusts the gyro more between updates, which costs
            // ~5-9 % tilt RMS on a mirrored x/y accel axis.
            sigma_a:    0.3,
            accel_gate: 0.3,
            sigma_m:    0.1,     // unit vector — covers hard/soft iron + EMI
            mag_gate:   0.5,     // ~30° from reference direction
            // Seeded from accel → roll/pitch ~observable (~2°), yaw not (~90°).
            init_sigma_att: [0.035, 0.035, FRAC_PI_2],
            init_sigma_bias: 0.02, // ~1.1 °/s
            accel_r_rate_gain: 3.0,
            mag_heading_only: true,
        }
    }
}

/// MEKF state. Hold one instance per airframe; not `Copy` — the
/// covariance is large enough that copies are worth avoiding.
pub struct AttitudeMekf {
    /// Nominal body→nav quaternion [w, x, y, z]. Always unit norm.
    q: [f32; 4],
    /// Nominal gyro bias (rad/s, body frame).
    bias: Vector3<f32>,
    /// Error-state covariance: diag blocks are δθ (3) then δb (3).
    p: SMatrix<f32, 6, 6>,
    /// Reference geomagnetic field as a unit vector in the nav frame
    /// (NED). Zero when no reference has been set — `update_mag` is a
    /// no-op in that state.
    mag_ref: Vector3<f32>,
    /// True once `mag_ref` has been seeded (either by the caller or
    /// auto-seeded from the first reading). `update_mag` requires this.
    mag_ref_set: bool,
    /// Hard-iron offset subtracted from every raw mag reading (same unit
    /// as the input, µT). Zero until calibrated.
    hard_iron: Vector3<f32>,
    params: MekfParams,
}

impl AttitudeMekf {
    pub fn new(params: MekfParams) -> Self {
        let mut p = SMatrix::<f32, 6, 6>::zeros();
        for i in 0..3 {
            p[(i, i)] = params.init_sigma_att[i] * params.init_sigma_att[i];
            p[(3 + i, 3 + i)] = params.init_sigma_bias * params.init_sigma_bias;
        }
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            bias: Vector3::zeros(),
            p,
            mag_ref: Vector3::zeros(),
            mag_ref_set: false,
            hard_iron: Vector3::zeros(),
            params,
        }
    }

    /// Set the hard-iron offset (sensor native frame, µT). Applied to all
    /// subsequent mag reads (`update_mag`, `initialize_mag_from_first`,
    /// `anchor_heading`).
    pub fn set_hard_iron(&mut self, offset: [f32; 3]) {
        self.hard_iron = Vector3::new(offset[0], offset[1], offset[2]);
    }

    /// The hard-iron offset currently subtracted from every reading, uT.
    pub fn hard_iron(&self) -> [f32; 3] {
        [self.hard_iron[0], self.hard_iron[1], self.hard_iron[2]]
    }

    /// Tilt-compensated magnetic heading, radians, from a raw reading. The
    /// hard-iron offset is subtracted, the field is levelled with the
    /// current roll and pitch, and the heading is read from its horizontal
    /// part. Magnetic, not true: no declination is added. This is the
    /// computation `anchor_heading` anchors to. None for a zero reading.
    pub fn mag_heading_rad(&self, mag_body: [f32; 3]) -> Option<f32> {
        let m = Vector3::new(
            mag_body[0] - self.hard_iron[0],
            mag_body[1] - self.hard_iron[1],
            mag_body[2] - self.hard_iron[2],
        );
        if m.norm() < 1e-6 {
            return None;
        }
        let e = quat_to_euler(&self.q);
        // Rotate the corrected body field into a yaw-zeroed nav frame.
        let q0 = euler_to_quat(e[0], e[1], 0.0);
        let m0 = r_bn_mul(&q0, &m);
        // Sign matches NED and quat_to_euler's yaw.
        Some(-libm::atan2f(m0[1], m0[0]))
    }

    /// Seed the quaternion from a stationary accel reading — level board
    /// assumption, yaw set to zero (accel can't observe yaw, so the filter
    /// will converge on whatever the initial drift-free heading happens
    /// to be; a magnetometer would fix this).
    pub fn initialize_from_accel(&mut self, accel_body_g: [f32; 3]) {
        let ax = accel_body_g[0];
        let ay = accel_body_g[1];
        let az = accel_body_g[2];
        // Standard roll/pitch from accel; atan2 handles quadrants and sign
        // of az (az < 0 at rest in NED body).
        let roll  = libm::atan2f(-ay, -az);
        let pitch = libm::atan2f(ax, libm::sqrtf(ay * ay + az * az));
        let yaw   = 0.0;
        self.q = euler_to_quat(roll, pitch, yaw);
        // Bias starts at zero; the filter learns it via predict/update.
        self.bias = Vector3::zeros();
    }

    /// Predict one step. `gyro_body` is measured gyro in rad/s (body NED).
    /// Pass `dt` in seconds — the task should clamp to a sane range in
    /// case of missed samples; we don't clamp here.
    pub fn predict(&mut self, gyro_body: [f32; 3], dt: f32) {
        // Bias-corrected rate
        let w = Vector3::new(
            gyro_body[0] - self.bias[0],
            gyro_body[1] - self.bias[1],
            gyro_body[2] - self.bias[2],
        );

        // Quaternion update: q ← q ⊗ δq, δq = [1, ω·dt/2] (first-order,
        // valid for ω·dt ≪ 1; at 8 kHz, |ω·dt| ≤ 2000 dps · 125 µs ≈ 4 mrad).
        let half_dt = 0.5 * dt;
        let dq = [1.0, w[0] * half_dt, w[1] * half_dt, w[2] * half_dt];
        self.q = quat_mul(self.q, dq);
        quat_normalize(&mut self.q);

        // Covariance propagate, F · P · Fᵀ + Q·dt, with body-frame error.
        //   F = I + dt · [[ −[ω]×,  −I₃ ],
        //                 [    0,     0  ]]
        // We build F discretely and compute FPFᵀ; at 6x6 this is ~200
        // multiplies, trivial at 8 kHz on the H743 FPU.
        let wx = skew(&w);
        let mut f = SMatrix::<f32, 6, 6>::identity();
        // top-left 3x3 ← I − dt·[ω]×
        for i in 0..3 {
            for j in 0..3 {
                f[(i, j)] -= dt * wx[(i, j)];
            }
        }
        // top-right 3x3 ← −dt·I₃
        for i in 0..3 {
            f[(i, 3 + i)] = -dt;
        }

        let ft = f.transpose();
        self.p = f * self.p * ft;

        // Add Q·dt (diagonal): σ_g² · dt on δθ, σ_bw² · dt on δb.
        let q_theta = self.params.sigma_g * self.params.sigma_g * dt;
        let q_bias  = self.params.sigma_bw * self.params.sigma_bw * dt;
        for i in 0..3 {
            self.p[(i, i)]         += q_theta;
            self.p[(3 + i, 3 + i)] += q_bias;
        }
    }

    /// Gravity-reference accel update. `accel_body_g` is in units of g.
    /// Returns true if the update was applied (innovation gate passed).
    pub fn update_accel(&mut self, accel_body_g: [f32; 3]) -> bool {
        self.update_accel_sigma(accel_body_g, self.params.sigma_a)
    }

    /// Accel-update σ for the current body rate (`accel_r_rate_gain`).
    pub fn accel_sigma(&self, gyro_rad: [f32; 3]) -> f32 {
        let g = gyro_rad;
        let w = libm::sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
        self.params.sigma_a * (1.0 + self.params.accel_r_rate_gain * w)
    }

    /// `update_accel` with a per-call measurement σ (unit-vector scale), for
    /// callers that know the gravity assumption is weaker than usual -- e.g.
    /// no independent acceleration reference is available to compensate it.
    pub fn update_accel_sigma(&mut self, accel_body_g: [f32; 3], sigma_a: f32) -> bool {
        let a = Vector3::new(accel_body_g[0], accel_body_g[1], accel_body_g[2]);
        let norm = a.norm();
        if norm < 1e-6 {
            return false;
        }
        // Innovation gate: skip if off-unity by more than the gate.
        if libm::fabsf(norm - 1.0) > self.params.accel_gate {
            return false;
        }

        // Measurement: −a_body_unit (specific force → gravity direction).
        let z = -a / norm;

        // Predicted gravity unit vector in body: h = R(q)ᵀ · [0,0,1].
        // Using the third column of R(q) gives ẑ_body-in-nav, transposing
        // is the same as using the third row of R(q) — precompute it.
        let h = r_bn_row_z(&self.q);

        // H = [ [h]×, 0₃ ]  (body-frame error convention — see header).
        let hx = skew(&h);

        // Innovation y = z − h  (3-vector).
        let y = z - h;

        // S = H P Hᵀ + R  (3×3). H only touches top 3 rows of P:
        //   HP = [ hx · P_δθδθ,  hx · P_δθδb ]   (3×6)
        //   HPHᵀ = hx · P_δθδθ · hxᵀ            (3×3)
        let p_tt = self.p.fixed_view::<3, 3>(0, 0).into_owned();
        let p_tb = self.p.fixed_view::<3, 3>(0, 3).into_owned();
        let hp_tt = hx * p_tt;
        let mut s = hp_tt * hx.transpose();
        let r_meas = sigma_a * sigma_a;
        for i in 0..3 {
            s[(i, i)] += r_meas;
        }

        // Kalman gain K = P Hᵀ S⁻¹ (6×3). P Hᵀ:
        //   top    = P_δθδθ · hxᵀ    (3×3)
        //   bottom = P_δθδbᵀ · hxᵀ   (3×3)   [because H picks the top rows
        //                                      → PHᵀ picks the left cols via
        //                                      transpose; use P_bθ = P_tbᵀ]
        let p_bt = p_tb.transpose();
        let ph_top = p_tt * hx.transpose();
        let ph_bot = p_bt * hx.transpose();
        let s_inv = match s.try_inverse() {
            Some(m) => m,
            None => return false, // ill-conditioned — skip rather than diverge
        };
        let k_top = ph_top * s_inv;
        let k_bot = ph_bot * s_inv;

        // Error-state correction δx = K y
        let d_theta = k_top * y;
        let d_bias  = k_bot * y;

        // Apply attitude correction:  q ← q ⊗ [1, δθ/2]  (body-frame error).
        let dq = [1.0, d_theta[0] * 0.5, d_theta[1] * 0.5, d_theta[2] * 0.5];
        self.q = quat_mul(self.q, dq);
        quat_normalize(&mut self.q);

        // Apply bias correction.
        self.bias += d_bias;

        // Covariance update  P ← (I − K H) P. Again, H only touches the
        // top 3 rows, so  K H = [ [K_top · hx,  0],
        //                         [K_bot · hx,  0] ] ∈ R⁶ˣ⁶.
        let kh_tt = k_top * hx; // 3×3
        let kh_bt = k_bot * hx; // 3×3
        let mut kh = SMatrix::<f32, 6, 6>::zeros();
        for i in 0..3 {
            for j in 0..3 {
                kh[(i, j)]         = kh_tt[(i, j)];
                kh[(3 + i, j)]     = kh_bt[(i, j)];
            }
        }
        let i6 = SMatrix::<f32, 6, 6>::identity();
        self.p = (i6 - kh) * self.p;

        // Force symmetry — floating-point drift accumulates otherwise.
        let pt = self.p.transpose();
        self.p = (self.p + pt) * 0.5;

        true
    }

    /// Set the nav-frame reference geomagnetic field directly. The
    /// stored reference is always a unit vector — magnitude is
    /// discarded so hard-iron / scale errors can't leak into attitude.
    /// Returns false if the input has effectively zero magnitude.
    pub fn set_mag_reference(&mut self, mag_ref_nav: [f32; 3]) -> bool {
        let v = Vector3::new(mag_ref_nav[0], mag_ref_nav[1], mag_ref_nav[2]);
        let n = v.norm();
        if n < 1e-6 {
            return false;
        }
        self.mag_ref = v / n;
        self.mag_ref_set = true;
        true
    }

    /// Seed `mag_ref` from the first body-frame mag reading using the
    /// current quaternion (which should already have been seeded from
    /// accel). The filter then treats the boot heading as 0 yaw — the
    /// reference encodes "the field, in nav coords, at boot". Subsequent
    /// `update_mag` calls keep yaw self-consistent with that boot
    /// heading; absolute (true-north) heading needs an external source
    /// (declination + GPS) and a follow-up `set_mag_reference`.
    pub fn initialize_mag_from_first(&mut self, mag_body: [f32; 3]) -> bool {
        // Rotate body → nav with current q, then unit-normalise.
        let v_body = Vector3::new(
            mag_body[0] - self.hard_iron[0],
            mag_body[1] - self.hard_iron[1],
            mag_body[2] - self.hard_iron[2],
        );
        if v_body.norm() < 1e-6 {
            return false;
        }
        let v_nav = r_bn_mul(&self.q, &v_body);
        self.set_mag_reference([v_nav[0], v_nav[1], v_nav[2]])
    }

    /// Whether `mag_ref` has been seeded (true after either
    /// `set_mag_reference` or `initialize_mag_from_first`).
    pub fn mag_initialized(&self) -> bool {
        self.mag_ref_set
    }

    /// Anchor yaw to true north from a (raw) mag reading taken while
    /// level-and-still. Computes the tilt-compensated magnetic heading,
    /// adds declination, rebuilds the quaternion at that true heading, and
    /// reseeds `mag_ref` self-consistently with the measured field. The
    /// hard-iron offset is applied internally. Returns false on a
    /// zero-magnitude reading.
    pub fn anchor_heading(&mut self, mag_body: [f32; 3], declination_rad: f32) -> bool {
        let Some(psi_mag) = self.mag_heading_rad(mag_body) else {
            return false;
        };
        let m = Vector3::new(
            mag_body[0] - self.hard_iron[0],
            mag_body[1] - self.hard_iron[1],
            mag_body[2] - self.hard_iron[2],
        );
        let e = quat_to_euler(&self.q);
        let (roll, pitch) = (e[0], e[1]);
        let psi_true = psi_mag + declination_rad;
        // Rebuild q at the true heading, reseed the reference.
        self.q = euler_to_quat(roll, pitch, psi_true);
        let v_nav = r_bn_mul(&self.q, &m);
        self.set_mag_reference([v_nav[0], v_nav[1], v_nav[2]])
    }

    /// Magnetometer-reference update. `mag_body` is the raw field in any
    /// consistent unit (µT, mgauss, …) — only the direction is used.
    /// Returns true if the update was applied (innovation gate passed
    /// and the reference is set).
    pub fn update_mag(&mut self, mag_body: [f32; 3]) -> bool {
        if !self.mag_ref_set {
            return false;
        }
        let m = Vector3::new(
            mag_body[0] - self.hard_iron[0],
            mag_body[1] - self.hard_iron[1],
            mag_body[2] - self.hard_iron[2],
        );
        let norm = m.norm();
        if norm < 1e-6 {
            return false;
        }
        let z = m / norm;

        // Predicted unit field in body: h = R(q)ᵀ · m_ref_nav.
        // r_bn_mul gives R(q) · v_body; we want R(q)ᵀ · v_nav, so reuse
        // the helper with the inverse rotation.
        let h = r_nb_mul(&self.q, &self.mag_ref);

        // Innovation y = z − h. Magnitude-gate before paying for the
        // matrix ops — a saturated mag reading or strong local field
        // distortion blows past `mag_gate` and we skip the update.
        let y = z - h;
        if y.norm() > self.params.mag_gate {
            return false;
        }
        if self.params.mag_heading_only {
            return self.update_mag_heading(&z);
        }

        // H = [ [h]×, 0 ]  (body-frame error convention — same shape as
        // the accel update; only the reference vector changes).
        let hx = skew(&h);

        let p_tt = self.p.fixed_view::<3, 3>(0, 0).into_owned();
        let p_tb = self.p.fixed_view::<3, 3>(0, 3).into_owned();
        let hp_tt = hx * p_tt;
        let mut s = hp_tt * hx.transpose();
        let r_meas = self.params.sigma_m * self.params.sigma_m;
        for i in 0..3 {
            s[(i, i)] += r_meas;
        }

        let p_bt = p_tb.transpose();
        let ph_top = p_tt * hx.transpose();
        let ph_bot = p_bt * hx.transpose();
        let s_inv = match s.try_inverse() {
            Some(m) => m,
            None => return false,
        };
        let k_top = ph_top * s_inv;
        let k_bot = ph_bot * s_inv;

        let d_theta = k_top * y;
        let d_bias  = k_bot * y;

        let dq = [1.0, d_theta[0] * 0.5, d_theta[1] * 0.5, d_theta[2] * 0.5];
        self.q = quat_mul(self.q, dq);
        quat_normalize(&mut self.q);

        self.bias += d_bias;

        let kh_tt = k_top * hx;
        let kh_bt = k_bot * hx;
        let mut kh = SMatrix::<f32, 6, 6>::zeros();
        for i in 0..3 {
            for j in 0..3 {
                kh[(i, j)]         = kh_tt[(i, j)];
                kh[(3 + i, j)]     = kh_bt[(i, j)];
            }
        }
        let i6 = SMatrix::<f32, 6, 6>::identity();
        self.p = (i6 - kh) * self.p;

        let pt = self.p.transpose();
        self.p = (self.p + pt) * 0.5;

        true
    }

    /// Heading part of the mag update. `z`: measured unit field, body.
    ///
    /// The field is levelled with the estimate, and the angle between its
    /// horizontal part and the reference's is a rotation about world down.
    /// The gain is confined to that axis: the optimal gain would also move
    /// tilt, through the covariance between the two. The covariance update is
    /// therefore the Joseph form, which holds for any gain.
    fn update_mag_heading(&mut self, z: &Vector3<f32>) -> bool {
        let m = r_bn_mul(&self.q, z);
        let r = self.mag_ref;
        let level = libm::sqrtf(r[0] * r[0] + r[1] * r[1]);
        if level < 0.05 || libm::hypotf(m[0], m[1]) < 0.05 {
            return false; // field nearly vertical: it holds no heading
        }
        let y = libm::atan2f(r[1] * m[0] - r[0] * m[1], r[0] * m[0] + r[1] * m[1]);

        // H = [hᵀ | 0], h = world down in the body.
        let h = r_bn_row_z(&self.q);
        let p_tt = self.p.fixed_view::<3, 3>(0, 0).into_owned();
        let p_bt = self.p.fixed_view::<3, 3>(3, 0).into_owned();
        let sigma = self.params.sigma_m / level;
        let var = sigma * sigma;
        let s = h.dot(&(p_tt * h)) + var;
        if !(s > 0.0) {
            return false;
        }
        let k_top = h * (h.dot(&(p_tt * h)) / s);
        let k_bot = h * (h.dot(&(p_bt * h)) / s);
        let (d_theta, d_bias) = (k_top * y, k_bot * y);
        let dq = [1.0, d_theta[0] * 0.5, d_theta[1] * 0.5, d_theta[2] * 0.5];
        self.q = quat_mul(self.q, dq);
        quat_normalize(&mut self.q);
        self.bias += d_bias;

        let mut i_kh = SMatrix::<f32, 6, 6>::identity();
        let mut k = SMatrix::<f32, 6, 1>::zeros();
        for i in 0..3 {
            for j in 0..3 {
                i_kh[(i, j)] -= k_top[i] * h[j];
                i_kh[(3 + i, j)] -= k_bot[i] * h[j];
            }
            k[i] = k_top[i];
            k[3 + i] = k_bot[i];
        }
        self.p = i_kh * self.p * i_kh.transpose() + k * k.transpose() * var;
        let pt = self.p.transpose();
        self.p = (self.p + pt) * 0.5;
        true
    }

    /// Vector-reference update: `meas_body` (unit) is a body-frame direction
    /// known to equal the nav-frame direction `ref_nav` (unit). Same model
    /// as the mag update -- h = R(q)ᵀ·ref_nav, H = [[h]×, 0] -- with the
    /// reference supplied per call. Returns false on a degenerate input.
    ///
    /// Used for thrust-axis aiding (`thrust_axis_nav`): the body z axis is
    /// the thrust axis, and GPS acceleration gives its world direction.
    pub fn update_vector(&mut self, ref_nav: [f32; 3], meas_body: [f32; 3], sigma: f32) -> bool {
        let r = Vector3::new(ref_nav[0], ref_nav[1], ref_nav[2]);
        let z = Vector3::new(meas_body[0], meas_body[1], meas_body[2]);
        let (rn, zn) = (r.norm(), z.norm());
        if rn < 1e-6 || zn < 1e-6 || !(sigma > 0.0) {
            return false;
        }
        let r = r / rn;
        let z = z / zn;
        let h = r_nb_mul(&self.q, &r);
        let y = z - h;
        let hx = skew(&h);
        let p_tt = self.p.fixed_view::<3, 3>(0, 0).into_owned();
        let p_tb = self.p.fixed_view::<3, 3>(0, 3).into_owned();
        let mut s = hx * p_tt * hx.transpose();
        for i in 0..3 {
            s[(i, i)] += sigma * sigma;
        }
        let Some(s_inv) = s.try_inverse() else { return false };
        let k_top = p_tt * hx.transpose() * s_inv;
        let k_bot = p_tb.transpose() * hx.transpose() * s_inv;
        let d_theta = k_top * y;
        let d_bias = k_bot * y;
        let dq = [1.0, d_theta[0] * 0.5, d_theta[1] * 0.5, d_theta[2] * 0.5];
        self.q = quat_mul(self.q, dq);
        quat_normalize(&mut self.q);
        self.bias += d_bias;
        let kh_tt = k_top * hx;
        let kh_bt = k_bot * hx;
        let mut kh = SMatrix::<f32, 6, 6>::zeros();
        for i in 0..3 {
            for j in 0..3 {
                kh[(i, j)] = kh_tt[(i, j)];
                kh[(3 + i, j)] = kh_bt[(i, j)];
            }
        }
        self.p = (SMatrix::<f32, 6, 6>::identity() - kh) * self.p;
        let pt = self.p.transpose();
        self.p = (self.p + pt) * 0.5;
        true
    }

    /// Scalar yaw measurement update (e.g. GPS course-over-ground used as
    /// a heading reference). `yaw_meas` and the internal yaw are both
    /// "angle from north, clockwise positive"; the innovation is wrapped
    /// to [−π, π]. `sigma_yaw` (rad) should be generous — COG ≈ heading
    /// only approximately. Returns false if the innovation covariance is
    /// non-positive.
    pub fn update_yaw_reference(&mut self, yaw_meas: f32, sigma_yaw: f32) -> bool {
        use core::f32::consts::PI;
        let yaw_est = quat_to_euler(&self.q)[2];
        let mut y = yaw_meas - yaw_est;
        while y > PI {
            y -= 2.0 * PI;
        }
        while y < -PI {
            y += 2.0 * PI;
        }

        // H = [hᵀ | 0], h = body projection of world-down = r_bn_row_z(q).
        let h = r_bn_row_z(&self.q);
        let p_tt = self.p.fixed_view::<3, 3>(0, 0).into_owned();
        let p_tb = self.p.fixed_view::<3, 3>(0, 3).into_owned();

        let s = h.dot(&(p_tt * h)) + sigma_yaw * sigma_yaw;
        if !(s > 0.0) {
            return false;
        }
        // K = P Hᵀ / s  (6×1): top = P_tt·h, bottom = P_btᵀ·h.
        let k_top = (p_tt * h) / s;
        let k_bot = (p_tb.transpose() * h) / s;

        let d_theta = k_top * y;
        let d_bias = k_bot * y;

        let dq = [1.0, d_theta[0] * 0.5, d_theta[1] * 0.5, d_theta[2] * 0.5];
        self.q = quat_mul(self.q, dq);
        quat_normalize(&mut self.q);
        self.bias += d_bias;

        // P ← (I − K H) P, KH = [[k_top·hᵀ, 0], [k_bot·hᵀ, 0]].
        let kh_tt = k_top * h.transpose();
        let kh_bt = k_bot * h.transpose();
        let mut kh = SMatrix::<f32, 6, 6>::zeros();
        for i in 0..3 {
            for j in 0..3 {
                kh[(i, j)] = kh_tt[(i, j)];
                kh[(3 + i, j)] = kh_bt[(i, j)];
            }
        }
        let i6 = SMatrix::<f32, 6, 6>::identity();
        self.p = (i6 - kh) * self.p;
        let pt = self.p.transpose();
        self.p = (self.p + pt) * 0.5;
        true
    }

    /// Euler angles [roll, pitch, yaw] in radians (3-2-1 Tait-Bryan).
    pub fn euler(&self) -> [f32; 3] {
        quat_to_euler(&self.q)
    }

    /// Raw quaternion [w, x, y, z], body→nav.
    pub fn quaternion(&self) -> [f32; 4] {
        self.q
    }

    /// Current gyro bias estimate (rad/s, body frame).
    pub fn bias(&self) -> [f32; 3] {
        [self.bias[0], self.bias[1], self.bias[2]]
    }

    /// Attitude block of the error-state covariance, rad^2. Body-frame
    /// error convention: q_true = q_est * dq(dtheta). Read-only; used by
    /// the host simulation's consistency (NEES) check.
    pub fn attitude_cov(&self) -> [[f32; 3]; 3] {
        let mut c = [[0.0f32; 3]; 3];
        for (i, row) in c.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = self.p[(i, j)];
            }
        }
        c
    }

    /// Overwrite the attitude estimate (normalised); covariance unchanged.
    /// For tests and the host simulation.
    pub fn set_quaternion(&mut self, q: [f32; 4]) {
        self.q = q;
        quat_normalize(&mut self.q);
    }
}

// ---- Quaternion helpers ----
//
// Convention: q = [w, x, y, z], rotates body → nav. q_a ⊗ q_b applies
// q_b first then q_a (active rotation, Hamilton product).

fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn quat_normalize(q: &mut [f32; 4]) {
    let n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if n2 > 0.0 {
        let inv = 1.0 / libm::sqrtf(n2);
        q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
    } else {
        *q = [1.0, 0.0, 0.0, 0.0];
    }
}

/// Third row of R(q) (body→nav rotation matrix) — equivalently, the
/// nav-frame z-axis expressed in body coords, or R(q)ᵀ · [0,0,1].
fn r_bn_row_z(q: &[f32; 4]) -> Vector3<f32> {
    let w = q[0]; let x = q[1]; let y = q[2]; let z = q[3];
    Vector3::new(
        2.0 * (x * z - w * y),
        2.0 * (y * z + w * x),
        w * w - x * x - y * y + z * z,
    )
}

/// Apply R(q) to a body-frame vector (returns the vector in nav frame).
/// Direct quaternion sandwich: v_nav = q ⊗ [0, v_body] ⊗ q*.
fn r_bn_mul(q: &[f32; 4], v: &Vector3<f32>) -> Vector3<f32> {
    let w = q[0]; let x = q[1]; let y = q[2]; let z = q[3];
    // R(q) row-by-row (body→nav rotation matrix from Hamilton quaternion).
    let r00 = w * w + x * x - y * y - z * z;
    let r01 = 2.0 * (x * y - w * z);
    let r02 = 2.0 * (x * z + w * y);
    let r10 = 2.0 * (x * y + w * z);
    let r11 = w * w - x * x + y * y - z * z;
    let r12 = 2.0 * (y * z - w * x);
    let r20 = 2.0 * (x * z - w * y);
    let r21 = 2.0 * (y * z + w * x);
    let r22 = w * w - x * x - y * y + z * z;
    Vector3::new(
        r00 * v[0] + r01 * v[1] + r02 * v[2],
        r10 * v[0] + r11 * v[1] + r12 * v[2],
        r20 * v[0] + r21 * v[1] + r22 * v[2],
    )
}

/// Apply R(q)ᵀ to a nav-frame vector (returns the vector in body frame).
fn r_nb_mul(q: &[f32; 4], v: &Vector3<f32>) -> Vector3<f32> {
    let w = q[0]; let x = q[1]; let y = q[2]; let z = q[3];
    let r00 = w * w + x * x - y * y - z * z;
    let r01 = 2.0 * (x * y - w * z);
    let r02 = 2.0 * (x * z + w * y);
    let r10 = 2.0 * (x * y + w * z);
    let r11 = w * w - x * x + y * y - z * z;
    let r12 = 2.0 * (y * z - w * x);
    let r20 = 2.0 * (x * z - w * y);
    let r21 = 2.0 * (y * z + w * x);
    let r22 = w * w - x * x - y * y + z * z;
    // R(q)ᵀ — transpose of the above.
    Vector3::new(
        r00 * v[0] + r10 * v[1] + r20 * v[2],
        r01 * v[0] + r11 * v[1] + r21 * v[2],
        r02 * v[0] + r12 * v[1] + r22 * v[2],
    )
}

fn skew(v: &Vector3<f32>) -> Matrix3<f32> {
    Matrix3::new(
         0.0, -v[2],  v[1],
         v[2],  0.0, -v[0],
        -v[1], v[0],   0.0,
    )
}

fn euler_to_quat(roll: f32, pitch: f32, yaw: f32) -> [f32; 4] {
    let (sr, cr) = (libm::sinf(0.5 * roll),  libm::cosf(0.5 * roll));
    let (sp, cp) = (libm::sinf(0.5 * pitch), libm::cosf(0.5 * pitch));
    let (sy, cy) = (libm::sinf(0.5 * yaw),   libm::cosf(0.5 * yaw));
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

fn quat_to_euler(q: &[f32; 4]) -> [f32; 3] {
    let w = q[0]; let x = q[1]; let y = q[2]; let z = q[3];
    // Roll (x-axis rotation)
    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll = libm::atan2f(sinr_cosp, cosr_cosp);
    // Pitch (y-axis rotation) — clamp to ±π/2 at the singularity
    let sinp = 2.0 * (w * y - z * x);
    let pitch = if libm::fabsf(sinp) >= 1.0 {
        libm::copysignf(FRAC_PI_2, sinp)
    } else {
        libm::asinf(sinp)
    };
    // Yaw (z-axis rotation)
    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    let yaw = libm::atan2f(siny_cosp, cosy_cosp);
    [roll, pitch, yaw]
}

// ---- Host-side sanity tests ----
// Compiled out on the target (no_std embedded); run with `cargo test`
// on the host if you want to verify the math.
#[cfg(test)]
mod tests {
    use super::*;

    /// Disarmed, an inverted board legitimately reads +1 g: it must keep its
    /// accel update and get no thrust aid, or a board lying upside down
    /// would be estimated level and could pass the arming tilt gate.
    #[test]
    fn the_invariant_and_thrust_aid_act_only_while_armed() {
        let run = SF_INVARIANT_PERSIST + 5;
        assert!(!accel_window_excluded(false, run, false), "disarmed inverted excluded");
        assert!(accel_window_excluded(false, run, true));
        assert!(!accel_window_excluded(false, SF_INVARIANT_PERSIST - 1, true));
        assert!(accel_window_excluded(true, 0, false), "clipping excludes in any state");
        assert_eq!(thrust_aid_sigma(true, false, true), None);
        assert_eq!(thrust_aid_sigma(false, false, true), None);
        assert_eq!(thrust_aid_sigma(true, true, false), None);
        assert_eq!(thrust_aid_sigma(true, true, true), Some(THRUST_AID_SIGMA));
        assert_eq!(thrust_aid_sigma(false, true, true), Some(THRUST_AID_SIGMA_VALID));
    }

    #[test]
    fn hover_and_inverted_flight_are_plausible_and_an_inverted_axis_is_not() {
        assert!(!specific_force_implausible([0.0, 0.0, -1.0])); // hover
        assert!(!specific_force_implausible([0.3, -0.2, -2.5])); // pulling g
        assert!(!specific_force_implausible([0.0, 0.0, 0.0])); // free fall
        assert!(specific_force_implausible([0.0, 0.0, 1.0])); // z inverted
    }

    /// Thrust-axis aiding must pull a wrong estimate toward the truth when
    /// the GPS acceleration is consistent with the true tilt.
    #[test]
    fn thrust_axis_update_corrects_tilt_from_gps_acceleration() {
        // Truth: pitched -10 deg (nose down, NED), accelerating north at
        // g*tan(10 deg) with no drag. Estimate: level.
        let th = -10f32.to_radians();
        let a_n = -G_MPS2 * libm::tanf(th);
        let u = thrust_axis_nav([a_n, 0.0]);
        let truth = euler_to_quat(0.0, th, 0.0);
        let want = r_bn_mul(&truth, &Vector3::new(0.0, 0.0, 1.0));
        for i in 0..3 {
            assert!((u[i] - want[i]).abs() < 1e-5, "u {u:?} vs R e3 {want:?}");
        }
        let mut m = AttitudeMekf::new(MekfParams::default());
        for _ in 0..200 {
            m.update_vector(u, [0.0, 0.0, 1.0], 0.1);
        }
        assert!((m.euler()[1] - th).abs() < 0.5f32.to_radians(), "pitch {}", m.euler()[1]);
    }

    #[test]
    fn saturation_is_detected_on_either_rail_only() {
        assert!(accel_counts_saturated(&[0, i16::MAX, 0]));
        assert!(accel_counts_saturated(&[i16::MIN, 0, 0]));
        assert!(!accel_counts_saturated(&[i16::MAX - 1, i16::MIN + 1, -2048]));
    }

    /// Level, with the nose at heading psi, a north-and-down field reads as
    /// psi, with the hard-iron offset removed first.
    #[test]
    fn mag_heading_reads_the_nose_direction_when_level() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        let off = [70.0, -10.0, -35.0];
        m.set_hard_iron(off);
        for deg in [0.0f32, 45.0, 90.0, 135.0, -135.0, -90.0] {
            let psi = deg.to_radians();
            // The field as seen by a level body yawed to psi.
            let b = [19.0 * libm::cosf(psi), -19.0 * libm::sinf(psi), 45.0];
            let raw = [b[0] + off[0], b[1] + off[1], b[2] + off[2]];
            let h = m.mag_heading_rad(raw).unwrap();
            let err = libm::atan2f(libm::sinf(h - psi), libm::cosf(h - psi));
            assert!(err.abs() < 1e-3, "heading {deg} deg read as {} deg", h.to_degrees());
        }
    }

    /// Tilted, the heading is compensated: the same yaw reads the same
    /// heading at 20 degrees of roll and 10 of pitch.
    #[test]
    fn mag_heading_is_tilt_compensated() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        let (roll, pitch, psi) = (20f32.to_radians(), 10f32.to_radians(), 60f32.to_radians());
        m.q = euler_to_quat(roll, pitch, psi);
        let nav = Vector3::new(19.0, 0.0, 45.0);
        let body = r_nb_mul(&m.q, &nav);
        let h = m.mag_heading_rad([body[0], body[1], body[2]]).unwrap();
        let err = libm::atan2f(libm::sinf(h - psi), libm::cosf(h - psi));
        assert!(err.abs() < 1e-3, "read {} deg", h.to_degrees());
    }

    #[test]
    fn mag_heading_rejects_a_zero_reading() {
        let m = AttitudeMekf::new(MekfParams::default());
        assert!(m.mag_heading_rad([0.0; 3]).is_none());
    }

    fn approx(a: f32, b: f32, tol: f32) -> bool {
        libm::fabsf(a - b) < tol
    }

    #[test]
    fn level_at_rest_converges_to_zero_attitude() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);
        for _ in 0..100 {
            m.predict([0.0, 0.0, 0.0], 1.0 / 8000.0);
            m.update_accel([0.0, 0.0, -1.0]);
        }
        let [r, p, _y] = m.euler();
        assert!(approx(r, 0.0, 1e-3), "roll = {}", r);
        assert!(approx(p, 0.0, 1e-3), "pitch = {}", p);
    }

    #[test]
    fn tilted_accel_seeds_roll() {
        // 45° roll right → gravity vector in body is (0, −sin45, −cos45)
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, -0.7071, -0.7071]);
        let [r, p, _y] = m.euler();
        assert!(approx(r,  core::f32::consts::FRAC_PI_4, 1e-3), "roll = {}", r);
        assert!(approx(p, 0.0, 1e-3), "pitch = {}", p);
    }

    #[test]
    fn quat_mul_identity() {
        let q = [1.0, 0.0, 0.0, 0.0];
        let p = [0.5, 0.5, 0.5, 0.5];
        assert_eq!(quat_mul(q, p), p);
        assert_eq!(quat_mul(p, q), p);
    }

    #[test]
    fn mag_update_no_op_without_reference() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);
        assert!(!m.mag_initialized());
        // Should be a no-op (no panic, returns false) without a reference.
        assert!(!m.update_mag([20.0, 0.0, 35.0]));
    }

    #[test]
    fn mag_update_corrects_yaw_drift() {
        // Sit level; seed reference from "north pointing" body field.
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);

        // Mid-latitude-ish: 60° inclination, all in NED.
        // Body == nav at boot, so the body reading equals the reference.
        let mag_body_boot = [0.5_f32, 0.0, 0.866];
        assert!(m.initialize_mag_from_first(mag_body_boot));
        assert!(m.mag_initialized());

        // Now rotate the *quaternion* by +30° yaw — simulating gyro
        // drift the filter doesn't know about. The body-frame mag a
        // stationary chip would read becomes the reference rotated by
        // R(q_drift)ᵀ.
        let yaw_drift = 30.0_f32.to_radians();
        m.q = euler_to_quat(0.0, 0.0, yaw_drift);

        // Measured body field (truth chip at yaw=0): rotate the nav
        // reference into the *true* (yaw=0) body, which is the same as
        // the boot reading — but the filter believes the body frame is
        // rotated 30° from nav, so it expects something else.
        let z = mag_body_boot;

        // Fuse the mag a few times; level accel stays consistent so the
        // accel update doesn't pull pitch/roll either.
        for _ in 0..200 {
            m.predict([0.0, 0.0, 0.0], 1.0 / 8000.0);
            m.update_accel([0.0, 0.0, -1.0]);
            m.update_mag(z);
        }

        let [_r, _p, y] = m.euler();
        // Filter should have walked yaw back toward 0.
        assert!(y.abs() < 5.0_f32.to_radians(), "residual yaw = {} deg",
                y.to_degrees());
    }

    #[test]
    fn hard_iron_offset_does_not_bias_yaw() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);

        let offset = [8.0_f32, -4.0, 3.0];
        m.set_hard_iron(offset);

        // True field at boot heading; raw reading = true + offset.
        let true_body = [0.5_f32, 0.0, 0.866];
        let raw = [
            true_body[0] + offset[0],
            true_body[1] + offset[1],
            true_body[2] + offset[2],
        ];
        // Seed reference from the raw reading (cal subtracts internally).
        assert!(m.initialize_mag_from_first(raw));

        // Pretend the filter drifted +30° yaw; feed the same raw reading.
        let yaw_drift = 30.0_f32.to_radians();
        m.q = euler_to_quat(0.0, 0.0, yaw_drift);

        for _ in 0..200 {
            m.predict([0.0, 0.0, 0.0], 1.0 / 8000.0);
            m.update_accel([0.0, 0.0, -1.0]);
            m.update_mag(raw);
        }
        let y = m.euler()[2];
        assert!(y.abs() < 5.0_f32.to_radians(), "residual yaw = {} deg", y.to_degrees());
    }

    #[test]
    fn anchor_sets_true_heading() {
        // Nav field (NED): inclination 60°, declination 0 for the test.
        let f_nav = Vector3::new(0.5_f32, 0.0, 0.866);
        for &heading_deg in &[0.0_f32, 45.0, 90.0, 180.0, -120.0] {
            let psi = heading_deg.to_radians();
            // Body field a craft at this heading (level) would read.
            let q_true = euler_to_quat(0.0, 0.0, psi);
            let body = r_nb_mul(&q_true, &f_nav);

            let mut m = AttitudeMekf::new(MekfParams::default());
            m.initialize_from_accel([0.0, 0.0, -1.0]); // level, yaw 0
            assert!(m.anchor_heading([body[0], body[1], body[2]], 0.0));

            let y = m.euler()[2];
            let err = (y - psi).sin().abs(); // wrap-safe small-angle check
            assert!(err < 1.0e-2, "heading {} got {} deg", heading_deg, y.to_degrees());
        }
    }

    #[test]
    fn yaw_reference_corrects_drift() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);
        // Drift +30° yaw the filter doesn't know about.
        m.q = euler_to_quat(0.0, 0.0, 30.0_f32.to_radians());

        for _ in 0..50 {
            m.predict([0.0, 0.0, 0.0], 1.0 / 8000.0);
            m.update_accel([0.0, 0.0, -1.0]);
            m.update_yaw_reference(0.0, 0.26); // ~15° sigma, measured truth = 0
        }
        let [r, p, y] = m.euler();
        assert!(y.abs() < 10.0_f32.to_radians(), "residual yaw = {} deg", y.to_degrees());
        // Roll/pitch must not be disturbed by the yaw update.
        assert!(r.abs() < 2.0_f32.to_radians(), "roll = {} deg", r.to_degrees());
        assert!(p.abs() < 2.0_f32.to_radians(), "pitch = {} deg", p.to_degrees());
    }

    #[test]
    fn yaw_reference_wraps_innovation() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);
        m.q = euler_to_quat(0.0, 0.0, 179.0_f32.to_radians());
        // Measure −179°: true error is +2°, not −358°.
        for _ in 0..50 {
            m.predict([0.0, 0.0, 0.0], 1.0 / 8000.0);
            m.update_yaw_reference((-179.0_f32).to_radians(), 0.26);
        }
        let y = m.euler()[2].to_degrees();
        assert!(y > 178.0 || y < -178.0, "yaw drifted the long way: {}", y);
    }

    #[test]
    fn mag_update_innovation_gate_rejects_garbage() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        m.initialize_from_accel([0.0, 0.0, -1.0]);
        m.set_mag_reference([1.0, 0.0, 0.0]); // pure north for the test
        // Reading 180° flipped from reference — innovation magnitude is 2,
        // which exceeds the default gate of 0.5.
        assert!(!m.update_mag([-1.0, 0.0, 0.0]));
    }

    #[test]
    fn mag_reference_is_normalised() {
        let mut m = AttitudeMekf::new(MekfParams::default());
        // Pass a non-unit reference; stored vector must be a unit vector.
        assert!(m.set_mag_reference([300.0, 0.0, 400.0]));
        let n = m.mag_ref.norm();
        assert!((n - 1.0).abs() < 1e-6, "mag_ref norm = {}", n);
    }

    #[test]
    fn r_bn_and_r_nb_are_inverse() {
        // Random-ish quaternion (45° about x).
        let q = euler_to_quat(0.5, -0.3, 0.7);
        let v = Vector3::new(1.0, 2.0, 3.0);
        let rt = r_nb_mul(&q, &r_bn_mul(&q, &v));
        assert!((rt - v).norm() < 1e-5);
    }

    /// A bent magnetic field must turn the heading and leave tilt alone.
    #[test]
    fn mag_errors_reach_heading_only() {
        for only in [true, false] {
            let mut f = AttitudeMekf::new(MekfParams { mag_heading_only: only, ..MekfParams::default() });
            f.q = euler_to_quat(0.4, -0.2, 0.5);
            let reference = Vector3::new(0.42, 0.0, 0.9);
            f.set_mag_reference([reference[0], reference[1], reference[2]]);
            let clean = r_nb_mul(&f.q, &(reference / reference.norm()));
            let down = r_bn_row_z(&f.q);
            for _ in 0..400 {
                f.predict([0.0; 3], 0.01);
                f.update_mag([clean[0] + 0.03, clean[1] - 0.04, clean[2] + 0.05]);
            }
            let moved = libm::acosf(r_bn_row_z(&f.q).dot(&down).clamp(-1.0, 1.0)).to_degrees();
            assert!(if only { moved < 0.1 } else { moved > 0.5 }, "only {only}: tilt moved {moved} deg");
        }
    }

    #[test]
    fn mag_heading_update_finds_the_heading_when_banked() {
        let truth = euler_to_quat(0.5, 0.3, 1.0);
        let reference = Vector3::new(0.42, 0.1, 0.9);
        let m = r_nb_mul(&truth, &(reference / reference.norm()));
        let mut f = AttitudeMekf::new(MekfParams::default());
        f.q = euler_to_quat(0.5, 0.3, 0.7);
        f.set_mag_reference([reference[0], reference[1], reference[2]]);
        for _ in 0..300 {
            assert!(f.update_mag([m[0], m[1], m[2]]));
        }
        let e = f.euler();
        assert!((e[2] - 1.0).abs() < 0.02 && (e[0] - 0.5).abs() < 0.01 && (e[1] - 0.3).abs() < 0.01, "{e:?}");
    }
}
