// accel_mirror.rs — in-flight detection of a mirrored (sign-inverted)
// horizontal accelerometer axis.
//
// Why a dedicated check: a multirotor's thrust acts along body -z, so the
// body x/y specific force is drag only. A static x or y inversion mirrors
// that drag, and the mirrored reading is consistent with a mirrored tilt:
// the MEKF settles about twice the drag-induced tilt away and no innovation
// gate fires (sim/ITERATIONS.md, iteration 2). The only observable is the
// SIGN of the drag response: drag opposes relative air velocity, so with
// constant wind a change in ground velocity produces a change in body
// specific force of the opposite sign (Δf ≈ -J·Δu, J positive definite).
//
// Conventions: body FRD; specific force as the estimator receives it
// (hover reads [0, 0, -g]); GPS velocity NED; yaw ψ is the heading of
// body x from north toward east. Velocity is rotated into the heading
// frame by yaw only: tilt is kept out because under this fault the MEKF
// tilt is itself mirrored, and g·sin(tilt error) would swamp the drag.
//
// Method: a forgetting least-squares fit of the high-passed specific force
// on the high-passed heading-frame velocity, Δf = A·Δu. Healthy, A ≈ -J,
// so each diagonal element a_ii is negative; with axis i inverted, a_ii is
// positive. The decision uses z_i = a_ii / σ(a_ii), σ from the fit's own
// residual, so the threshold scales with the conditions: in calm air or
// without motion along an axis, that axis's drag response is below the
// noise and its z stays small. That is also where the fault costs least:
// the tilt error it induces is 2·drag/g.
//
// HEADING MUST BE KNOWN. With a heading error δ the fit is A ≈ -S·J·R(δ)ᵀ
// (S = axis signs): beyond about 45° the diagonal changes sign and a
// healthy accelerometer reads as inverted. The caller runs this only with
// a magnetometer-anchored heading; the relative boot heading is not
// enough. A heading-invariant test (det A changes sign under a reflection,
// not a rotation) was tried in sim-eval and rejected: it needs excitation
// in both axes, and the weakly excited axis made it false-trip on healthy
// runs. Both axes inverted is a 180° rotation in the plane and is not
// distinguishable from a heading error by this method.
//
// The firmware uses it as a warning only: in turbulence it can neither
// detect the fault nor reliably stay quiet (sim-eval `gusts`), so it never
// changes the estimate. Not modelled in the sim: linear rotor drag (larger
// on real airframes than the sim's quadratic body drag).

#[derive(Debug, Clone, Copy)]
pub struct MirrorParams {
    /// High-pass time constant applied to both signals, s: removes the
    /// steady wind-holding drag and the mean velocity.
    pub hp_tau_s: f32,
    /// Forgetting time constant of the fit, s.
    pub window_tau_s: f32,
    /// Fixes after priming before the fit is evaluated.
    pub warmup_fixes: u32,
    /// Trip while either axis's z = a_ii / σ(a_ii) exceeds z_trip.
    /// sim-eval, seeds 1-12: healthy runs reach 6.1 on single fixes, never
    /// for persist_fixes; inverted axes reach 20-38. At 4, the held-out
    /// gyro_sign_z runs (heading corrupted by the yaw gyro) tripped and
    /// diverged more often.
    pub z_trip: f32,
    /// Consecutive tripping fixes before the fault is declared.
    pub persist_fixes: u32,
    /// A fix gap longer than this restarts the high-pass; the fit is kept.
    pub max_fix_gap_s: f32,
    /// Fixes taken above this estimated tilt are skipped (and restart the
    /// high-pass), deg. The heading-frame drag model assumes body x/y are
    /// near horizontal; in hard manoeuvres they are not, and the residual
    /// is no longer white (sim-eval gps_dropout_10s: a healthy run tripped
    /// during a 30-37 deg recovery). Under this fault the tilt estimate is
    /// off by about 2·drag/g, a few degrees, so the gate does not block
    /// detection in ordinary flight.
    pub max_tilt_deg: f32,
    /// Evaluate an axis only when the fit explains at least this fraction
    /// of its specific-force variance (R²). 0 = off. In turbulence the
    /// wind, not the aircraft's own motion, dominates the drag, and a
    /// gust's drag leads the velocity it causes, which reads as an
    /// inversion. sim-eval, 12 seeds: gusts healthy false trips 2 -> 0
    /// (0.6), steady-wind detection 24 -> 18 of 24.
    pub min_r2: f32,
}

impl MirrorParams {
    pub const DEFAULT: Self = Self {
        hp_tau_s: 2.0,
        window_tau_s: 10.0,
        warmup_fixes: 50,
        z_trip: 6.0,
        persist_fixes: 20,
        max_fix_gap_s: 0.5,
        max_tilt_deg: 20.0,
        min_r2: 0.6,
    };
}

impl Default for MirrorParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}

type M2 = [[f32; 2]; 2];

fn det(m: &M2) -> f32 {
    m[0][0] * m[1][1] - m[0][1] * m[1][0]
}

fn inv(m: &M2) -> Option<M2> {
    let d = det(m);
    if !(d > 0.0) {
        return None;
    }
    Some([[m[1][1] / d, -m[0][1] / d], [-m[1][0] / d, m[0][0] / d]])
}

#[derive(Debug, Clone, Copy)]
pub struct AccelMirrorMonitor {
    p: MirrorParams,
    f_sum: [f32; 2],
    f_n: u32,
    primed: bool,
    u_mean: [f32; 2],
    f_mean: [f32; 2],
    /// Forgetting sums: Σ Δu Δuᵀ, Σ Δf Δuᵀ, Σ Δf Δfᵀ, Σ 1.
    suu: M2,
    sfu: M2,
    sff: M2,
    w: f32,
    fits: u32,
    run: u32,
    latched: bool,
    last: Option<[f32; 2]>,
}

impl AccelMirrorMonitor {
    pub const fn new(p: MirrorParams) -> Self {
        Self {
            p,
            f_sum: [0.0; 2],
            f_n: 0,
            primed: false,
            u_mean: [0.0; 2],
            f_mean: [0.0; 2],
            suu: [[0.0; 2]; 2],
            sfu: [[0.0; 2]; 2],
            sff: [[0.0; 2]; 2],
            w: 0.0,
            fits: 0,
            run: 0,
            latched: false,
            last: None,
        }
    }

    /// Accumulate one body-frame specific-force sample (x, y), m/s², as
    /// the estimator receives it. Called at the estimator rate.
    pub fn push_accel(&mut self, f_xy: [f32; 2]) {
        self.f_sum[0] += f_xy[0];
        self.f_sum[1] += f_xy[1];
        self.f_n += 1;
    }

    /// Process one GPS fix: horizontal velocity NED (m/s, before any
    /// low-speed deadband), estimated yaw (rad), estimated tilt (deg), time
    /// since the previous fix (s). Returns true on the fix that declares
    /// the fault.
    pub fn on_fix(&mut self, v_ne: [f32; 2], yaw_rad: f32, tilt_deg: f32, dt_s: f32) -> bool {
        let n = self.f_n;
        let f_sum = self.f_sum;
        self.f_sum = [0.0; 2];
        self.f_n = 0;
        if n == 0 || !(dt_s > 0.0) {
            return false;
        }
        if !(tilt_deg <= self.p.max_tilt_deg) {
            self.primed = false;
            self.run = 0;
            self.last = None;
            return false;
        }
        let f = [f_sum[0] / n as f32, f_sum[1] / n as f32];
        let (s, c) = (libm::sinf(yaw_rad), libm::cosf(yaw_rad));
        let u = [c * v_ne[0] + s * v_ne[1], -s * v_ne[0] + c * v_ne[1]];
        if !self.primed || dt_s > self.p.max_fix_gap_s {
            self.u_mean = u;
            self.f_mean = f;
            self.primed = true;
            self.run = 0;
            self.last = None;
            return false;
        }
        let a = (dt_s / self.p.hp_tau_s).min(1.0);
        for i in 0..2 {
            self.u_mean[i] += a * (u[i] - self.u_mean[i]);
            self.f_mean[i] += a * (f[i] - self.f_mean[i]);
        }
        let du = [u[0] - self.u_mean[0], u[1] - self.u_mean[1]];
        let df = [f[0] - self.f_mean[0], f[1] - self.f_mean[1]];
        let decay = libm::expf(-dt_s / self.p.window_tau_s);
        for i in 0..2 {
            for j in 0..2 {
                self.suu[i][j] = decay * self.suu[i][j] + du[i] * du[j];
                self.sfu[i][j] = decay * self.sfu[i][j] + df[i] * du[j];
                self.sff[i][j] = decay * self.sff[i][j] + df[i] * df[j];
            }
        }
        self.w = decay * self.w + 1.0;
        self.fits = self.fits.saturating_add(1);
        self.last = if self.fits >= self.p.warmup_fixes { self.z() } else { None };
        match self.last {
            Some(z) if z[0] > self.p.z_trip || z[1] > self.p.z_trip => {
                self.run = self.run.saturating_add(1)
            }
            _ => self.run = 0,
        }
        if !self.latched && self.run >= self.p.persist_fixes {
            self.latched = true;
            return true;
        }
        false
    }

    /// Per-axis z: z_i = a_ii / σ(a_ii), with A = Σfu·Σuu⁻¹, the residual
    /// covariance (Σff - A·Σfuᵀ)/w, and Var(a_ii) = Σres_ii·(Σuu⁻¹)_ii.
    /// Healthy, A ≈ -J and z_i < 0; axis i inverted, z_i > 0.
    fn z(&self) -> Option<[f32; 2]> {
        let suu_inv = inv(&self.suu)?;
        let m = &self.sfu;
        let a = [
            [m[0][0] * suu_inv[0][0] + m[0][1] * suu_inv[1][0], m[0][0] * suu_inv[0][1] + m[0][1] * suu_inv[1][1]],
            [m[1][0] * suu_inv[0][0] + m[1][1] * suu_inv[1][0], m[1][0] * suu_inv[0][1] + m[1][1] * suu_inv[1][1]],
        ];
        let mut z = [0.0f32; 2];
        for i in 0..2 {
            let res = (self.sff[i][i] - (a[i][0] * m[i][0] + a[i][1] * m[i][1])) / self.w;
            let var = res * suu_inv[i][i];
            if !(var > 0.0) {
                return None;
            }
            z[i] = a[i][i] / libm::sqrtf(var);
            let tot = self.sff[i][i] / self.w;
            if self.p.min_r2 > 0.0 && !(tot > 0.0 && 1.0 - res / tot >= self.p.min_r2) {
                z[i] = 0.0;
            }
        }
        Some(z)
    }

    /// Not evaluating (disarmed, heading not anchored): drop the samples
    /// accumulated since the last fix and restart the high-pass at the
    /// next one. The fit and a declared fault are kept.
    pub fn hold(&mut self) {
        self.f_sum = [0.0; 2];
        self.f_n = 0;
        self.primed = false;
        self.run = 0;
        self.last = None;
    }

    /// The fault has been declared (latched for the monitor's lifetime).
    pub fn fault(&self) -> bool {
        self.latched
    }

    /// Per-axis z (x, y) at the last fix: negative healthy, positive for
    /// an inverted axis. None while warming up or unexcited.
    pub fn last_statistic(&self) -> Option<[f32; 2]> {
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Velocity wanders in both axes; the specific force is linear drag
    /// -c·(u - w) in the true body frame plus deterministic pseudo-noise,
    /// with an axis sign and a heading-estimate offset.
    fn fly(sign: [f32; 2], heading_offset_deg: f32, c: f32, noise: f32) -> AccelMirrorMonitor {
        let mut m = AccelMirrorMonitor::new(MirrorParams::DEFAULT);
        let wind = [5.0f32, -2.0];
        let dt = 0.1f32;
        let yaw_true = 0.7f32;
        let yaw_est = yaw_true + heading_offset_deg.to_radians();
        let mut seed = 12345u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        for k in 0..600 {
            let t = k as f32 * dt;
            let v_ne = [0.8 * libm::sinf(0.9 * t), 0.6 * libm::sinf(0.53 * t + 1.0)];
            let (s, co) = (libm::sinf(yaw_true), libm::cosf(yaw_true));
            let rot = |v: [f32; 2]| [co * v[0] + s * v[1], -s * v[0] + co * v[1]];
            let u = rot(v_ne);
            let wb = rot(wind);
            let f = [
                -c * (u[0] - wb[0]) * sign[0] + noise * rnd(),
                -c * (u[1] - wb[1]) * sign[1] + noise * rnd(),
            ];
            m.push_accel(f);
            m.on_fix(v_ne, yaw_est, 5.0, dt);
        }
        m
    }

    #[test]
    fn healthy_accelerometer_reads_negative_with_a_small_heading_error() {
        for off in [0.0, 20.0, -30.0] {
            let m = fly([1.0, 1.0], off, 0.15, 0.02);
            assert!(!m.fault(), "offset {off}");
            let z = m.last_statistic().unwrap();
            assert!(z[0] < -4.0 && z[1] < -4.0, "offset {off}: {z:?}");
        }
    }

    #[test]
    fn single_inverted_axis_trips_and_the_other_stays_healthy() {
        for (sign, bad) in [([-1.0, 1.0], 0), ([1.0, -1.0], 1)] {
            for off in [0.0, 30.0] {
                let m = fly(sign, off, 0.15, 0.02);
                assert!(m.fault(), "sign {sign:?} offset {off}");
                let z = m.last_statistic().unwrap();
                assert!(z[bad] > 4.0 && z[1 - bad] < -4.0, "{sign:?} {off}: {z:?}");
            }
        }
    }

    /// Why the caller must gate on an anchored heading: at 180° a healthy
    /// accelerometer reads as both axes inverted.
    #[test]
    fn a_reversed_heading_reads_as_inverted() {
        assert!(fly([1.0, 1.0], 180.0, 0.15, 0.02).fault());
    }

    #[test]
    fn noise_without_drag_response_does_not_trip() {
        for sign in [[-1.0, 1.0], [1.0, 1.0]] {
            let m = fly(sign, 0.0, 0.0, 0.05);
            assert!(!m.fault());
            let z = m.last_statistic().unwrap();
            assert!(z[0].abs() < 4.0 && z[1].abs() < 4.0, "{z:?}");
        }
    }

    #[test]
    fn no_excitation_is_not_evaluated() {
        let mut m = AccelMirrorMonitor::new(MirrorParams::DEFAULT);
        for _ in 0..600 {
            m.push_accel([-0.3, 0.2]);
            m.on_fix([0.0, 0.0], 0.0, 0.0, 0.1);
        }
        assert!(m.last_statistic().is_none());
        assert!(!m.fault());
    }

    #[test]
    fn fixes_above_the_tilt_gate_are_skipped() {
        let mut m = AccelMirrorMonitor::new(MirrorParams::DEFAULT);
        for k in 0..600 {
            m.push_accel([0.1 * libm::sinf(k as f32 * 0.3), 0.0]);
            assert!(!m.on_fix([-libm::sinf(k as f32 * 0.3), 0.5], 0.0, 30.0, 0.1));
        }
        assert!(m.last_statistic().is_none());
    }

    #[test]
    fn hold_keeps_a_declared_fault() {
        let mut m = fly([-1.0, 1.0], 0.0, 0.15, 0.02);
        assert!(m.fault());
        m.hold();
        assert!(m.fault());
        assert!(m.last_statistic().is_none());
    }

    #[test]
    fn a_fix_without_accel_samples_is_ignored() {
        let mut m = AccelMirrorMonitor::new(MirrorParams::DEFAULT);
        assert!(!m.on_fix([1.0, 0.0], 0.0, 0.0, 0.1));
        assert!(m.last_statistic().is_none());
    }
}
