// gps_accel.rs — horizontal acceleration from GPS Doppler velocity.
//
// Exists to give the attitude estimator an acceleration reference that is
// INDEPENDENT of its own attitude. The MEKF's accel update treats the
// accelerometer as reading gravity, which is false whenever the aircraft
// accelerates; subtracting a known acceleration first restores that
// assumption. See attitude_mekf.rs.
//
// Independence is the whole point and it is easy to lose. Deriving the
// acceleration from the IMU (a_world = R(q)*f_body + g, which main.rs
// already computes for the position KF) is DEGENERATE: substituting it back
// gives f - R^T(R f + g) = -R^T g, exactly the predicted gravity, so the
// innovation is identically zero and the accel update silently stops
// working. GPS Doppler velocity is the only independent source available.
//
// Horizontal only, matching PosKF::update_gps_velocity: consumer vertical
// GPS velocity is noisy, and the tilt-induced error this corrects is
// horizontal by construction.
//
// The signal-to-noise looks unusable on paper -- 0.05 m/s of Doppler noise
// at 10 Hz differentiates to ~0.7 m/s2, against the ~2.6 m/s2 a 15 deg tilt
// produces. The error being removed is largely QUASI-STATIC -- a sustained
// tilt holding against wind, or the sustained acceleration of an upset --
// so the estimate can be filtered hard.
//
// The lag is not free. sim_sweep's measurement rotated the compensation by
// the TRUE attitude with no position loop closed on the estimate. In the
// firmware-faithful closed loop (sim-eval, sim/REPORT.md) the position loop
// produces real accelerations on the timescale of the filter, and a LONGER
// tau is worse: 1.0 s took nominal-hover tilt RMS from 2.4 to 8.2 deg.
// 0.35 s was adopted together with the accel window mean and MEKF sigma_a
// 0.3; alone it costs the fault scenarios (sim/ITERATIONS.md, iterations
// 11, 22 and 23).

/// Smoothing time constant, seconds: ~3.5 fixes at 10 Hz averaged.
pub const DEFAULT_TAU_S: f32 = 0.35;

/// Seconds without a fix after which the estimate is no longer trusted and
/// decays away.
pub const STALE_AFTER_S: f32 = 1.0;

/// Seconds over which a stale estimate decays to zero.
///
/// Decayed rather than dropped. A step change in the accel update's input
/// is a step in its innovation, which is its own transient -- precisely the
/// disturbance this whole mechanism exists to avoid.
pub const DECAY_S: f32 = 1.0;

/// Largest horizontal acceleration treated as physically real, m/s².
///
/// Bounds the one failure mode that losing GPS does not have. A lost
/// receiver fades the estimate out and leaves the aircraft exactly where it
/// was before this existed -- bounded, and no worse than the prior status
/// quo. A receiver that is WRONG has no such property: a multipath glitch
/// of 10 m/s across one 10 Hz fix differentiates to 100 m/s², over 10 g,
/// and would be handed to the attitude estimator as truth.
///
/// 20 m/s² is about 2 g, comfortably above anything the airframe can
/// produce horizontally (at 45 deg of tilt it is g·tan45 = 9.8) and far
/// below the numbers a bad fix generates. The gate upstream only checks
/// fix_mode and satellite count, which a corrupted fix passes.
pub const MAX_PLAUSIBLE_ACCEL_MS2: f32 = 20.0;

/// Remove a GPS-derived horizontal acceleration from a body-frame specific
/// force reading, leaving (approximately) the gravity direction that
/// `AttitudeMekf::update_accel` assumes.
///
/// `accel_g` is body specific force in g. `accel_ned` is world NED m/s²
/// from `GpsAccelEstimator::accel_ned`. `euler_rad` is the MEKF's own
/// [roll, pitch, yaw] (3-2-1), used only to rotate the correction into the
/// body frame; the magnitude and direction come from GPS, so an attitude
/// error mis-rotates a small correction rather than cancelling the
/// innovation. A zero `accel_ned` returns the input unchanged.
pub fn compensate_specific_force_g(
    accel_g: [f32; 3],
    accel_ned: [f32; 2],
    euler_rad: [f32; 3],
) -> [f32; 3] {
    if accel_ned == [0.0; 2] {
        return accel_g;
    }
    let e = euler_rad;
    let rot = nalgebra::Rotation3::from_euler_angles(e[0], e[1], e[2]);
    let ab = rot.inverse() * nalgebra::Vector3::new(accel_ned[0], accel_ned[1], 0.0);
    let g = crate::attitude_mekf::G_MPS2;
    [accel_g[0] - ab.x / g, accel_g[1] - ab.y / g, accel_g[2] - ab.z / g]
}

/// Update windows held by `DelayedCompensation` (10 ms each: 1.28 s).
pub const COMP_HISTORY: usize = 128;

/// Fixed part of the compensation delay, update windows (10 ms each),
/// for the lag of the GPS acceleration's own estimate (GpsAccelEstimator:
/// a first-order filter, tau 0.35 s, after differencing over one fix
/// interval). The value is not that lag (~0.4 s) but the choice of a
/// sim-eval sweep of 15, 20 and 30 windows: 30 gives the lowest tilt error
/// in manoeuvring scenarios, 15-20 the lowest in hover and with the fault
/// scenarios least regressed. The GPS transport latency is added to it.
/// Sim-eval (sim/ITERATIONS.md, iterations 26-27):
/// tilt RMSE airmode 1.63 -> 0.91 deg, gps_dropout_10s 2.46 -> 1.32,
/// nominal_hover 0.58 -> 0.52; accel_sign_x/y +2-3 % and held-out
/// gyro_sign_z divergences 6 -> 8 of 8, accepted as an exception by the
/// user (a delayed correction fights a wrong-signed sensor).
pub const COMP_D0_WINDOWS: usize = 20;

/// Delay-matched GPS compensation. The GPS acceleration describes the
/// aircraft some delay D ago (its estimate's lag plus the receiver's
/// latency), so it is subtracted from the specific force measured D
/// windows ago, at the attitude of that time, and the result is rotated
/// into the current body frame through the estimated relative rotation:
/// v_now = R(q_now)^T R(q_then) v_then. With D = 0 this is
/// `compensate_specific_force_g` on the current sample.
#[derive(Debug, Clone, Copy)]
pub struct DelayedCompensation {
    /// (specific force g, euler rad, quaternion body->nav) per window,
    /// newest at `head - 1`.
    hist: [([f32; 3], [f32; 3], [f32; 4]); COMP_HISTORY],
    head: usize,
    len: usize,
}

impl DelayedCompensation {
    pub const fn new() -> Self {
        Self { hist: [([0.0; 3], [0.0; 3], [1.0, 0.0, 0.0, 0.0]); COMP_HISTORY], head: 0, len: 0 }
    }

    /// Record this window and return its compensated specific force, g.
    /// `delay_windows` is clamped to the history held (the oldest window
    /// stands in during the first 1.28 s, and for a longer delay).
    pub fn compensate(
        &mut self,
        accel_g: [f32; 3],
        accel_ned: [f32; 2],
        euler_rad: [f32; 3],
        q_now: [f32; 4],
        delay_windows: usize,
    ) -> [f32; 3] {
        self.hist[self.head] = (accel_g, euler_rad, q_now);
        self.head = (self.head + 1) % COMP_HISTORY;
        self.len = (self.len + 1).min(COMP_HISTORY);
        let d = delay_windows.min(self.len - 1);
        if d == 0 {
            return compensate_specific_force_g(accel_g, accel_ned, euler_rad);
        }
        let (a, e, q) = self.hist[(self.head + 2 * COMP_HISTORY - 1 - d) % COMP_HISTORY];
        let c = compensate_specific_force_g(a, accel_ned, e);
        let uq = |q: [f32; 4]| {
            nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]))
        };
        let v = uq(q_now).inverse() * (uq(q) * nalgebra::Vector3::new(c[0], c[1], c[2]));
        [v.x, v.y, v.z]
    }
}

impl Default for DelayedCompensation {
    fn default() -> Self {
        Self::new()
    }
}

/// Horizontal acceleration estimated by differentiating GPS velocity.
#[derive(Debug, Clone, Copy)]
pub struct GpsAccelEstimator {
    last_vel: Option<[f32; 2]>,
    filtered: [f32; 2],
    tau_s: f32,
    since_fix_s: f32,
}

impl GpsAccelEstimator {
    pub const fn new(tau_s: f32) -> Self {
        Self { last_vel: None, filtered: [0.0; 2], tau_s, since_fix_s: 0.0 }
    }

    /// Advance time without a fix. Decays the estimate once GPS goes stale,
    /// so losing the receiver fades the compensation out instead of
    /// stepping it to zero.
    pub fn tick(&mut self, dt: f32) {
        self.since_fix_s += dt;
        if self.since_fix_s > STALE_AFTER_S {
            let k = (dt / DECAY_S).clamp(0.0, 1.0);
            self.filtered[0] -= self.filtered[0] * k;
            self.filtered[1] -= self.filtered[1] * k;
            // Drop the anchor too: differencing against a velocity from
            // before the outage would manufacture a huge false acceleration
            // on the first fix back.
            self.last_vel = None;
        }
    }

    /// Feed a fresh GPS velocity fix. `dt_s` is the interval since the
    /// previous one.
    pub fn update(&mut self, vn: f32, ve: f32, dt_s: f32) {
        let v = [vn, ve];
        if let Some(prev) = self.last_vel {
            if dt_s > 1e-3 {
                let alpha = (dt_s / self.tau_s).clamp(0.0, 1.0);
                for k in 0..2 {
                    // Clamp before filtering, not after: an unclamped
                    // outlier would otherwise contaminate the filter state
                    // and take several fixes to wash out.
                    let raw = ((v[k] - prev[k]) / dt_s)
                        .clamp(-MAX_PLAUSIBLE_ACCEL_MS2, MAX_PLAUSIBLE_ACCEL_MS2);
                    self.filtered[k] += (raw - self.filtered[k]) * alpha;
                }
            }
        }
        self.last_vel = Some(v);
        self.since_fix_s = 0.0;
    }

    /// Horizontal acceleration, world NED (m/s²). Zero until two fixes have
    /// arrived, and decaying to zero if GPS is lost.
    pub fn accel_ned(&self) -> [f32; 2] {
        self.filtered
    }

    /// Whether the estimate is currently backed by fresh fixes.
    pub fn is_fresh(&self) -> bool {
        self.last_vel.is_some() && self.since_fix_s <= STALE_AFTER_S
    }
}

impl Default for GpsAccelEstimator {
    fn default() -> Self {
        Self::new(DEFAULT_TAU_S)
    }
}

/// Specific force and GPS acceleration over the same stretch of time.
///
/// A velocity change between two fixes is the integral of acceleration over
/// that interval. Averaging the accelerometer over the same interval, and
/// smoothing both alike, leaves no lag between them to correct for, however
/// heavily they are smoothed.
///
/// The accelerometer is averaged in a frame carried along by the gyro alone.
/// The filter's own corrections do not enter it, so an old sample is not
/// wrong for having been taken at an attitude since corrected.
///
/// The pair is a vector seen from both sides: measured in the body, and
/// known in the world as a - g. In a turn that vector is not vertical, so
/// the comparison also holds heading.
///
/// The receiver's latency decides which stretch is the same one. It starts
/// from the caller's figure and is then learned here: with the wrong latency
/// the two differ by the latency error times the jerk, so speeding up and
/// slowing down in any direction show it. `gps_latency` needs climbs.
#[derive(Debug, Clone, Copy)]
pub struct MatchedForce {
    /// Running sum of the rotated specific force, m/s², per window, newest
    /// at `head - 1`, and the count of windows marked invalid.
    sum: [([f32; 3], u32); COMP_HISTORY],
    head: usize,
    len: usize,
    /// Body to gyro frame.
    q: nalgebra::UnitQuaternion<f32>,
    /// The filter's attitude at the end of the last window.
    q_filter: nalgebra::UnitQuaternion<f32>,
    last_vel: Option<[f32; 2]>,
    force: [f32; 3],
    accel: [f32; 2],
    /// Seconds since the pair was last renewed; `None` before the first.
    age_s: Option<f32>,
    tau_s: f32,
    /// Latency in use, s.
    latency_s: f32,
    /// Jerk squared seen so far, with forgetting: what the latency rests on.
    evidence: f32,
    /// Horizontal force over the previous interval, world, m/s².
    last_force: Option<[f32; 2]>,
}

/// Jerk squared, (m/s³)², that must accumulate before the learned latency
/// outweighs the caller's figure: about 2 s of brisk
/// manoeuvring.
const LATENCY_EVIDENCE: f32 = 400.0;
/// Share of the evidence kept per fix: a memory of about 100 s at 10 Hz.
const LATENCY_KEEP: f32 = 0.999;
/// Least jerk worth learning from, m/s³. Below it the receiver's noise
/// decides.
const LATENCY_MIN_JERK: f32 = 2.0;
/// Least horizontal acceleration that has a direction to speak of, m/s².
const LATENCY_MIN_ACCEL: f32 = 1.0;
const LATENCY_MAX_S: f32 = 0.5;

/// Smoothing, s, and measurement σ (unit vector) for the MEKF update, from a
/// scan in sim-eval (sim/ITERATIONS.md, iteration 28). No growth with body
/// rate: that was there for the lag this removes.
pub const MATCHED_TAU_S: f32 = 0.35;
pub const MATCHED_SIGMA: f32 = 0.2;

/// Length of one window, s: attitude_mekf::ACCEL_DECIMATION at 8 kHz.
const WINDOW_S: f32 = 0.01;

impl MatchedForce {
    pub fn new(tau_s: f32) -> Self {
        Self {
            sum: [([0.0; 3], 0); COMP_HISTORY],
            head: 0,
            len: 0,
            q: nalgebra::UnitQuaternion::identity(),
            q_filter: nalgebra::UnitQuaternion::identity(),
            last_vel: None,
            force: [0.0; 3],
            accel: [0.0; 2],
            age_s: None,
            tau_s,
            latency_s: 0.0,
            evidence: 0.0,
            last_force: None,
        }
    }

    fn unit(q: [f32; 4]) -> nalgebra::UnitQuaternion<f32> {
        nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]))
    }

    /// Record a window: its mean specific force, m/s², and the filter's
    /// attitude before this window's corrections.
    pub fn push(&mut self, accel: [f32; 3], q: [f32; 4], invalid: bool) {
        let q = Self::unit(q);
        self.q *= self.q_filter.inverse() * q;
        self.q.renormalize_fast();
        self.q_filter = q;
        let (last, bad) = if self.len == 0 {
            ([0.0; 3], 0)
        } else {
            self.sum[(self.head + COMP_HISTORY - 1) % COMP_HISTORY]
        };
        let f = self.q * nalgebra::Vector3::from(accel);
        self.sum[self.head] =
            ([last[0] + f.x, last[1] + f.y, last[2] + f.z], bad.wrapping_add(invalid as u32));
        self.head = (self.head + 1) % COMP_HISTORY;
        self.len = (self.len + 1).min(COMP_HISTORY);
        if self.head == 0 {
            // Once per history, take the sums back towards zero: they grow
            // without bound, and with them their rounding.
            let base = self.sum[0].0;
            for s in &mut self.sum {
                for i in 0..3 {
                    s.0[i] -= base[i];
                }
            }
        }
        if let Some(a) = self.age_s.as_mut() {
            *a += WINDOW_S;
        }
    }

    /// The filter's attitude after this window's corrections.
    pub fn corrected(&mut self, q: [f32; 4]) {
        self.q_filter = Self::unit(q);
    }

    /// Latency in use, s, and whether it was learned here.
    pub fn latency(&self) -> (f32, bool) {
        (self.latency_s, self.evidence > LATENCY_EVIDENCE)
    }

    /// A velocity fix, NED, `dt_s` after the last. `latency_s`: how long ago
    /// it was true, as far as the caller knows.
    pub fn on_fix(&mut self, v: [f32; 2], dt_s: f32, latency_s: f32) {
        if self.evidence == 0.0 {
            self.latency_s = latency_s.clamp(0.0, LATENCY_MAX_S);
        }
        let before = self.last_force.take();
        let Some(prev) = self.last_vel.replace(v) else { return };
        let windows = |s: f32| libm::roundf(s.max(0.0) / WINDOW_S) as usize;
        let (n, skip) = (windows(dt_s), windows(self.latency_s));
        if n == 0 || dt_s > STALE_AFTER_S || skip + n >= self.len {
            return;
        }
        let at = |back: usize| self.sum[(self.head + 2 * COMP_HISTORY - 1 - back) % COMP_HISTORY];
        let ((new, bad_new), (old, bad_old)) = (at(skip), at(skip + n));
        if bad_new != bad_old {
            return;
        }
        let accel = [(v[0] - prev[0]) / dt_s, (v[1] - prev[1]) / dt_s];
        if accel.iter().any(|a| !(libm::fabsf(*a) <= MAX_PLAUSIBLE_ACCEL_MS2)) {
            return;
        }
        let mean = |i: usize| (new[i] - old[i]) / n as f32;
        let level = self.q_filter
            * (self.q.inverse() * nalgebra::Vector3::new(mean(0), mean(1), mean(2)));
        let level = [level.x, level.y];
        self.last_force = Some(level);
        if let Some(b) = before {
            // Along the acceleration only. Across it, a wrong heading gives
            // the same difference as a wrong latency, and in a steady
            // circle, where all the jerk is across, nothing tells them
            // apart.
            let size = libm::hypotf(level[0], level[1]);
            let (dn, de) = (level[0] / size, level[1] / size);
            let jerk = ((level[0] - b[0]) * dn + (level[1] - b[1]) * de) / dt_s;
            let gap = (level[0] - accel[0]) * dn + (level[1] - accel[1]) * de;
            if size > LATENCY_MIN_ACCEL && libm::fabsf(jerk) > LATENCY_MIN_JERK {
                self.evidence = self.evidence * LATENCY_KEEP + jerk * jerk;
                self.latency_s = (self.latency_s + gap * jerk / (self.evidence + LATENCY_EVIDENCE))
                    .clamp(0.0, LATENCY_MAX_S);
            }
        }

        // The first pair, or the first after a gap, stands alone.
        let fresh = self.age_s.is_some_and(|a| a <= STALE_AFTER_S);
        let blend = if fresh { (dt_s / self.tau_s).min(1.0) } else { 1.0 };
        for i in 0..3 {
            self.force[i] += (mean(i) - self.force[i]) * blend;
        }
        for i in 0..2 {
            self.accel[i] += (accel[i] - self.accel[i]) * blend;
        }
        self.age_s = Some(0.0);
    }

    /// The pair now: the direction in the world, NED, and the same direction
    /// in the body, not normalised. `None` when GPS is stale or the
    /// aircraft is near free fall, where the direction means nothing.
    ///
    /// GPS vertical velocity is too noisy to use, so the vertical part is
    /// taken from the accelerometer, whose tilt error enters it only in the
    /// second order. `q` is the filter's attitude.
    pub fn pair(&self, q: [f32; 4]) -> Option<([f32; 3], [f32; 3])> {
        if !self.age_s.is_some_and(|a| a <= STALE_AFTER_S) {
            return None;
        }
        let body = self.q.inverse() * nalgebra::Vector3::from(self.force);
        let up = (Self::unit(q) * body).z;
        if up > -0.5 * crate::attitude_mekf::G_MPS2 {
            return None;
        }
        // Negated, as gravity: [0, 0, +g] when level and still.
        Some(([-self.accel[0], -self.accel[1], -up], [-body.x, -body.y, -body.z]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delayed_compensation_uses_the_window_d_ago_in_the_current_frame() {
        let mut dc = DelayedCompensation::new();
        let s = core::f32::consts::FRAC_1_SQRT_2;
        // Level, then yawed 90 deg (body x now points east).
        let q0 = [1.0, 0.0, 0.0, 0.0];
        let q90 = [s, 0.0, 0.0, s];
        for _ in 0..5 {
            dc.compensate([0.1, 0.0, -1.0], [0.0; 2], [0.0; 3], q0, 0);
        }
        // D = 0: the current sample, as compensate_specific_force_g.
        let now = dc.compensate([0.0, 0.0, -1.0], [0.0; 2], [0.0, 0.0, 1.5708], q90, 0);
        assert_eq!(now, [0.0, 0.0, -1.0]);
        // D = 1: the level window's body-x 0.1 g (north) reads as body -y now.
        let mut dc2 = DelayedCompensation::new();
        dc2.compensate([0.1, 0.0, -1.0], [0.0; 2], [0.0; 3], q0, 0);
        let v = dc2.compensate([0.0, 0.0, -1.0], [0.0; 2], [0.0, 0.0, 1.5708], q90, 1);
        assert!((v[0]).abs() < 1e-5 && (v[1] + 0.1).abs() < 1e-5 && (v[2] + 1.0).abs() < 1e-5, "{v:?}");
        // A delay longer than the history held uses the oldest window.
        let w = dc2.compensate([0.0, 0.0, -1.0], [0.0; 2], [0.0, 0.0, 1.5708], q90, 99);
        assert!((w[1] + 0.1).abs() < 1e-5, "{w:?}");
    }

    const DT: f32 = 0.1; // 10 Hz fixes

    #[test]
    fn constant_velocity_gives_zero_acceleration() {
        let mut e = GpsAccelEstimator::default();
        for _ in 0..50 {
            e.update(12.0, -3.0, DT);
        }
        let a = e.accel_ned();
        assert!(a[0].abs() < 1e-4 && a[1].abs() < 1e-4, "got {a:?}");
    }

    #[test]
    fn steady_acceleration_is_tracked() {
        let mut e = GpsAccelEstimator::default();
        let want = 2.5f32; // m/s^2 north
        let mut v = 0.0f32;
        for _ in 0..100 {
            v += want * DT;
            e.update(v, 0.0, DT);
        }
        let a = e.accel_ned();
        assert!((a[0] - want).abs() < 0.05, "north {a:?} should approach {want}");
        assert!(a[1].abs() < 0.01);
    }

    /// The first fix cannot produce an acceleration -- there is nothing to
    /// difference against. Returning something would be inventing data.
    #[test]
    fn a_single_fix_yields_nothing() {
        let mut e = GpsAccelEstimator::default();
        e.update(50.0, 50.0, DT);
        assert_eq!(e.accel_ned(), [0.0, 0.0]);
        assert!(e.is_fresh());
    }

    /// Losing GPS must FADE the estimate, not step it to zero: a
    /// discontinuous input to the accel update is its own transient.
    #[test]
    fn losing_gps_decays_the_estimate_rather_than_dropping_it() {
        let mut e = GpsAccelEstimator::default();
        let mut v = 0.0f32;
        for _ in 0..100 {
            v += 3.0 * DT;
            e.update(v, 0.0, DT);
        }
        let settled = e.accel_ned()[0];
        assert!(settled > 2.5, "should have tracked ~3, got {settled}");

        // Just past the staleness threshold: still substantial, not zeroed.
        for _ in 0..((STALE_AFTER_S / DT) as usize + 2) {
            e.tick(DT);
        }
        let just_stale = e.accel_ned()[0];
        assert!(!e.is_fresh());
        assert!(just_stale > settled * 0.7, "must not step to zero: {just_stale}");

        // And well past it, gone.
        for _ in 0..100 {
            e.tick(DT);
        }
        assert!(e.accel_ned()[0].abs() < 0.05, "should have faded out");
    }

    /// After an outage, the first fix back must not be differenced against a
    /// velocity from before it -- that would manufacture an enormous false
    /// acceleration at the worst moment.
    #[test]
    fn a_fix_after_an_outage_does_not_manufacture_acceleration() {
        let mut e = GpsAccelEstimator::default();
        e.update(0.0, 0.0, DT);
        for _ in 0..50 {
            e.tick(DT); // long gap
        }
        // Reappears moving fast, having accelerated unobserved.
        e.update(40.0, 0.0, DT);
        let a = e.accel_ned()[0];
        assert!(a.abs() < 0.5, "differenced across the gap: {a} m/s^2");
    }

    /// Noise is attenuated, which is the reason for filtering at all: raw
    /// differentiation of Doppler noise swamps the signal.
    #[test]
    fn filtering_attenuates_differentiation_noise() {
        use crate::sim::sensors::Rng;
        let mut rng = Rng::new(11);
        let mut e = GpsAccelEstimator::default();
        let (mut raw_sq, mut n) = (0.0f64, 0usize);
        for _ in 0..2000 {
            // Stationary, so all of this is noise.
            let v = 0.05 * rng.normal();
            let prev_raw = v / DT;
            raw_sq += (prev_raw * prev_raw) as f64;
            n += 1;
            e.update(v, 0.0, DT);
        }
        let raw_rms = (raw_sq / n as f64).sqrt() as f32;
        let filt = e.accel_ned()[0].abs();
        assert!(
            filt < raw_rms * 0.5,
            "filtered {filt} should be well under raw noise {raw_rms}"
        );
    }

    /// A bad fix is the failure mode losing GPS does not have: fading out
    /// leaves the aircraft at the prior status quo, whereas a wrong
    /// velocity actively misleads the attitude estimator. Bound it.
    #[test]
    fn an_implausible_velocity_jump_is_clamped() {
        let mut e = GpsAccelEstimator::default();
        e.update(0.0, 0.0, DT);
        // 10 m/s in one 10 Hz fix -> 100 m/s^2, over 10 g. No quad does
        // this; a multipath glitch does.
        e.update(10.0, 10.0, DT);
        for k in 0..2 {
            assert!(
                e.accel_ned()[k].abs() <= MAX_PLAUSIBLE_ACCEL_MS2,
                "axis {k} unclamped: {}",
                e.accel_ned()[k]
            );
        }
    }

    /// And the clamp must not corrupt the filter for long afterwards --
    /// clamping happens before filtering precisely so one outlier does not
    /// linger in the state.
    #[test]
    fn the_filter_recovers_quickly_after_a_glitch() {
        let mut e = GpsAccelEstimator::default();
        let mut v = 0.0f32;
        for _ in 0..50 {
            e.update(v, 0.0, DT); // stationary
        }
        e.update(10.0, 0.0, DT); // glitch
        v = 0.0;
        for _ in 0..40 {
            e.update(v, 0.0, DT); // back to stationary
        }
        assert!(
            e.accel_ned()[0].abs() < 0.2,
            "should have washed out, got {}",
            e.accel_ned()[0]
        );
    }

    /// Level, accelerating north at 2 m/s²: the accelerometer reads
    /// R^T(a - g) = (2, 0, -g)/g in g. Compensation must leave pure gravity.
    #[test]
    fn compensation_removes_a_known_acceleration_at_level() {
        let g = crate::attitude_mekf::G_MPS2;
        let f = [2.0 / g, 0.0, -1.0];
        let out = compensate_specific_force_g(f, [2.0, 0.0], [0.0; 3]);
        assert!(out[0].abs() < 1e-6 && out[1].abs() < 1e-6, "{out:?}");
        assert!((out[2] + 1.0).abs() < 1e-6, "{out:?}");
        assert_eq!(compensate_specific_force_g(f, [0.0, 0.0], [0.0; 3]), f);
    }

    /// The compensation rotates with `Rotation3::from_euler_angles(euler)`,
    /// not with the MEKF quaternion. The two must be the same rotation, or
    /// the correction is applied along the wrong body axes once tilted.
    #[test]
    fn euler_rotation_matches_the_mekf_quaternion() {
        use crate::attitude_mekf::{AttitudeMekf, MekfParams};
        let mut m = AttitudeMekf::new(MekfParams::default());
        // Drive to roll 20 / pitch -15 / yaw 70 deg-ish by integrating rates.
        for _ in 0..1000 {
            m.predict([0.35, -0.26, 1.22], 1e-3);
        }
        let e = m.euler();
        let q = m.quaternion();
        let rq = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            q[0], q[1], q[2], q[3],
        ));
        let re = nalgebra::Rotation3::from_euler_angles(e[0], e[1], e[2]);
        let v = nalgebra::Vector3::new(0.3, -1.1, 0.7);
        let d = rq.inverse() * v - re.inverse() * v;
        assert!(d.norm() < 1e-4, "euler/quaternion rotations disagree by {}", d.norm());
    }

    /// The circularity audit, as arithmetic rather than prose.
    ///
    /// An acceleration reference built from the IMU itself -- the PosKF
    /// predict input a = R(q_est) f + g -- makes the corrected measurement
    /// f - R(q_est)^T a / g = -R(q_est)^T e3, which IS the predicted gravity:
    /// the innovation is zero and the update cannot move the estimate.
    /// The GPS-derived reference has no such identity: from the same wrong
    /// estimate, the update moves the tilt toward the truth.
    #[test]
    fn imu_derived_reference_is_circular_and_gps_derived_is_not() {
        use crate::attitude_mekf::{AttitudeMekf, MekfParams};
        use nalgebra::{Rotation3, UnitQuaternion, Vector3};
        let tilt_err = |m: &AttitudeMekf, truth: &Rotation3<f32>| {
            let q = m.quaternion();
            let rq = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]));
            (rq * Vector3::z()).angle(&(truth * Vector3::z()))
        };
        // Truth: rolled 15 deg, accelerating 3 m/s2 east. Estimate: level.
        let truth = Rotation3::from_euler_angles(15f32.to_radians(), 0.0, 0.0);
        let g = crate::attitude_mekf::G_MPS2;
        let a_true = Vector3::new(0.0, 3.0, 0.0);
        let f_g = (truth.inverse() * (a_true - Vector3::new(0.0, 0.0, g))) / g;
        let f = [f_g.x, f_g.y, f_g.z];

        // sigma_a pinned: the property under test is structural, and the
        // 50-update convergence bound below should not move with tuning.
        let params = MekfParams { sigma_a: 0.08, ..MekfParams::default() };
        let mut circ = AttitudeMekf::new(params);
        let before = tilt_err(&circ, &truth);
        let e = circ.euler();
        let r_est = Rotation3::from_euler_angles(e[0], e[1], e[2]);
        let a_imu = r_est * f_g * g + Vector3::new(0.0, 0.0, g);
        let ab = r_est.inverse() * a_imu / g;
        let q0 = circ.quaternion();
        for _ in 0..50 {
            circ.update_accel([f[0] - ab.x, f[1] - ab.y, f[2] - ab.z]);
        }
        let q1 = circ.quaternion();
        for i in 0..4 {
            assert!((q0[i] - q1[i]).abs() < 1e-6, "circular reference moved q: {q0:?} -> {q1:?}");
        }

        let mut gps = AttitudeMekf::new(params);
        for _ in 0..50 {
            let c = compensate_specific_force_g(f, [a_true.x, a_true.y], gps.euler());
            gps.update_accel(c);
        }
        let after = tilt_err(&gps, &truth);
        assert!(after < 0.2 * before, "GPS reference failed to correct tilt: {before} -> {after} rad");
    }

    /// A real manoeuvre must still pass. The bound is above anything the
    /// airframe can do, not a limit on normal flight.
    #[test]
    fn a_hard_but_real_manoeuvre_is_not_clamped() {
        let mut e = GpsAccelEstimator::default();
        let want = 8.0f32; // ~0.8 g, a genuinely aggressive quad
        let mut v = 0.0f32;
        for _ in 0..100 {
            v += want * DT;
            e.update(v, 0.0, DT);
        }
        assert!((e.accel_ned()[0] - want).abs() < 0.2, "got {}", e.accel_ned()[0]);
    }

    /// A flight on a prescribed horizontal acceleration, with an attitude
    /// that leans as thrust requires and a filter that holds it with an
    /// error. Returns the last pair and the object.
    fn matched(
        accel: impl Fn(f32) -> [f32; 2],
        error: nalgebra::UnitQuaternion<f32>,
        latency_s: f32,
        told_s: f32,
        total_s: f32,
    ) -> (MatchedForce, Option<([f32; 3], [f32; 3])>, [f32; 4]) {
        use nalgebra::{UnitQuaternion, Vector3};
        let g = crate::attitude_mekf::G_MPS2;
        let mut m = MatchedForce::new(MATCHED_TAU_S);
        let mut v = vec![[0.0f32; 2]];
        let mut q = [1.0, 0.0, 0.0, 0.0];
        for k in 0..(total_s / 0.01) as usize {
            let a = accel(k as f32 * 0.01);
            let f = Vector3::new(a[0], a[1], -g);
            let truth = UnitQuaternion::rotation_between(&-Vector3::z(), &f).unwrap();
            let body = truth.inverse() * f;
            let est = error * truth;
            q = [est.w, est.i, est.j, est.k];
            m.push([body.x, body.y, body.z], q, false);
            m.corrected(q);
            let p = *v.last().unwrap();
            v.push([p[0] + a[0] * 0.01, p[1] + a[1] * 0.01]);
            let lag = (latency_s / 0.01).round() as usize;
            if k % 10 == 9 && k > lag {
                m.on_fix(v[v.len() - 1 - lag], 0.1, told_s);
            }
        }
        (m, m.pair(q), q)
    }

    fn circle(t: f32) -> [f32; 2] {
        let (s, c) = libm::sincosf(0.8 * t);
        [-6.4 * c, -6.4 * s]
    }

    /// The fault this replaces: in a steady turn the two must agree, with
    /// no error for the filter to chase.
    #[test]
    fn matched_force_agrees_in_a_steady_turn() {
        use nalgebra::{UnitQuaternion, Vector3};
        let (_, pair, q) = matched(circle, UnitQuaternion::identity(), 0.0, 0.0, 12.0);
        let (world, body) = pair.unwrap();
        let apart = (MatchedForce::unit(q) * Vector3::from(body)).angle(&Vector3::from(world));
        assert!(apart.to_degrees() < 0.5, "{} deg", apart.to_degrees());
        // And it is the turn that is compared, not gravity.
        assert!(Vector3::from(world).angle(&Vector3::z()).to_degrees() > 25.0, "{world:?}");
    }

    /// A filter in error, in tilt or in heading, sees exactly that error.
    #[test]
    fn matched_force_shows_tilt_and_heading_errors() {
        use nalgebra::{UnitQuaternion, Vector3};
        for axis in [Vector3::x_axis(), Vector3::z_axis()] {
            let error = UnitQuaternion::from_axis_angle(&axis, 0.1);
            let (_, pair, q) = matched(circle, error, 0.0, 0.0, 12.0);
            let (world, body) = pair.unwrap();
            let seen = MatchedForce::unit(q) * Vector3::from(body);
            let want = error * Vector3::from(world);
            assert!(seen.angle(&want).to_degrees() < 0.6, "{axis:?}: {seen:?} {want:?}");
            assert!(seen.angle(&Vector3::from(world)).to_degrees() > 2.0, "{axis:?}");
        }
    }

    #[test]
    fn matched_force_learns_the_latency_from_changes_of_speed() {
        let dash = |t: f32| [5.0 * libm::sinf(1.2 * t), 0.0];
        for (truth, told) in [(0.2, 0.0), (0.05, 0.3)] {
            let (m, ..) = matched(dash, nalgebra::UnitQuaternion::identity(), truth, told, 60.0);
            let (s, learned) = m.latency();
            assert!(learned && (s - truth).abs() < 0.03, "true {truth}, told {told}: {s} {learned}");
        }
    }

    /// In a steady circle a wrong heading looks like a latency. It must not
    /// be learned as one.
    #[test]
    fn matched_force_does_not_take_a_heading_error_for_latency() {
        let error = nalgebra::UnitQuaternion::from_axis_angle(&nalgebra::Vector3::z_axis(), 0.3);
        let (m, ..) = matched(circle, error, 0.1, 0.1, 60.0);
        assert!((m.latency().0 - 0.1).abs() < 0.03, "{:?}", m.latency());
    }

    #[test]
    fn matched_force_is_withdrawn_when_gps_stops_or_samples_are_bad() {
        let (mut m, pair, q) = matched(circle, nalgebra::UnitQuaternion::identity(), 0.0, 0.0, 5.0);
        assert!(pair.is_some());
        for _ in 0..120 {
            m.push([0.0, 0.0, -9.8], q, false);
        }
        assert!(m.pair(q).is_none(), "stale");
        // Velocity returns, but the accelerometer was clipping meanwhile.
        for k in 0..40 {
            m.push([0.0, 0.0, -9.8], q, true);
            if k % 10 == 9 {
                m.on_fix([0.0; 2], 0.1, 0.0);
            }
        }
        assert!(m.pair(q).is_none(), "clipped");
    }
}
