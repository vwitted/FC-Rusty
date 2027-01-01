//! The throttle profile a plant capture flies, and the RAM buffer it
//! lands in.
//!
//! Split out of `motor_test` and kept pure so the profile itself is
//! host-testable. What the profile does is a safety question as much as a
//! measurement one -- every step is real motors changing speed -- and
//! "does this ever command more than the ceiling" should be answerable by
//! a test, not by reading the loop.

use crate::plant_log::{PlantSample, CMD_SCALE};

/// One hold in the profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hold {
    /// Throttle percent for this hold.
    pub pct: u8,
    /// How long to stay there, milliseconds.
    pub ms: u16,
}

/// Hard ceiling on any commanded throttle, percent.
///
/// Same value as `motor_test::MAX_PCT` and asserted against the profile
/// below. Duplicated deliberately rather than imported: this module is
/// host-compiled and that one is not, and a ceiling that silently follows
/// another module's edit is not a ceiling.
pub const MAX_PCT: u8 = 25;

/// Lowest throttle that still spins reliably under load, percent.
///
/// Steps are taken FROM here rather than from zero. A step from a stopped
/// motor measures the ESC's startup ramp -- a commutation-detection
/// behaviour with its own logic -- rather than the closed-loop lag the
/// sim models, and it would fit a much longer time constant that is real
/// but irrelevant to flight.
pub const IDLE_PCT: u8 = 8;

/// The capture profile: alternating steps up and back to idle.
///
/// Up AND down matter. `omega^2` is not symmetric about a step (see
/// plant_fit), so a profile that only ever accelerates leaves the
/// deceleration lag unmeasured -- and deceleration is what a quad does
/// when it corrects an over-rotation, which is the case the rate loop's
/// stability actually depends on.
///
/// Returning to idle between steps also gives every step the same
/// starting point, so the four fits are comparable rather than each
/// starting wherever the last one ended.
///
/// 400 ms holds: long enough for ~13 time constants at the 30 ms the sim
/// assumes, so the asymptote is genuinely reached even if the real lag is
/// several times longer than expected.
pub const PROFILE: [Hold; 9] = [
    Hold { pct: IDLE_PCT, ms: 600 }, // settle before the first step
    Hold { pct: 15, ms: 400 },
    Hold { pct: IDLE_PCT, ms: 400 },
    Hold { pct: 20, ms: 400 },
    Hold { pct: IDLE_PCT, ms: 400 },
    Hold { pct: 25, ms: 400 },
    Hold { pct: IDLE_PCT, ms: 400 },
    Hold { pct: 12, ms: 400 }, // a small step: lag can vary with step size
    Hold { pct: IDLE_PCT, ms: 400 },
];

/// Capture sample rate.
///
/// 500 Hz is 2 ms resolution, ~15 points inside one 30 ms time constant.
/// Higher would cost buffer for very little: the telemetry itself only
/// updates once per DShot frame and the eRPM period is quantised to whole
/// microseconds, so the information content stops rising well before the
/// sample rate does.
pub const SAMPLE_HZ: u32 = 500;

/// Total profile duration, milliseconds.
pub const fn profile_ms() -> u32 {
    let mut total = 0u32;
    let mut i = 0;
    while i < PROFILE.len() {
        total += PROFILE[i].ms as u32;
        i += 1;
    }
    total
}

/// Samples the buffer must hold for the whole profile.
pub const fn capacity() -> usize {
    (profile_ms() * SAMPLE_HZ / 1000) as usize + 64 // margin for jitter
}

/// Commanded throttle percent at a given time into the profile, and
/// whether the profile has finished.
pub fn command_at(t_ms: u32) -> Option<u8> {
    let mut acc = 0u32;
    let mut i = 0;
    while i < PROFILE.len() {
        acc += PROFILE[i].ms as u32;
        if t_ms < acc {
            return Some(PROFILE[i].pct);
        }
        i += 1;
    }
    None
}

// ---- Thrust on a scale ----

/// Holds of the thrust capture, percent. Stopped at both ends, so that the
/// scale's own drift shows; up and then down, so that a falling battery does
/// too. 25 % is `MAX_PCT`, and enough: it is near the throttle that hovers.
pub const THRUST_PCT: [u8; 9] = [0, 10, 15, 20, 25, 20, 15, 10, 0];
/// Length of a hold. The speed is averaged from `THRUST_SETTLE_MS` to the
/// end, and the scale should be read in that time.
pub const THRUST_HOLD_MS: u32 = 6000;
pub const THRUST_SETTLE_MS: u32 = 2000;
/// Without an answer from a turning motor for this long, stop everything.
pub const THRUST_LOST_MS: u32 = 300;

/// Hold number and time into it at `t_ms`, or `None` at the end.
pub fn thrust_hold_at(t_ms: u32) -> Option<(usize, u32)> {
    let i = (t_ms / THRUST_HOLD_MS) as usize;
    (i < THRUST_PCT.len()).then_some((i, t_ms % THRUST_HOLD_MS))
}

/// Mean square electrical speed of each motor over a hold. The square,
/// because thrust goes as it.
#[derive(Debug, Clone, Copy, Default)]
pub struct HoldSpeed {
    mean_sq: [f32; 4],
    n: [u32; 4],
    /// Time since each motor last answered, ms.
    silent_ms: [f32; 4],
}

impl HoldSpeed {
    /// One telemetry reply per motor, `dt_ms` after the last. `t_ms` is the
    /// time into the hold.
    pub fn push(&mut self, t_ms: u32, period_us: [Option<u32>; 4], dt_ms: f32) {
        for m in 0..4 {
            match period_us[m].filter(|&p| p > 0) {
                Some(p) => {
                    self.silent_ms[m] = 0.0;
                    if t_ms >= THRUST_SETTLE_MS {
                        let w = 2.0e6 * core::f32::consts::PI / p as f32;
                        self.n[m] += 1;
                        self.mean_sq[m] += (w * w - self.mean_sq[m]) / self.n[m] as f32;
                    }
                }
                None => self.silent_ms[m] += dt_ms,
            }
        }
    }

    /// A motor that should be turning has gone quiet: a loose prop, a dead
    /// ESC, or no battery.
    pub fn lost(&self, t_ms: u32, pct: u8) -> bool {
        pct > 0
            && t_ms >= THRUST_SETTLE_MS
            && self.silent_ms.iter().any(|&s| s > THRUST_LOST_MS as f32)
    }

    /// RMS electrical speed, rad/s.
    pub fn rms(&self) -> [f32; 4] {
        self.mean_sq.map(libm::sqrtf)
    }
}

/// One hold of a thrust capture, as the host reads it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThrustHold {
    pub index: usize,
    pub pct: u8,
    /// RMS electrical speed per motor, rad/s.
    pub speed: [f32; 4],
}

/// `THRUST,<index>,<percent>,<speed x4>`.
pub fn parse_thrust_line(line: &str) -> Option<ThrustHold> {
    let mut f = line[line.find("THRUST,")? + 7..].split(',').map(str::trim);
    let (index, pct) = (f.next()?.parse().ok()?, f.next()?.parse().ok()?);
    let mut speed = [0.0; 4];
    for s in speed.iter_mut() {
        *s = f.next()?.parse().ok()?;
    }
    Some(ThrustHold { index, pct, speed })
}

/// Thrust per speed squared, from a scale.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThrustFit {
    /// N per (rad/s)², one motor, mechanical speed.
    pub k: f32,
    /// RMS of what the fit leaves, N.
    pub residual: f32,
    /// Exponent of speed that fits best. 2 in free air; well away from it,
    /// something else acted on the scale.
    pub exponent: f32,
}

/// Fit `thrust = k·Σω²` to rows of (Σω² over the motors, N). `None` unless
/// there are at least three rows with thrust, at two speeds or more that
/// differ by a quarter.
pub fn fit_thrust(rows: &[(f32, f32)]) -> Option<ThrustFit> {
    let good = || rows.iter().filter(|r| r.0 > 0.0 && r.1 > 0.0);
    let n = good().count();
    let (lo, hi) = good().fold((f32::MAX, 0.0f32), |(l, h), r| (l.min(r.0), h.max(r.0)));
    if n < 3 || hi < 1.5 * lo {
        return None;
    }
    let top = hi; // scaled, or the squares leave f32's range
    let (mut xy, mut xx) = (0.0f32, 0.0f32);
    for &(x, y) in good() {
        xy += x / top * y;
        xx += x / top * (x / top);
    }
    let k = xy / xx / top;
    let residual = libm::sqrtf(good().map(|&(x, y)| (y - k * x) * (y - k * x)).sum::<f32>() / n as f32);
    // Slope of log thrust against log speed.
    let (mut sx, mut sy, mut sxx, mut sxy) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
    for &(x, y) in good() {
        let (x, y) = (0.5 * libm::logf(x / top), libm::logf(y));
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    let m = n as f32;
    Some(ThrustFit { k, residual, exponent: (m * sxy - sx * sy) / (m * sxx - sx * sx) })
}

/// Fixed-point command value for a throttle percent, as stored in a
/// `PlantSample`.
pub fn cmd_units(pct: u8) -> u16 {
    (pct as f32 / 100.0 * CMD_SCALE) as u16
}

/// Fixed-size capture buffer.
///
/// A plain array rather than a ring: the profile has a known length and
/// wrapping would silently discard the beginning of the run, which is
/// where the first step is.
pub struct Capture<const N: usize> {
    samples: [PlantSample; N],
    len: usize,
    dropped: u32,
}

impl<const N: usize> Default for Capture<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Capture<N> {
    pub const fn new() -> Self {
        Self {
            samples: [PlantSample {
                t_ms: 0,
                cmd: [0; 4],
                period_us: [0; 4],
                gyro_dps10: [0; 3],
            }; N],
            len: 0,
            dropped: 0,
        }
    }

    /// Record one sample. Counts overruns instead of overwriting, so a
    /// buffer that turned out too small is visible in the dump rather
    /// than being a truncation nobody notices.
    pub fn push(&mut self, s: PlantSample) {
        if self.len < N {
            self.samples[self.len] = s;
            self.len += 1;
        } else {
            self.dropped = self.dropped.wrapping_add(1);
        }
    }

    pub fn as_slice(&self) -> &[PlantSample] {
        &self.samples[..self.len]
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Empty the buffer for another run without moving it. Rebuilding with
    /// `Capture::new()` would construct the whole array as a temporary --
    /// about 63 KB at the default capacity -- on the stack of the single
    /// task the capture build runs.
    pub fn clear(&mut self) {
        self.len = 0;
        self.dropped = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_hold_exceeds_the_ceiling() {
        // The safety property. If a future edit raises a hold above the
        // ceiling this fails at test time rather than on a bench with
        // props on.
        for h in PROFILE.iter() {
            assert!(h.pct <= MAX_PCT, "hold at {}% exceeds {}%", h.pct, MAX_PCT);
        }
    }

    #[test]
    fn the_profile_steps_both_up_and_down() {
        // A profile that only accelerates cannot measure the deceleration
        // lag, and omega^2 is not symmetric about a step.
        let mut up = 0;
        let mut down = 0;
        for w in PROFILE.windows(2) {
            if w[1].pct > w[0].pct {
                up += 1;
            } else if w[1].pct < w[0].pct {
                down += 1;
            }
        }
        assert!(up >= 3, "only {up} steps up");
        assert!(down >= 3, "only {down} steps down");
    }

    #[test]
    fn every_step_is_large_enough_for_the_fitter_to_see() {
        // plant_fit::MIN_STEP is 0.02 normalised, i.e. 2%. A hold pair
        // closer than that would be skipped and the profile would take
        // longer than it needs to for no data.
        for w in PROFILE.windows(2) {
            if w[0].pct != w[1].pct {
                let delta = (w[1].pct as i16 - w[0].pct as i16).unsigned_abs();
                assert!(delta >= 2, "step of {delta}% is below the detection floor");
            }
        }
    }

    #[test]
    fn steps_start_from_idle_not_from_a_stop() {
        // A step from zero measures the ESC's startup ramp, not the
        // closed-loop lag. No hold may be below the idle floor.
        for h in PROFILE.iter() {
            assert!(h.pct >= IDLE_PCT, "hold at {}% is below idle", h.pct);
        }
    }

    #[test]
    fn command_at_walks_the_profile_and_then_ends() {
        assert_eq!(command_at(0), Some(IDLE_PCT));
        assert_eq!(command_at(599), Some(IDLE_PCT));
        assert_eq!(command_at(600), Some(15));
        assert_eq!(command_at(999), Some(15));
        assert_eq!(command_at(1000), Some(IDLE_PCT));
        assert_eq!(command_at(profile_ms() - 1), Some(IDLE_PCT));
        assert_eq!(command_at(profile_ms()), None, "profile must terminate");
        assert_eq!(command_at(profile_ms() + 10_000), None);
    }

    #[test]
    fn the_buffer_holds_the_whole_profile() {
        // The capture is worthless if it stops before the last step, and
        // "it fitted three of four motors" is a confusing way to discover
        // an undersized buffer.
        let needed = (profile_ms() * SAMPLE_HZ / 1000) as usize;
        assert!(capacity() > needed, "{} <= {needed}", capacity());
    }

    #[test]
    fn the_profile_fits_in_a_u16_millisecond_timestamp() {
        // PlantSample::t_ms is u16. A profile longer than 65.5 s would
        // wrap it and produce a log that fits a nonsense time constant
        // without looking wrong.
        assert!(profile_ms() < u16::MAX as u32, "{} ms", profile_ms());
    }

    #[test]
    fn overrun_is_counted_not_silently_dropped() {
        let mut c: Capture<2> = Capture::new();
        for i in 0..5 {
            c.push(PlantSample { t_ms: i, ..PlantSample::default() });
        }
        assert_eq!(c.len(), 2);
        assert_eq!(c.dropped(), 3);
        // And what it kept is the START of the run, where the first step
        // is -- not the end.
        assert_eq!(c.as_slice()[0].t_ms, 0);
    }

    #[test]
    fn clear_empties_the_buffer_and_resets_overruns() {
        let s = PlantSample { t_ms: 1, cmd: [0; 4], period_us: [0; 4], gyro_dps10: [0; 3] };
        let mut c: Capture<2> = Capture::new();
        c.push(s);
        c.push(s);
        c.push(s);
        assert_eq!(c.dropped(), 1);
        c.clear();
        assert!(c.is_empty());
        assert_eq!(c.dropped(), 0);
        c.push(s);
        assert_eq!(c.len(), 1);
    }

    #[test]
    fn cmd_units_round_trip_through_the_sample() {
        let s = PlantSample { cmd: [cmd_units(25); 4], ..PlantSample::default() };
        assert!((s.cmd_f32(0) - 0.25).abs() < 1e-3);
    }

    #[test]
    fn the_thrust_profile_never_exceeds_the_ceiling_and_starts_and_ends_stopped() {
        assert!(THRUST_PCT.iter().all(|&p| p <= MAX_PCT));
        assert_eq!((THRUST_PCT[0], THRUST_PCT[8]), (0, 0));
        assert_eq!(thrust_hold_at(0), Some((0, 0)));
        assert_eq!(thrust_hold_at(THRUST_HOLD_MS * 4 + 10), Some((4, 10)));
        assert_eq!(thrust_hold_at(THRUST_HOLD_MS * 9), None);
    }

    #[test]
    fn a_hold_averages_settled_speed_only() {
        let mut h = HoldSpeed::default();
        // 5000 rad/s while settling, then 4000.
        for (t, w) in [(0, 5000.0f32), (1999, 5000.0), (2000, 4000.0), (5999, 4000.0)] {
            let p = (2.0e6 * core::f32::consts::PI / w) as u32;
            h.push(t, [Some(p), Some(p), Some(p), None], 0.125);
        }
        let s = h.rms();
        assert!((s[0] - 4000.0).abs() < 5.0 && s[3] == 0.0, "{s:?}");
    }

    #[test]
    fn a_motor_gone_quiet_stops_the_run() {
        let mut h = HoldSpeed::default();
        let all = [Some(1000); 4];
        let one_dead = [Some(1000), None, Some(1000), Some(1000)];
        h.push(2000, all, 0.125);
        for _ in 0..2000 {
            h.push(2500, one_dead, 0.125); // 250 ms
        }
        assert!(!h.lost(2500, 20), "a short gap is telemetry loss");
        for _ in 0..1000 {
            h.push(2600, one_dead, 0.125);
        }
        assert!(h.lost(2600, 20));
        assert!(!h.lost(2600, 0), "stopped motors do not answer");
        h.push(2601, all, 0.125);
        assert!(!h.lost(2601, 20));
    }

    /// As a kitchen scale reads: 3 % errors, and the motors unequal.
    #[test]
    fn recovers_k_thrust() {
        let k = 4.1e-6f32;
        let noise = [0.02, -0.03, 0.01, 0.03, -0.02, -0.01, 0.0];
        let rows: Vec<(f32, f32)> = [520.0f32, 610.0, 680.0, 740.0, 675.0, 605.0, 515.0]
            .iter()
            .zip(noise)
            .map(|(w, e)| {
                let sum = 4.0 * w * w;
                (sum, k * sum * (1.0 + e))
            })
            .collect();
        let f = fit_thrust(&rows).unwrap();
        assert!((f.k / k - 1.0).abs() < 0.02 && (f.exponent - 2.0).abs() < 0.15, "{f:?}");
    }

    #[test]
    fn a_disturbed_scale_shows_in_the_exponent() {
        // Wash on the platform takes back a part that grows with speed.
        let rows: Vec<(f32, f32)> = [500.0f32, 600.0, 700.0, 800.0]
            .iter()
            .map(|w| (4.0 * w * w, 1.0e-3 * w * w * (w / 800.0)))
            .collect();
        assert!(fit_thrust(&rows).unwrap().exponent > 2.7);
    }

    #[test]
    fn rejects_a_single_level() {
        assert!(fit_thrust(&[(1.0e6, 4.0), (1.01e6, 4.1), (0.99e6, 3.9)]).is_none());
        assert!(fit_thrust(&[(1.0e6, 4.0), (2.0e6, 8.0)]).is_none());
        assert!(fit_thrust(&[]).is_none());
    }

    #[test]
    fn thrust_lines_are_read_back() {
        let h = parse_thrust_line("9.1 INFO  THRUST,3,20,4712.5,4650,4700,4633.25").unwrap();
        assert_eq!((h.index, h.pct, h.speed), (3, 20, [4712.5, 4650.0, 4700.0, 4633.25]));
        assert!(parse_thrust_line("THRUST CAPTURE -- PROPS ON").is_none());
        assert!(parse_thrust_line("THRUST_END,9").is_none());
    }
}
