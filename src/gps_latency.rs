// gps_latency.rs — in-flight estimate of the GPS measurement-to-arrival
// delay from IMU and GPS velocity.
//
// Why: every GPS input is fused when it arrives, as if it described the
// aircraft at that moment; it describes the aircraft one latency earlier.
// Without a PPS line the FC cannot relate the receiver's timestamps to its
// own clock, so the delay is estimated from the data: the IMU's kinematic
// acceleration, integrated over a fix interval, must equal the change in
// GPS velocity across that interval -- but only when the IMU window is
// shifted back by the true latency. Manoeuvres (tilt changes, which turn
// the thrust vector) make the match sharp; steady flight makes it flat.
//
// Conventions: NED world frame; `a_ned` is kinematic acceleration,
// R(q)·f + g, with f the body specific force (hover f = [0, 0, -g]).
// Called once per estimator tick (TICK_S) and once per GPS velocity fix.
//
// Method: for each candidate lag L (0..=MAX_LAG_TICKS ticks) the residual
// r_L = Δv_gps - ∫a over the span ending L ticks before arrival, per
// horizontal axis, where Δv_gps is the velocity change since the fix about
// `span_s` earlier (measurement interval from the receiver's epochs). A lag
// error δ leaves r ≈ -δ·(a(t) - a(t - span)), which grows with the span,
// while the GPS noise in Δv comes from its two end fixes only: spans of a
// second beat fix-to-fix differences (sim-eval: standard error 14-50 ms
// after 30 s at 0.1 s spans). Constant offsets (accel bias, a slowly varying tilt
// error times g) are removed by subtracting the residual's running mean,
// so J_L = Σ w·r² - (Σ w·r)²/W, with exponential forgetting. The estimate
// is the minimum of J, refined by a parabola through its neighbours; its
// standard error is sqrt((J_min/W) / c), c the parabola's curvature, the
// usual one-parameter least-squares figure. It is reported only once that
// error is small and the record is long enough.
//
// What it measures is the total effective delay: receiver solution time,
// any receiver-internal velocity filtering, transport, parsing, and the
// quantisation of arrival to the estimator tick.

/// Estimator tick, s: the rate `push_accel` is called (pos_kf_task, 100 Hz).
pub const TICK_S: f32 = 0.01;
/// Largest candidate lag, ticks (0.5 s).
pub const MAX_LAG_TICKS: usize = 50;
const N_LAGS: usize = MAX_LAG_TICKS + 1;
/// Longest span used, ticks; a longer one (a gap in fixes) is skipped.
const MAX_SPAN_TICKS: usize = 200;
const BUF: usize = 256;
/// Fix history kept for spans.
const FIX_HIST: usize = 32;

#[derive(Debug, Clone, Copy)]
pub struct LatencyParams {
    /// Forgetting time constant, s.
    pub window_tau_s: f32,
    /// Report only once the standard error is below this, s.
    pub max_se_s: f32,
    /// ... and at least this many fixes have been used.
    pub min_fixes: u32,
    /// Velocity-change span, s.
    pub span_s: f32,
    /// Axes used, N, E, D. Default vertical only. Horizontal IMU
    /// acceleration is R(q)·f with q the MEKF attitude, whose tilt errors
    /// under latency are lagged copies of the acceleration (the GPS
    /// compensation is late): sim-eval, 0.2 s true latency, horizontal
    /// estimates spread 0.13-0.23 s across seeds, 0.205-0.216 with the
    /// true acceleration. Vertical acceleration depends on tilt only to
    /// second order: 0.194-0.204 s, standard error ~7 ms, in flights with
    /// climbs and descents. Needs the receiver's vertical velocity (UBX
    /// NAV-PVT velD; NMEA has none).
    pub axes: [bool; 3],
}

impl LatencyParams {
    pub const DEFAULT: Self = Self { window_tau_s: 60.0, max_se_s: 0.01, min_fixes: 100, span_s: 1.0, axes: [false, false, true] };
}

#[derive(Debug, Clone, Copy)]
pub struct GpsLatencyEstimator {
    p: LatencyParams,
    /// Running integral of kinematic acceleration N, E (IMU velocity up to
    /// a constant) per tick; `head` is the next slot, `ticks` the count.
    cum: [[f32; 3]; BUF],
    head: usize,
    ticks: u32,
    /// Recent fixes: (velocity N, E; epoch time s, accumulated from the
    /// intervals; arrival tick). `nfix` valid, newest at `fix_head - 1`.
    fix: [([f32; 3], f32, u32); FIX_HIST],
    fix_head: usize,
    nfix: usize,
    epoch_s: f32,
    /// Σw·r, Σw·r² per lag (both axes summed in the second), W.
    s1: [[f32; 3]; N_LAGS],
    s2: [f32; N_LAGS],
    w: f32,
    fixes: u32,
    last: Option<(f32, f32)>,
}

impl GpsLatencyEstimator {
    pub const fn new(p: LatencyParams) -> Self {
        Self {
            p,
            cum: [[0.0; 3]; BUF],
            head: 0,
            ticks: 0,
            fix: [([0.0; 3], 0.0, 0); FIX_HIST],
            fix_head: 0,
            nfix: 0,
            epoch_s: 0.0,
            s1: [[0.0; 3]; N_LAGS],
            s2: [0.0; N_LAGS],
            w: 0.0,
            fixes: 0,
            last: None,
        }
    }

    /// One estimator tick's kinematic acceleration, NED, m/s².
    pub fn push_accel(&mut self, a_ned: [f32; 3]) {
        let prev = self.cum[(self.head + BUF - 1) % BUF];
        self.cum[self.head] = core::array::from_fn(|i| prev[i] + a_ned[i] * TICK_S);
        self.head = (self.head + 1) % BUF;
        self.ticks = self.ticks.wrapping_add(1);
    }

    /// Integral of acceleration over the `n` ticks ending `l` ticks before
    /// the newest.
    fn imu_dv(&self, l: usize, n: usize) -> [f32; 3] {
        let end = self.cum[(self.head + 2 * BUF - 1 - l) % BUF];
        let start = self.cum[(self.head + 2 * BUF - 1 - l - n) % BUF];
        core::array::from_fn(|i| end[i] - start[i])
    }

    /// A GPS velocity fix arrived on this tick (after this tick's
    /// `push_accel`). `interval_s`: time since the previous fix's
    /// measurement (the epoch difference); a gap longer than the span
    /// restarts the history.
    pub fn on_fix(&mut self, v_ned: [f32; 3], interval_s: f32) {
        if !(interval_s > 0.0) || interval_s > self.p.span_s {
            self.nfix = 0;
        }
        self.epoch_s += interval_s.max(0.0);
        self.fix[self.fix_head] = (v_ned, self.epoch_s, self.ticks);
        self.fix_head = (self.fix_head + 1) % FIX_HIST;
        self.nfix = (self.nfix + 1).min(FIX_HIST);
        // The newest earlier fix at least span_s before this one.
        let mut base = None;
        for k in 1..self.nfix {
            let f = self.fix[(self.fix_head + FIX_HIST - 1 - k) % FIX_HIST];
            if self.epoch_s - f.1 >= self.p.span_s - 0.5 * TICK_S {
                base = Some(f);
                break;
            }
        }
        let Some((v0, e0, _)) = base else { return };
        let n = libm::roundf((self.epoch_s - e0) / TICK_S) as usize;
        if n == 0 || n > MAX_SPAN_TICKS || (self.ticks as usize) < MAX_LAG_TICKS + n + 1 {
            return;
        }
        let dv: [f32; 3] = core::array::from_fn(|i| v_ned[i] - v0[i]);
        let decay = libm::expf(-interval_s / self.p.window_tau_s);
        for l in 0..N_LAGS {
            let iv = self.imu_dv(l, n);
            let mut r2 = 0.0;
            for i in 0..3 {
                let r = if self.p.axes[i] { dv[i] - iv[i] } else { 0.0 };
                self.s1[l][i] = decay * self.s1[l][i] + r;
                r2 += r * r;
            }
            self.s2[l] = decay * self.s2[l] + r2;
        }
        self.w = decay * self.w + 1.0;
        self.fixes = self.fixes.saturating_add(1);
        // Consecutive spans overlap by all but one fix interval, so the
        // residuals are correlated over span/interval samples; the
        // standard error is inflated by the square root of that.
        let overlap = (self.p.span_s / interval_s.max(TICK_S)).max(1.0);
        self.last = self.solve().map(|(l, se)| (l, se * libm::sqrtf(overlap)));
    }

    fn cost(&self, l: usize) -> f32 {
        let m = self.s1[l].iter().map(|x| x * x).sum::<f32>() / self.w;
        (self.s2[l] - m).max(0.0)
    }

    /// (latency s, standard error s) from the current sums.
    fn solve(&self) -> Option<(f32, f32)> {
        if self.w <= 2.0 {
            return None;
        }
        let mut best = 0;
        for l in 1..N_LAGS {
            if self.cost(l) < self.cost(best) {
                best = l;
            }
        }
        if best == 0 || best == MAX_LAG_TICKS {
            // At the edge of the search: no bracketing minimum.
            let lat = best as f32 * TICK_S;
            return Some((lat, f32::INFINITY));
        }
        let (jm, j0, jp) = (self.cost(best - 1), self.cost(best), self.cost(best + 1));
        let c = 0.5 * (jm + jp - 2.0 * j0);
        if !(c > 0.0) {
            return Some((best as f32 * TICK_S, f32::INFINITY));
        }
        let off = ((jm - jp) / (4.0 * c)).clamp(-0.5, 0.5);
        let j_min = (j0 - c * off * off).max(0.0);
        let se_ticks = libm::sqrtf((j_min / self.w) / c);
        Some(((best as f32 + off) * TICK_S, se_ticks * TICK_S))
    }

    /// Latest (latency, standard error), s, whether or not it is confident.
    pub fn raw(&self) -> Option<(f32, f32)> {
        self.last
    }

    /// The latency, s, once the estimate is confident.
    pub fn latency_s(&self) -> Option<f32> {
        match self.last {
            Some((lat, se)) if self.fixes >= self.p.min_fixes && se <= self.p.max_se_s => Some(lat),
            _ => None,
        }
    }

    pub fn fixes(&self) -> u32 {
        self.fixes
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Manoeuvring acceleration, its exact velocity, a 10 Hz GPS that
    /// reports the velocity `lat_ticks` ticks late, with a constant accel
    /// bias and pseudo-noise on the GPS velocity.
    fn run(lat_ticks: usize, noise: f32, excite: bool) -> GpsLatencyEstimator {
        let mut e = GpsLatencyEstimator::new(LatencyParams::DEFAULT);
        let mut v = [0.0f32; 3];
        let mut hist = [[0.0f32; 3]; 64];
        let mut seed = 99u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        for k in 0..6000usize {
            let t = k as f32 * TICK_S;
            let a = if excite {
                [
                    2.0 * libm::sinf(1.3 * t) + libm::sinf(3.1 * t),
                    1.5 * libm::sinf(0.7 * t + 1.0),
                    1.2 * libm::sinf(0.9 * t) + 0.6 * libm::sinf(2.3 * t + 0.4),
                ]
            } else {
                [0.0; 3]
            };
            for i in 0..3 {
                v[i] += a[i] * TICK_S;
            }
            hist[k % 64] = v;
            e.push_accel([a[0] + 0.05, a[1] - 0.03, a[2] + 0.02]);
            if k % 10 == 0 && k > lat_ticks {
                let vm = hist[(k - lat_ticks) % 64];
                e.on_fix([vm[0] + noise * rnd(), vm[1] + noise * rnd(), vm[2] + noise * rnd()], 0.1);
            }
        }
        e
    }

    #[test]
    fn recovers_the_delay_with_manoeuvres() {
        for lat in [5usize, 12, 20, 33] {
            let e = run(lat, 0.05, true);
            let got = e.latency_s().expect("confident");
            assert!((got - lat as f32 * TICK_S).abs() < 0.006, "{lat}: {got}");
        }
    }

    #[test]
    fn stays_unconfident_without_manoeuvres() {
        let e = run(20, 0.05, false);
        assert!(e.latency_s().is_none(), "{:?}", e.raw());
    }

    #[test]
    fn a_gap_restarts_the_history() {
        let mut e = GpsLatencyEstimator::new(LatencyParams::DEFAULT);
        for _ in 0..BUF {
            e.push_accel([1.0, 0.0, 0.0]);
        }
        e.on_fix([0.0; 3], 0.1);
        e.on_fix([1.0, 0.0, 0.0], 2.0);
        assert_eq!(e.fixes(), 0);
    }
}
