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
    /// climbs and descents. Takes the receiver's vertical velocity (UBX
    /// NAV-PVT velD) or, for NMEA, the altitude through `AltitudeRate`
    /// (sim-eval: same spread, ~0.7 s later to confidence).
    pub axes: [bool; 3],
    /// With both horizontal axes selected: fit a complex gain z per lag,
    /// Δv_gps ≈ z·Δv_imu in N + iE, instead of requiring z = 1. The fit
    /// absorbs an unknown heading of the IMU frame (yaw relative to boot
    /// before the magnetometer anchors it) and a thrust scale error.
    pub fit_heading: bool,
}

impl LatencyParams {
    pub const DEFAULT: Self =
        Self { window_tau_s: 60.0, max_se_s: 0.01, min_fixes: 100, span_s: 1.0, axes: [false, false, true], fit_heading: false };

    fn fitted(&self) -> bool {
        self.fit_heading && self.axes[0] && self.axes[1]
    }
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
    /// Fitted horizontal channel (complex N + iE): Σg, Σ|g|² (lag
    /// independent); per lag Σi, Σ|i|², Σ g·conj(i).
    hg: [f32; 2],
    hgg: f32,
    hi: [[f32; 2]; N_LAGS],
    hii: [f32; N_LAGS],
    hgi: [[f32; 2]; N_LAGS],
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
            hg: [0.0; 2],
            hgg: 0.0,
            hi: [[0.0; 2]; N_LAGS],
            hii: [0.0; N_LAGS],
            hgi: [[0.0; 2]; N_LAGS],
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
        } else {
            self.epoch_s += interval_s;
        }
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
        let fitted = self.p.fitted();
        if fitted {
            self.hg = [decay * self.hg[0] + dv[0], decay * self.hg[1] + dv[1]];
            self.hgg = decay * self.hgg + dv[0] * dv[0] + dv[1] * dv[1];
        }
        for l in 0..N_LAGS {
            let iv = self.imu_dv(l, n);
            if fitted {
                let h = &mut self.hi[l];
                *h = [decay * h[0] + iv[0], decay * h[1] + iv[1]];
                self.hii[l] = decay * self.hii[l] + iv[0] * iv[0] + iv[1] * iv[1];
                let c = &mut self.hgi[l];
                *c = [
                    decay * c[0] + dv[0] * iv[0] + dv[1] * iv[1],
                    decay * c[1] + dv[1] * iv[0] - dv[0] * iv[1],
                ];
            }
            let mut r2 = 0.0;
            for i in 0..3 {
                let direct = self.p.axes[i] && !(fitted && i < 2);
                let r = if direct { dv[i] - iv[i] } else { 0.0 };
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
        let mut j = (self.s2[l] - m).max(0.0);
        if self.p.fitted() {
            // Mean-removed sums, then the residual of the best complex gain:
            // S_gg - |C|²/S_ii.
            let w = self.w;
            let (g, i) = (self.hg, self.hi[l]);
            let sgg = self.hgg - (g[0] * g[0] + g[1] * g[1]) / w;
            let sii = self.hii[l] - (i[0] * i[0] + i[1] * i[1]) / w;
            let cr = self.hgi[l][0] - (g[0] * i[0] + g[1] * i[1]) / w;
            let ci = self.hgi[l][1] - (g[1] * i[0] - g[0] * i[1]) / w;
            let fit = if sii > 1e-9 { (cr * cr + ci * ci) / sii } else { 0.0 };
            j += (sgg - fit).max(0.0);
        }
        j
    }

    /// Fitted horizontal gain at the current estimate: (magnitude, angle
    /// rad), GPS frame relative to the IMU frame. None unless fitted.
    pub fn heading_fit(&self) -> Option<(f32, f32)> {
        let (lat, _) = self.last?;
        if !self.p.fitted() || self.w <= 2.0 {
            return None;
        }
        let l = libm::roundf(lat / TICK_S).clamp(0.0, MAX_LAG_TICKS as f32) as usize;
        let w = self.w;
        let (g, i) = (self.hg, self.hi[l]);
        let sii = self.hii[l] - (i[0] * i[0] + i[1] * i[1]) / w;
        let cr = self.hgi[l][0] - (g[0] * i[0] + g[1] * i[1]) / w;
        let ci = self.hgi[l][1] - (g[1] * i[0] - g[0] * i[1]) / w;
        (sii > 1e-9).then(|| (libm::sqrtf(cr * cr + ci * ci) / sii, libm::atan2f(ci, cr)))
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

/// Vertical channel from altitude alone (NMEA GGA has no vertical
/// velocity). The GPS side is the altitude difference over a baseline T,
/// v̄(t) = -(h(t) - h(t - T))/T (down positive); the IMU side is the
/// vertical acceleration averaged over the last T. The change of v̄ over
/// a span equals the integral of the averaged acceleration over the same
/// span exactly, so the pair feeds `GpsLatencyEstimator` unchanged and
/// the lag it finds is still the latency. Differencing over T rather than
/// one fix interval divides the altitude's rounding and jitter by T.
pub const ALT_MAX_BOX_TICKS: usize = 100;
const ALT_HIST: usize = 32;

#[derive(Debug, Clone, Copy)]
pub struct AltitudeRate {
    box_ticks: usize,
    a: [f32; ALT_MAX_BOX_TICKS],
    head: usize,
    sum: f32,
    filled: usize,
    /// Previous tick's average, for the trapezoid.
    prev: Option<f32>,
    /// (altitude up m, epoch s), newest at `h_head - 1`.
    hist: [(f32, f32); ALT_HIST],
    h_head: usize,
    nh: usize,
    epoch_s: f32,
}

impl AltitudeRate {
    /// `baseline_s`: T, rounded to whole ticks, at most ALT_MAX_BOX_TICKS.
    pub fn new(baseline_s: f32) -> Self {
        let box_ticks = (libm::roundf(baseline_s / TICK_S) as usize).clamp(1, ALT_MAX_BOX_TICKS);
        Self {
            box_ticks,
            a: [0.0; ALT_MAX_BOX_TICKS],
            head: 0,
            sum: 0.0,
            filled: 0,
            prev: None,
            hist: [(0.0, 0.0); ALT_HIST],
            h_head: 0,
            nh: 0,
            epoch_s: 0.0,
        }
    }

    /// One tick's vertical kinematic acceleration (down positive), m/s²,
    /// the mean over the tick. Returns, for `push_accel`, the trapezoid of
    /// the baseline average at this tick's end and the previous one's: the
    /// estimator sums its input as a rectangle per tick, which is exact for
    /// a tick-mean acceleration but half a tick late for the baseline
    /// average, a continuous function sampled at the tick's end.
    pub fn push_accel(&mut self, a_d: f32) -> f32 {
        if self.filled == self.box_ticks {
            self.sum -= self.a[self.head];
        } else {
            self.filled += 1;
        }
        self.a[self.head] = a_d;
        self.sum += a_d;
        self.head = (self.head + 1) % self.box_ticks;
        let cur = self.sum / self.filled as f32;
        let out = 0.5 * (cur + self.prev.unwrap_or(cur));
        self.prev = Some(cur);
        out
    }

    /// A fix's altitude (up, m) and the interval since the previous fix's
    /// measurement. Returns v̄ (down positive, m/s) once a fix one
    /// baseline earlier, to within half a tick, is held; a gap restarts.
    pub fn on_fix(&mut self, alt_up_m: f32, interval_s: f32) -> Option<f32> {
        if !(interval_s > 0.0) || interval_s > self.box_ticks as f32 * TICK_S {
            self.nh = 0;
        } else {
            self.epoch_s += interval_s;
        }
        self.hist[self.h_head] = (alt_up_m, self.epoch_s);
        self.h_head = (self.h_head + 1) % ALT_HIST;
        self.nh = (self.nh + 1).min(ALT_HIST);
        let t = self.box_ticks as f32 * TICK_S;
        for k in 1..self.nh {
            let (h0, e0) = self.hist[(self.h_head + ALT_HIST - 1 - k) % ALT_HIST];
            let d = self.epoch_s - e0;
            if (d - t).abs() <= 0.5 * TICK_S {
                return (self.filled == self.box_ticks).then(|| -(alt_up_m - h0) / t);
            }
            if d > t {
                break;
            }
        }
        None
    }
}

/// Baseline of the altitude channel, s. Sim-eval: 1 s gave the lowest
/// standard error of 0.3, 0.5 and 1 s with 0.1 m altitude resolution.
pub const ALT_BASELINE_S: f32 = 1.0;
/// Arrival offsets averaged before the velocity-path latency is reported.
const OFFSET_MIN_SAMPLES: u32 = 20;
/// Fraction of a stored latency used until the estimate confirms it.
/// Over-estimating the latency costs more than under-estimating it
/// (sim-eval, ITERATIONS 27b), and a stored value may be stale.
pub const PRIOR_FRACTION: f32 = 0.5;
/// A stored latency is dropped once the running estimate lies this many
/// standard errors below it, after PRIOR_CHECK_MIN_FIXES fixes.
const PRIOR_CHECK_SIGMAS: f32 = 3.0;
const PRIOR_CHECK_MIN_FIXES: u32 = 30;

/// GPS latency for the GPS compensation, from the vertical channel alone:
/// the raw body-z specific force (no attitude estimate, so no loop through
/// the compensation this feeds) against the receiver's altitude, which
/// both NMEA (GGA) and UBX (NAV-PVT) report.
///
/// The compensation needs the latency of the horizontal-velocity path.
/// With UBX both come in one message. With NMEA, velocity (RMC) and
/// altitude (GGA) are separate sentences of the same measurement epoch
/// and arrive at different times; the mean arrival difference for equal
/// epochs is measured and added.
///
/// Until the estimate is confident, PRIOR_FRACTION of a stored value (the
/// last flight's, from flash, for the same receiver) stands in; with none,
/// the latency is taken as zero. A stored value the running estimate
/// contradicts is dropped.
#[derive(Debug, Clone, Copy)]
pub struct LatencyTracker {
    est: GpsLatencyEstimator,
    alt: AltitudeRate,
    tick: u32,
    last_alt_epoch: Option<u32>,
    /// Ticks since the last fix given to the estimator; None before one.
    since_est_fix: Option<u32>,
    /// Latest (epoch, arrival tick) of each path.
    alt_arrival: Option<(u32, u32)>,
    vel_arrival: Option<(u32, u32)>,
    /// Mean velocity-minus-altitude arrival offset, ticks, and its count.
    offset_ticks: f32,
    offset_n: u32,
    prior_s: Option<f32>,
    prior_fraction: f32,
}

impl LatencyTracker {
    pub fn new(prior_s: Option<f32>) -> Self {
        Self {
            est: GpsLatencyEstimator::new(LatencyParams::DEFAULT),
            alt: AltitudeRate::new(ALT_BASELINE_S),
            tick: 0,
            last_alt_epoch: None,
            since_est_fix: None,
            alt_arrival: None,
            vel_arrival: None,
            offset_ticks: 0.0,
            offset_n: 0,
            prior_s,
            prior_fraction: PRIOR_FRACTION,
        }
    }

    /// Set or clear the stored latency (known once the receiver has been
    /// identified, after boot).
    pub fn set_prior(&mut self, prior_s: Option<f32>) {
        self.prior_s = prior_s;
    }

    pub fn set_prior_fraction(&mut self, f: f32) {
        self.prior_fraction = f;
    }

    /// The stored latency still in use, s.
    pub fn prior_s(&self) -> Option<f32> {
        self.prior_s
    }

    /// Once per estimator tick (TICK_S), with this tick's mean body-z
    /// specific force, m/s² (FRD; -g in hover).
    pub fn tick(&mut self, sf_body_z_mps2: f32) {
        let a_down = sf_body_z_mps2 + crate::attitude_mekf::G_MPS2;
        let a = self.alt.push_accel(a_down);
        self.est.push_accel([0.0, 0.0, a]);
        self.tick = self.tick.wrapping_add(1);
        if let Some(n) = self.since_est_fix.as_mut() {
            *n = n.saturating_add(1);
        }
    }

    /// An altitude (up, m) with its measurement epoch, ms, wrapping at
    /// `wrap_ms`. Repeats of the last epoch are ignored. Feed it only while
    /// the specific force is the vertical (near level, in flight).
    pub fn on_altitude(&mut self, alt_up_m: f32, epoch_ms: u32, wrap_ms: u32) {
        if self.last_alt_epoch == Some(epoch_ms) {
            return;
        }
        // A gap or reset (no delta) restarts both histories.
        let interval = match self.last_alt_epoch {
            Some(p) => crate::drivers::nmea::epoch_delta_s(p, epoch_ms, wrap_ms).unwrap_or(f32::INFINITY),
            None => f32::INFINITY,
        };
        self.last_alt_epoch = Some(epoch_ms);
        self.note_arrival(true, epoch_ms);
        if let Some(vd) = self.alt.on_fix(alt_up_m, interval) {
            let since = match self.since_est_fix {
                Some(n) if interval.is_finite() => n as f32 * TICK_S,
                _ => f32::INFINITY,
            };
            // The estimator wants the epoch interval, not arrival ticks:
            // pass the epoch interval when it is one fix, else restart.
            let dt = if since.is_finite() && (since - interval).abs() < 0.5 * interval { interval } else { f32::INFINITY };
            self.est.on_fix([0.0, 0.0, vd], dt);
            self.since_est_fix = Some(0);
            self.check_prior();
        }
    }

    /// A horizontal velocity with its measurement epoch, ms (arrival only).
    pub fn on_velocity(&mut self, epoch_ms: u32) {
        self.note_arrival(false, epoch_ms);
    }

    fn note_arrival(&mut self, altitude: bool, epoch: u32) {
        let now = (epoch, self.tick);
        let other = if altitude {
            self.alt_arrival = Some(now);
            self.vel_arrival
        } else {
            self.vel_arrival = Some(now);
            self.alt_arrival
        };
        if let Some((e, t)) = other {
            if e == epoch {
                let d = self.tick.wrapping_sub(t) as i32 as f32;
                let off = if altitude { -d } else { d };
                self.offset_n = self.offset_n.saturating_add(1);
                let k = 1.0 / (self.offset_n.min(50) as f32);
                self.offset_ticks += (off - self.offset_ticks) * k;
            }
        }
    }

    /// Drop the stored latency if the running estimate (velocity path:
    /// plus the arrival offset where known) lies clearly below it.
    fn check_prior(&mut self) {
        let (Some(prior), Some((l, se))) = (self.prior_s, self.est.raw()) else { return };
        if self.est.fixes() < PRIOR_CHECK_MIN_FIXES || !se.is_finite() {
            return;
        }
        let off = if self.offset_n >= OFFSET_MIN_SAMPLES { self.offset_ticks * TICK_S } else { 0.0 };
        if l + off + PRIOR_CHECK_SIGMAS * se < prior {
            self.prior_s = None;
        }
    }

    /// Altitude-path latency, s, once confident.
    pub fn measured_s(&self) -> Option<f32> {
        self.est.latency_s()
    }

    /// Velocity-path latency, s, once confident and the arrival offset is
    /// known; None otherwise.
    pub fn learned_s(&self) -> Option<f32> {
        let l = self.est.latency_s()?;
        (self.offset_n >= OFFSET_MIN_SAMPLES).then(|| (l + self.offset_ticks * TICK_S).max(0.0))
    }

    /// The latency the compensation uses: learned, else the stored prior,
    /// else zero.
    pub fn latency_s(&self) -> f32 {
        self.learned_s().or(self.prior_s.map(|p| p * self.prior_fraction)).unwrap_or(0.0)
    }

    pub fn raw(&self) -> Option<(f32, f32)> {
        self.est.raw()
    }

    pub fn offset_s(&self) -> Option<f32> {
        (self.offset_n >= OFFSET_MIN_SAMPLES).then(|| self.offset_ticks * TICK_S)
    }
}

/// A learned latency that differs from the stored one by less than this
/// is not written (above the estimate's 10 ms confidence bound, so noise
/// does not rewrite flash every flight).
pub const SAVE_MIN_DIFF_MS: u16 = 15;

/// The stored latency, s, if it was learned with this receiver.
pub fn stored_latency_for(
    stored: Option<(u16, crate::persist::record::GpsSignature)>,
    now: &crate::persist::record::GpsSignature,
) -> Option<f32> {
    match stored {
        Some((ms, sig)) if now.is_known() && sig == *now => Some(ms as f32 * 1e-3),
        _ => None,
    }
}

/// Whether a learned latency should be written: the receiver is
/// identified, and nothing is stored for it or the stored value differs
/// by at least SAVE_MIN_DIFF_MS.
pub fn should_store(
    stored: Option<(u16, crate::persist::record::GpsSignature)>,
    now: &crate::persist::record::GpsSignature,
    learned_ms: u16,
) -> bool {
    if !now.is_known() {
        return false;
    }
    match stored {
        Some((ms, sig)) if sig == *now => ms.abs_diff(learned_ms) >= SAVE_MIN_DIFF_MS,
        _ => true,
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

    /// IMU frame rotated 40° from north and 10% low in scale, horizontal
    /// manoeuvres only: the fitted channel recovers the delay and the
    /// rotation.
    #[test]
    fn fitted_horizontal_channel_absorbs_an_unknown_heading() {
        let p = LatencyParams { axes: [true, true, false], fit_heading: true, ..LatencyParams::DEFAULT };
        let mut e = GpsLatencyEstimator::new(p);
        let (s, c) = libm::sincosf(40.0f32.to_radians());
        let lat = 17usize;
        let mut v = [0.0f32; 2];
        let mut hist = [[0.0f32; 2]; 64];
        for k in 0..6000usize {
            let t = k as f32 * TICK_S;
            let a = [2.0 * libm::sinf(1.3 * t) + libm::sinf(3.1 * t), 1.5 * libm::sinf(0.7 * t + 1.0)];
            v = [v[0] + a[0] * TICK_S, v[1] + a[1] * TICK_S];
            hist[k % 64] = v;
            // World = R(40°)·imu, so imu = R(-40°)·world, scaled 0.9.
            let ai = [0.9 * (c * a[0] + s * a[1]) + 0.05, 0.9 * (-s * a[0] + c * a[1])];
            e.push_accel([ai[0], ai[1], 0.0]);
            if k % 10 == 0 && k > lat {
                let vm = hist[(k - lat) % 64];
                e.on_fix([vm[0], vm[1], 0.0], 0.1);
            }
        }
        let got = e.latency_s().expect("confident");
        assert!((got - lat as f32 * TICK_S).abs() < 0.006, "{got}");
        let (mag, ang) = e.heading_fit().unwrap();
        assert!((mag - 1.0 / 0.9).abs() < 0.02, "{mag}");
        assert!((ang.to_degrees() - 40.0).abs() < 1.0, "{}", ang.to_degrees());
    }

    /// Vertical manoeuvres, altitude only, with jitter, rounded to 0.1 m
    /// and reported late: the altitude-rate pair recovers the delay.
    /// Without rounding the recovery is exact (checked: 0.2200 s).
    #[test]
    fn altitude_rate_channel_recovers_the_delay() {
        let mut e = GpsLatencyEstimator::new(LatencyParams::DEFAULT);
        let mut ar = AltitudeRate::new(1.0);
        let lat = 22usize;
        let (mut v, mut h) = (0.0f32, 50.0f32);
        let mut hist = [0.0f32; 64];
        let mut last_fix = None;
        let mut seed = 7u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        for k in 0..6000usize {
            let t = k as f32 * TICK_S;
            let a = 1.2 * libm::sinf(0.9 * t) + 0.6 * libm::sinf(2.3 * t + 0.4); // down
            v += a * TICK_S;
            h -= v * TICK_S;
            hist[k % 64] = h;
            e.push_accel([0.0, 0.0, ar.push_accel(a + 0.03)]);
            if k % 10 == 0 && k > lat {
                let hm = libm::roundf((hist[(k - lat) % 64] + 0.1 * rnd()) * 10.0) / 10.0;
                if let Some(vd) = ar.on_fix(hm, 0.1) {
                    let dt = last_fix.map_or(0.1, |k0: usize| (k - k0) as f32 * TICK_S);
                    e.on_fix([0.0, 0.0, vd], dt);
                    last_fix = Some(k);
                }
            }
        }
        let (got, se) = e.raw().unwrap();
        assert!(se < 0.02 && (got - lat as f32 * TICK_S).abs() < 0.015, "{got} {se}");
    }

    /// The tracker end to end: NMEA-style epochs, altitude arriving 30 ms
    /// before velocity for the same epoch, true altitude latency 0.15 s.
    /// Velocity-path latency = 0.15 + 0.03.
    #[test]
    fn tracker_learns_the_velocity_path_latency() {
        let mut tr = LatencyTracker::new(Some(0.1));
        assert_eq!(tr.latency_s(), 0.1 * PRIOR_FRACTION);
        let (lat, off) = (15usize, 3usize);
        let (mut v, mut h) = (0.0f32, 50.0f32);
        let mut hist = [0.0f32; 64];
        let mut seed = 3u32;
        let mut rnd = || {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
        };
        for k in 0..6000usize {
            let t = k as f32 * TICK_S;
            let a = 3.0 * libm::sinf(0.9 * t) + 1.5 * libm::sinf(2.3 * t + 0.4); // down
            v += a * TICK_S;
            h -= v * TICK_S;
            hist[k % 64] = h;
            tr.tick(a - crate::attitude_mekf::G_MPS2);
            // Measured at k - lat (a multiple of 10), epoch in ms.
            if k >= lat && (k - lat) % 10 == 0 {
                let hm = libm::roundf((hist[(k - lat) % 64] + 0.1 * rnd()) * 10.0) / 10.0;
                tr.on_altitude(hm, ((k - lat) * 10) as u32, 86_400_000);
            }
            if k >= lat + off && (k - lat - off) % 10 == 0 {
                tr.on_velocity(((k - lat - off) * 10) as u32);
            }
        }
        let got = tr.learned_s().unwrap_or_else(|| panic!("{:?} {:?}", tr.raw(), tr.offset_s()));
        assert!((tr.offset_s().unwrap() - 0.03).abs() < 1e-4, "{:?}", tr.offset_s());
        assert!((got - 0.18).abs() < 0.015, "{got} {:?}", tr.raw());
        assert_eq!(tr.latency_s(), got);
    }

    /// A stored latency far above the truth is dropped by the running
    /// estimate before it becomes confident; one near the truth is kept.
    #[test]
    fn a_contradicted_prior_is_dropped() {
        for (prior, kept) in [(0.4f32, false), (0.16, true)] {
            let mut tr = LatencyTracker::new(Some(prior));
            let lat = 15usize;
            let (mut v, mut h) = (0.0f32, 50.0f32);
            let mut hist = [0.0f32; 64];
            let mut dropped_at = None;
            for k in 0..3000usize {
                let t = k as f32 * TICK_S;
                let a = 3.0 * libm::sinf(0.9 * t) + 1.5 * libm::sinf(2.3 * t + 0.4);
                v += a * TICK_S;
                h -= v * TICK_S;
                hist[k % 64] = h;
                tr.tick(a - crate::attitude_mekf::G_MPS2);
                if k >= lat && (k - lat) % 10 == 0 {
                    let hm = libm::roundf(hist[(k - lat) % 64] * 10.0) / 10.0;
                    tr.on_altitude(hm, ((k - lat) * 10) as u32, 86_400_000);
                    tr.on_velocity(((k - lat) * 10) as u32);
                    if dropped_at.is_none() && tr.prior_s().is_none() {
                        dropped_at = Some(t);
                    }
                }
            }
            assert_eq!(tr.prior_s().is_some(), kept, "prior {prior}: dropped at {dropped_at:?}");
        }
    }

    #[test]
    fn stored_latency_applies_only_to_the_same_receiver() {
        use crate::persist::record::{GpsSignature, GPS_PROTOCOL_NMEA, GPS_PROTOCOL_UBX};
        let a = GpsSignature { protocol: GPS_PROTOCOL_UBX, baud: 115_200, interval_ms: 100, id: [1, 2, 3, 4, 5, 0], id_len: 5 };
        let other_chip = GpsSignature { id: [1, 2, 3, 4, 6, 0], ..a };
        let other_baud = GpsSignature { baud: 38_400, ..a };
        let nmea = GpsSignature { protocol: GPS_PROTOCOL_NMEA, id_len: 0, id: [0; 6], ..a };
        assert_eq!(stored_latency_for(Some((180, a)), &a), Some(0.18));
        for s in [other_chip, other_baud, nmea, GpsSignature::default()] {
            assert_eq!(stored_latency_for(Some((180, a)), &s), None);
        }
        assert!(!should_store(None, &GpsSignature::default(), 180));
        assert!(should_store(None, &a, 180));
        assert!(!should_store(Some((180, a)), &a, 190));
        assert!(should_store(Some((180, a)), &a, 195));
        assert!(should_store(Some((180, a)), &other_chip, 181));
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
