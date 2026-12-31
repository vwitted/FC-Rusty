// sensors.rs — Noisy sensor simulators for GPS and barometer
//
// These wrap ground-truth state from `QuadSim` with realistic noise
// characteristics so the state estimator can be tested in sim without
// hardware in the loop. Kept no_std-friendly (uses libm, no std::rand).
//
// Noise model:
//   GPS:  low-rate (≈10 Hz), large Gaussian noise, horizontal σ ≈ 2 m,
//         vertical σ ≈ 5 m (consumer modules are much worse on altitude).
//   Baro: higher-rate (≈50 Hz), smaller white noise (≈0.3 m) plus a
//         slow Ornstein–Uhlenbeck drift (τ ≈ 60 s, σ ≈ 0.5 m) that
//         models pressure/temperature wander.

use core::f32::consts::PI;

// ---- PRNG ---------------------------------------------------------------

/// Deterministic xorshift64 PRNG + Box–Muller Gaussian sampler.
///
/// Seedable so tests/examples are repeatable.
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 { 0xDEAD_BEEF_CAFE_BABE } else { seed },
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    /// Uniform f32 in [0, 1).
    pub fn uniform(&mut self) -> f32 {
        // Top 24 bits → [0, 1)
        (self.next_u64() >> 40) as f32 / ((1u64 << 24) as f32)
    }

    /// Standard-normal f32 via Box–Muller.
    pub fn normal(&mut self) -> f32 {
        // Guard against log(0).
        let mut u1 = self.uniform();
        if u1 < 1.0e-7 {
            u1 = 1.0e-7;
        }
        let u2 = self.uniform();
        libm::sqrtf(-2.0 * libm::logf(u1)) * libm::cosf(2.0 * PI * u2)
    }
}

// ---- GPS simulator ------------------------------------------------------

/// Simulated GPS — outputs noisy position at a fixed rate.
///
/// Position is in metres in the **world NED frame** (same convention as
/// `QuadSim::state.x/y/z`) so it slots straight into a linear KF that
/// tracks NED position. A real receiver returns lat/lon/alt; for this
/// sim-only path we skip the projection and feed the KF NED directly.
/// One GPS fix: position and, separately measured, velocity.
///
/// Velocity is NOT differentiated position. Receivers derive it from
/// carrier Doppler, which is an independent observable and roughly thirty
/// times better in relative terms -- ~0.05 m/s against ~2 m of position
/// error. That gap is the whole reason it is worth fusing on its own
/// rather than letting a filter infer velocity from the position sequence.
#[derive(Debug, Clone, Copy)]
pub struct GpsFix {
    /// Noisy world-NED position, metres.
    pub position_ned: [f32; 3],
    /// Noisy world-NED velocity, m/s. Error is independent of the position
    /// error, because the underlying observables are.
    pub velocity_ned: [f32; 3],
    /// Altitude up, m, as an NMEA GGA field: truth plus a slowly varying
    /// error and fix-to-fix jitter, rounded to the reported resolution.
    /// Drawn from its own generator, so adding it changed no other stream.
    pub altitude_nmea_m: f32,
    /// Measurement epoch, ms since the first fix (the receiver's time of
    /// fix; delivery is later by the latency).
    pub epoch_ms: u32,
}

/// Model of the GGA altitude. The slow error is white noise through two
/// first-order lags (smooth, as a receiver's position error is over
/// seconds), scaled to `slow_sigma_m`; `jitter_m` is white per fix.
/// Values are assumptions, not measured on the SE100.
#[derive(Debug, Clone, Copy)]
pub struct NmeaAltitudeParams {
    pub slow_sigma_m: f32,
    pub slow_tau_s: f32,
    pub jitter_m: f32,
    pub resolution_m: f32,
}

impl NmeaAltitudeParams {
    pub const DEFAULT: Self = Self { slow_sigma_m: 2.0, slow_tau_s: 20.0, jitter_m: 0.05, resolution_m: 0.1 };
}

pub struct GpsSim {
    period: f32,
    sigma_h: f32,
    sigma_v: f32,
    sigma_vel_h: f32,
    sigma_vel_v: f32,
    time_accum: f32,
    rng: Rng,
    /// Measurement-to-delivery delay, s. 0 delivers on the tick it is
    /// measured, as before latency existed.
    latency_s: f32,
    now: f32,
    /// Fixes measured but not yet delivered, oldest first: (due, fix).
    queue: [(f32, GpsFix); GPS_QUEUE],
    queued: usize,
    alt: NmeaAltitudeParams,
    alt_rng: Rng,
    /// Two-stage lag states of the slow altitude error.
    alt_s: [f32; 2],
    n_meas: u32,
}

/// Pending fixes held for latency: 16 covers 1.6 s at 10 Hz.
const GPS_QUEUE: usize = 16;

impl GpsSim {
    /// # Arguments
    /// * `rate_hz`  — fix rate (e.g. 10.0)
    /// * `sigma_h`  — 1σ horizontal noise (m)
    /// * `sigma_v`  — 1σ vertical noise (m)
    /// * `seed`     — PRNG seed for reproducibility
    pub fn new(rate_hz: f32, sigma_h: f32, sigma_v: f32, seed: u64) -> Self {
        // Doppler velocity noise typical of a consumer receiver with a good
        // fix. Deliberately NOT scaled from the position sigmas: they come
        // from different observables and do not track each other.
        Self::with_velocity_noise(rate_hz, sigma_h, sigma_v, 0.05, 0.15, seed)
    }

    /// As `new`, with explicit velocity noise.
    pub fn with_velocity_noise(
        rate_hz: f32,
        sigma_h: f32,
        sigma_v: f32,
        sigma_vel_h: f32,
        sigma_vel_v: f32,
        seed: u64,
    ) -> Self {
        Self {
            period: 1.0 / rate_hz,
            sigma_h,
            sigma_v,
            sigma_vel_h,
            sigma_vel_v,
            time_accum: 0.0,
            rng: Rng::new(seed),
            latency_s: 0.0,
            now: 0.0,
            queue: [(0.0, GpsFix { position_ned: [0.0; 3], velocity_ned: [0.0; 3], altitude_nmea_m: 0.0, epoch_ms: 0 }); GPS_QUEUE],
            n_meas: 0,
            queued: 0,
            alt: NmeaAltitudeParams::DEFAULT,
            alt_rng: Rng::new(seed ^ 0xA171_7DE0),
            alt_s: [0.0; 2],
        }
    }

    /// Deliver each fix `latency_s` after it is measured (receiver
    /// solution time plus transport). The fix carries the truth of its
    /// measurement time.
    pub fn set_latency(&mut self, latency_s: f32) {
        self.latency_s = latency_s.max(0.0);
    }

    pub fn set_nmea_altitude(&mut self, p: NmeaAltitudeParams) {
        self.alt = p;
    }

    /// Advance `dt` seconds. If a new fix is due, return `Some([x, y, z])`
    /// (noisy world-NED position in metres); otherwise `None`.
    pub fn tick(&mut self, dt: f32, truth_ned: [f32; 3]) -> Option<[f32; 3]> {
        self.tick_full(dt, truth_ned, [0.0; 3]).map(|f| f.position_ned)
    }

    /// Advance `dt` seconds; if a fix is due, return position AND velocity.
    ///
    /// The two error draws are independent, matching the receiver: position
    /// comes from pseudorange, velocity from carrier Doppler. Deriving one
    /// noise from the other would model a receiver that does not exist.
    pub fn tick_full(
        &mut self,
        dt: f32,
        truth_ned: [f32; 3],
        truth_vel_ned: [f32; 3],
    ) -> Option<GpsFix> {
        self.now += dt;
        if let Some(fix) = self.measure(dt, truth_ned, truth_vel_ned) {
            if self.latency_s <= 0.0 {
                return Some(fix);
            }
            if self.queued < GPS_QUEUE {
                self.queue[self.queued] = (self.now + self.latency_s, fix);
                self.queued += 1;
            }
        }
        if self.queued > 0 && self.now >= self.queue[0].0 {
            let fix = self.queue[0].1;
            self.queue.copy_within(1..self.queued, 0);
            self.queued -= 1;
            return Some(fix);
        }
        None
    }

    fn measure(&mut self, dt: f32, truth_ned: [f32; 3], truth_vel_ned: [f32; 3]) -> Option<GpsFix> {
        self.time_accum += dt;
        if self.time_accum < self.period {
            return None;
        }
        self.time_accum -= self.period;

        // Slow altitude error: each lag a = exp(-period/tau); the second
        // stage's stationary variance is (1+a²)/(1-a²)³·(1-a)⁴ σ_w² for
        // input σ_w through two identical gains (1-a); scale σ_w to the
        // requested σ.
        let a = libm::expf(-self.period / self.alt.slow_tau_s.max(1e-3));
        let k = (1.0 - a) * (1.0 - a);
        let var2 = (1.0 + a * a) / ((1.0 - a * a) * (1.0 - a * a) * (1.0 - a * a)) * k * k;
        let sw = self.alt.slow_sigma_m / libm::sqrtf(var2.max(1e-30));
        self.alt_s[0] = a * self.alt_s[0] + (1.0 - a) * sw * self.alt_rng.normal();
        self.alt_s[1] = a * self.alt_s[1] + (1.0 - a) * self.alt_s[0];
        let alt = -truth_ned[2] + self.alt_s[1] + self.alt.jitter_m * self.alt_rng.normal();
        let altitude_nmea_m =
            if self.alt.resolution_m > 0.0 { libm::roundf(alt / self.alt.resolution_m) * self.alt.resolution_m } else { alt };

        let epoch_ms = self.n_meas * libm::roundf(self.period * 1000.0) as u32;
        self.n_meas += 1;
        Some(GpsFix {
            altitude_nmea_m,
            epoch_ms,
            position_ned: [
                truth_ned[0] + self.sigma_h * self.rng.normal(),
                truth_ned[1] + self.sigma_h * self.rng.normal(),
                truth_ned[2] + self.sigma_v * self.rng.normal(),
            ],
            velocity_ned: [
                truth_vel_ned[0] + self.sigma_vel_h * self.rng.normal(),
                truth_vel_ned[1] + self.sigma_vel_h * self.rng.normal(),
                truth_vel_ned[2] + self.sigma_vel_v * self.rng.normal(),
            ],
        })
    }

    pub fn sigma_vel_h(&self) -> f32 {
        self.sigma_vel_h
    }

    pub fn sigma_vel_v(&self) -> f32 {
        self.sigma_vel_v
    }

    pub fn sigma_h(&self) -> f32 {
        self.sigma_h
    }
    pub fn sigma_v(&self) -> f32 {
        self.sigma_v
    }
}

// ---- Barometer simulator ------------------------------------------------

/// Simulated barometric altimeter.
///
/// Output is altitude **positive up** (metres above the take-off point),
/// matching how real altimeters are usually consumed by the flight
/// controller. Noise model:
///   reading = truth_alt_up + drift + N(0, σ_white²)
/// where `drift` is a first-order Ornstein–Uhlenbeck process with
/// steady-state std `σ_drift` and correlation time `τ_drift` — a decent
/// match for real MEMS baro temperature/pressure wander on time scales
/// of a minute or so.
pub struct BaroSim {
    period: f32,
    sigma_white: f32,
    drift: f32,
    drift_sigma: f32,
    drift_tau: f32,
    time_accum: f32,
    rng: Rng,
}

impl BaroSim {
    pub fn new(
        rate_hz: f32,
        sigma_white: f32,
        drift_sigma: f32,
        drift_tau_s: f32,
        seed: u64,
    ) -> Self {
        Self {
            period: 1.0 / rate_hz,
            sigma_white,
            drift: 0.0,
            drift_sigma,
            drift_tau: drift_tau_s,
            time_accum: 0.0,
            rng: Rng::new(seed),
        }
    }

    /// Advance `dt` seconds. Drift integrates every call; a reading is
    /// only emitted when `period` has elapsed.
    ///
    /// `truth_alt_up` is metres above ground, positive up.
    pub fn tick(&mut self, dt: f32, truth_alt_up: f32) -> Option<f32> {
        // OU step: drift ← drift·(1 − dt/τ) + √(2·dt/τ)·σ·Z
        // Valid whenever dt ≪ τ; we clamp the shrink factor for safety.
        let shrink = (dt / self.drift_tau).min(1.0);
        let kick = libm::sqrtf(2.0 * shrink) * self.drift_sigma * self.rng.normal();
        self.drift = self.drift * (1.0 - shrink) + kick;

        self.time_accum += dt;
        if self.time_accum < self.period {
            return None;
        }
        self.time_accum -= self.period;

        Some(truth_alt_up + self.drift + self.sigma_white * self.rng.normal())
    }

    pub fn sigma(&self) -> f32 {
        self.sigma_white
    }
    pub fn drift(&self) -> f32 {
        self.drift
    }
}

// ---- Terrain ----

/// Ground height, metres UP, as a function of NED horizontal position.
/// Zero at the origin (the vehicle arms on the ground there), a planar
/// slope, plus an optional step that applies north of `step_n_m`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Terrain {
    /// Rise per metre north and per metre east, m/m.
    pub slope_ne: [f32; 2],
    /// North position of the step, m. Must be > 0 so the origin stays at 0.
    pub step_n_m: f32,
    /// Height of the step, m (positive: ground rises).
    pub step_height_m: f32,
}

impl Terrain {
    pub const FLAT: Terrain = Terrain { slope_ne: [0.0; 2], step_n_m: f32::INFINITY, step_height_m: 0.0 };

    pub fn is_flat(&self) -> bool {
        *self == Self::FLAT
    }

    /// Ground height up at (north, east), m.
    pub fn height_up(&self, n: f32, e: f32) -> f32 {
        let step = if n >= self.step_n_m { self.step_height_m } else { 0.0 };
        self.slope_ne[0] * n + self.slope_ne[1] * e + step
    }
}

// ---- Rangefinder ----

/// Downward rangefinder model. Off unless `rate_hz > 0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeSimParams {
    pub rate_hz: f32,
    /// 1σ noise: sigma_abs + sigma_prop * range, m.
    pub sigma_abs: f32,
    pub sigma_prop: f32,
    /// Returns outside [min_m, max_m] are reported as no-return.
    pub min_m: f32,
    pub max_m: f32,
    /// Probability per sample of a false return: a valid-looking range
    /// drawn uniformly from [min_m, true range].
    pub false_rate: f32,
    /// Probability per sample of no return despite a target in range.
    pub dropout: f32,
    /// Delay from measurement to delivery, s.
    pub latency_s: f32,
    /// Boresight angle from vertical beyond which there is no usable
    /// return, deg.
    pub max_tilt_deg: f32,
    /// The sender reports each sample's age (the range module does; a
    /// directly wired PTGC-12X does not). The estimator then inflates R
    /// with the true `latency_s` instead of its fixed assumption.
    pub reports_age: bool,
}

impl RangeSimParams {
    pub const OFF: RangeSimParams = RangeSimParams {
        rate_hz: 0.0,
        sigma_abs: 0.0,
        sigma_prop: 0.0,
        min_m: 0.0,
        max_m: 0.0,
        false_rate: 0.0,
        dropout: 0.0,
        latency_s: 0.0,
        max_tilt_deg: 60.0,
        reports_age: false,
    };

    pub fn enabled(&self) -> bool {
        self.rate_hz > 0.0
    }
}

/// One delivered rangefinder sample: Some(slant range m) or None for
/// no return.
pub type RangeOut = Option<f32>;

const RANGE_QUEUE: usize = 8;

pub struct RangeSim {
    p: RangeSimParams,
    period: f32,
    time_accum: f32,
    now: f32,
    /// (delivery time, sample), oldest first.
    queue: [(f32, RangeOut); RANGE_QUEUE],
    queued: usize,
    rng: Rng,
}

impl RangeSim {
    pub fn new(p: RangeSimParams, seed: u64) -> Self {
        let period = if p.enabled() { 1.0 / p.rate_hz } else { f32::INFINITY };
        Self { p, period, time_accum: 0.0, now: 0.0, queue: [(0.0, None); RANGE_QUEUE], queued: 0, rng: Rng::new(seed) }
    }

    /// Advance `dt` s. `alt_up` is the true altitude above the origin,
    /// `ground_up` the true ground height below the vehicle, and
    /// `boresight_down` the NED down-component of the true boresight
    /// direction (cos of its angle from vertical). The slant range is
    /// computed against locally flat ground. Returns a sample when one is
    /// due for delivery.
    pub fn tick(&mut self, dt: f32, alt_up: f32, ground_up: f32, boresight_down: f32) -> Option<RangeOut> {
        if !self.p.enabled() {
            return None;
        }
        self.now += dt;
        self.time_accum += dt;
        // At most one sample is generated and one delivered per call: dt
        // must be shorter than the sample period (at the 8 kHz sim step a
        // 100 Hz sensor is far inside that).
        if self.time_accum >= self.period {
            self.time_accum -= self.period;
            let s = self.measure(alt_up - ground_up, boresight_down);
            if self.queued < RANGE_QUEUE {
                self.queue[self.queued] = (self.now + self.p.latency_s, s);
                self.queued += 1;
            }
        }
        if self.queued > 0 && self.now >= self.queue[0].0 {
            let out = self.queue[0].1;
            self.queue.copy_within(1..self.queued, 0);
            self.queued -= 1;
            return Some(out);
        }
        None
    }

    fn measure(&mut self, hagl: f32, boresight_down: f32) -> RangeOut {
        let min_cos = libm::cosf(self.p.max_tilt_deg.to_radians());
        // Draw every random number every time so the stream does not
        // depend on which branch is taken.
        let (u_drop, u_false, u_pick, n) =
            (self.rng.uniform(), self.rng.uniform(), self.rng.uniform(), self.rng.normal());
        if boresight_down < min_cos || hagl <= 0.0 {
            return None;
        }
        let truth = hagl / boresight_down;
        if truth < self.p.min_m || truth > self.p.max_m || u_drop < self.p.dropout {
            return None;
        }
        if u_false < self.p.false_rate {
            return Some(self.p.min_m + u_pick * (truth - self.p.min_m));
        }
        Some(truth + (self.p.sigma_abs + self.p.sigma_prop * truth) * n)
    }
}

/// Time-varying wind added to the plant's steady wind: first-order
/// Gauss-Markov turbulence per axis (a Dryden-like spectrum with a single
/// time constant) plus discrete 1-cosine gusts. It reaches the aircraft
/// only through drag, as the steady wind does, so the accelerometer sees
/// it -- unlike harness.rs disturbances, which add momentum directly.
#[derive(Debug, Clone, Copy)]
pub struct WindParams {
    /// Turbulence 1σ per NED axis, m/s.
    pub turb_sigma: [f32; 3],
    /// Turbulence correlation time, s.
    pub turb_tau_s: f32,
    /// Discrete gusts: (start s, duration s, peak NED m/s).
    pub gusts: [(f32, f32, [f32; 3]); MAX_GUSTS],
    pub n_gusts: usize,
}

pub const MAX_GUSTS: usize = 4;

impl WindParams {
    pub const OFF: Self = Self {
        turb_sigma: [0.0; 3],
        turb_tau_s: 2.0,
        gusts: [(0.0, 0.0, [0.0; 3]); MAX_GUSTS],
        n_gusts: 0,
    };

    pub fn enabled(&self) -> bool {
        self.n_gusts > 0 || self.turb_sigma.iter().any(|&s| s > 0.0)
    }
}

pub struct WindSim {
    p: WindParams,
    turb: [f32; 3],
    rng: Rng,
}

impl WindSim {
    /// Turbulence starts from its stationary distribution.
    pub fn new(p: WindParams, seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let mut turb = [0.0; 3];
        for i in 0..3 {
            if p.turb_sigma[i] > 0.0 {
                turb[i] = p.turb_sigma[i] * rng.normal();
            }
        }
        Self { p, turb, rng }
    }

    /// Advance by `dt` to time `t` (s); the wind to add, NED m/s.
    pub fn tick(&mut self, dt: f32, t: f32) -> [f32; 3] {
        let tau = self.p.turb_tau_s.max(1e-3);
        let k = libm::sqrtf(2.0 * dt / tau);
        let mut w = [0.0f32; 3];
        for i in 0..3 {
            if self.p.turb_sigma[i] > 0.0 {
                self.turb[i] += -self.turb[i] * dt / tau + self.p.turb_sigma[i] * k * self.rng.normal();
            }
            w[i] = self.turb[i];
        }
        for &(t0, dur, amp) in &self.p.gusts[..self.p.n_gusts] {
            if dur > 0.0 && t >= t0 && t < t0 + dur {
                let s = 0.5 * (1.0 - libm::cosf(2.0 * core::f32::consts::PI * (t - t0) / dur));
                for i in 0..3 {
                    w[i] += amp[i] * s;
                }
            }
        }
        w
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_normal_has_sane_statistics() {
        let mut rng = Rng::new(42);
        let n = 20_000;
        let mut mean = 0.0f32;
        let mut m2 = 0.0f32;
        for _ in 0..n {
            let z = rng.normal();
            mean += z;
            m2 += z * z;
        }
        mean /= n as f32;
        let var = m2 / n as f32 - mean * mean;
        // Very loose bounds; just catch egregious bugs.
        assert!(mean.abs() < 0.05, "mean {}", mean);
        assert!((var - 1.0).abs() < 0.1, "var {}", var);
    }

    #[test]
    fn gps_fires_at_rate() {
        let mut gps = GpsSim::new(10.0, 0.0, 0.0, 1); // no noise
        let mut fixes = 0;
        for _ in 0..1000 {
            if gps.tick(0.005, [1.0, 2.0, -5.0]).is_some() {
                fixes += 1;
            }
        }
        // 1000 steps * 0.005s = 5s @ 10 Hz ≈ 50 fixes
        assert!((45..=55).contains(&fixes), "got {} fixes", fixes);
    }

    #[test]
    fn gps_no_noise_returns_truth() {
        let mut gps = GpsSim::new(10.0, 0.0, 0.0, 7);
        // Tick until a fix arrives.
        for _ in 0..200 {
            if let Some(fix) = gps.tick(0.005, [3.0, -4.0, -5.5]) {
                assert!((fix[0] - 3.0).abs() < 1e-6);
                assert!((fix[1] - -4.0).abs() < 1e-6);
                assert!((fix[2] - -5.5).abs() < 1e-6);
                return;
            }
        }
        panic!("never got a fix");
    }

    #[test]
    fn baro_drift_is_bounded_in_steady_state() {
        // Run the OU process for several τ and check it doesn't
        // blow up. (Not a formal test of stationary std, just a sanity.)
        let mut baro = BaroSim::new(50.0, 0.0, 0.5, 60.0, 13);
        let mut max_drift = 0.0f32;
        for _ in 0..40_000 {
            let _ = baro.tick(0.005, 5.0);
            if baro.drift().abs() > max_drift {
                max_drift = baro.drift().abs();
            }
        }
        // σ=0.5 → expect |drift| well under ±5 (10σ).
        assert!(max_drift < 5.0, "drift ran away: {}", max_drift);
    }

    // ---- GPS velocity ----

    /// Velocity error must be INDEPENDENT of position error. They come from
    /// different observables (pseudorange vs carrier Doppler), so a sim
    /// that derived one from the other would model a receiver that does not
    /// exist -- and would make a filter fusing both look falsely confident.
    #[test]
    fn gps_position_and_velocity_errors_are_independent() {
        let mut g = GpsSim::new(10.0, 2.0, 5.0, 42);
        let (mut sum_pp, mut sum_vv, mut sum_pv, mut n) = (0.0f64, 0.0f64, 0.0f64, 0usize);
        for _ in 0..200_000 {
            if let Some(f) = g.tick_full(0.1, [0.0; 3], [0.0; 3]) {
                let (pe, ve) = (f.position_ned[0] as f64, f.velocity_ned[0] as f64);
                sum_pp += pe * pe;
                sum_vv += ve * ve;
                sum_pv += pe * ve;
                n += 1;
            }
        }
        let corr = (sum_pv / n as f64)
            / ((sum_pp / n as f64).sqrt() * (sum_vv / n as f64).sqrt());
        assert!(corr.abs() < 0.02, "correlation {corr} should be ~0");
    }

    /// And velocity must be far better than position, relatively. This is
    /// the property that makes fusing it worthwhile at all.
    #[test]
    fn gps_velocity_is_much_more_precise_than_position() {
        let g = GpsSim::new(10.0, 2.0, 5.0, 1);
        assert!(g.sigma_vel_h() < 0.1, "horizontal velocity sigma");
        assert!(g.sigma_vel_v() < 0.3, "vertical velocity sigma");
    }

    #[test]
    fn gps_velocity_tracks_truth_and_fires_at_the_fix_rate() {
        let mut g = GpsSim::new(10.0, 2.0, 5.0, 7);
        let truth_v = [12.0f32, -3.0, 0.5];
        let (mut fixes, mut sum) = (0usize, [0.0f64; 3]);
        for _ in 0..1000 {
            if let Some(f) = g.tick_full(0.01, [0.0; 3], truth_v) {
                fixes += 1;
                for k in 0..3 {
                    sum[k] += f.velocity_ned[k] as f64;
                }
            }
        }
        // 99 or 100: time_accum is a float sum, so the last boundary can
        // land either side. Pre-existing accumulator behaviour, not the
        // thing under test.
        assert!((99..=100).contains(&fixes), "10 Hz over 10 s, got {fixes}");
        for k in 0..3 {
            let mean = (sum[k] / fixes as f64) as f32;
            assert!((mean - truth_v[k]).abs() < 0.05, "axis {k} mean {mean}");
        }
    }

    /// The old position-only API keeps working, so existing examples and
    /// results are undisturbed.
    #[test]
    fn position_only_tick_still_behaves() {
        let mut g = GpsSim::new(10.0, 2.0, 5.0, 3);
        let mut fixes = 0;
        for _ in 0..1000 {
            if g.tick(0.01, [1.0, 2.0, 3.0]).is_some() {
                fixes += 1;
            }
        }
        assert!((99..=100).contains(&fixes), "got {fixes}");
    }

    // ---- Terrain and rangefinder ----

    #[test]
    fn terrain_is_zero_at_origin_and_steps_north() {
        let t = Terrain { slope_ne: [0.05, 0.0], step_n_m: 60.0, step_height_m: 6.0 };
        assert_eq!(t.height_up(0.0, 0.0), 0.0);
        assert!((t.height_up(40.0, 10.0) - 2.0).abs() < 1e-6);
        assert!((t.height_up(60.0, 0.0) - 9.0).abs() < 1e-6);
        assert!(Terrain::FLAT.is_flat());
    }

    #[test]
    fn gps_latency_delivers_the_earlier_truth_later() {
        let mut g = GpsSim::with_velocity_noise(10.0, 0.0, 0.0, 0.0, 0.0, 1);
        g.set_latency(0.25);
        let dt = 0.01;
        let mut got = None;
        for k in 1..=40 {
            let t = k as f32 * dt;
            if let Some(f) = g.tick_full(dt, [t, 0.0, 0.0], [0.0; 3]) {
                got = Some((t, f.position_ned[0]));
                break;
            }
        }
        let (t_rx, measured_at) = got.expect("a fix within 0.4 s");
        assert!((t_rx - measured_at - 0.25).abs() < 0.015, "{t_rx} {measured_at}");
    }

    #[test]
    fn zero_latency_is_unchanged() {
        let mut a = GpsSim::new(10.0, 1.0, 1.0, 7);
        let mut b = GpsSim::new(10.0, 1.0, 1.0, 7);
        b.set_latency(0.0);
        for _ in 0..1000 {
            let (x, y) = (a.tick(0.001, [1.0, 2.0, 3.0]), b.tick(0.001, [1.0, 2.0, 3.0]));
            assert_eq!(x.map(|v| v[0].to_bits()), y.map(|v| v[0].to_bits()));
        }
    }

    #[test]
    fn turbulence_has_the_requested_spread_and_gusts_peak_mid_way() {
        let mut p = WindParams::OFF;
        p.turb_sigma = [1.5, 0.0, 0.0];
        p.turb_tau_s = 1.0;
        let mut w = WindSim::new(p, 3);
        let (mut s2, n) = (0.0f64, 200_000);
        for k in 0..n {
            let v = w.tick(0.01, k as f32 * 0.01);
            s2 += (v[0] as f64) * (v[0] as f64);
            assert_eq!(v[1], 0.0);
        }
        let sd = (s2 / n as f64).sqrt();
        assert!((sd - 1.5).abs() < 0.15, "{sd}");

        let mut g = WindParams::OFF;
        g.gusts[0] = (2.0, 1.0, [0.0, 4.0, 0.0]);
        g.n_gusts = 1;
        let mut w = WindSim::new(g, 3);
        assert_eq!(w.tick(0.01, 1.9), [0.0; 3]);
        assert!((w.tick(0.01, 2.5)[1] - 4.0).abs() < 1e-4);
        assert_eq!(w.tick(0.01, 3.1), [0.0; 3]);
    }

    fn clean() -> RangeSimParams {
        RangeSimParams { rate_hz: 10.0, min_m: 5.0, max_m: 1200.0, ..RangeSimParams::OFF }
    }

    #[test]
    fn range_is_slant_range_over_local_ground() {
        let mut r = RangeSim::new(clean(), 1);
        // 20 m up over ground 2 m up, boresight 60 deg from vertical:
        // 18 m vertical, 36 m slant.
        let mut got = None;
        for _ in 0..1000 {
            if let Some(s) = r.tick(0.001, 20.0, 2.0, 0.5) {
                got = Some(s);
                break;
            }
        }
        assert!((got.unwrap().unwrap() - 36.0).abs() < 1e-3);
    }

    #[test]
    fn range_below_minimum_is_no_return() {
        let mut r = RangeSim::new(clean(), 1);
        let mut got = None;
        for _ in 0..1000 {
            if let Some(s) = r.tick(0.001, 3.0, 0.0, 1.0) {
                got = Some(s);
                break;
            }
        }
        assert_eq!(got, Some(None));
    }

    #[test]
    fn range_is_delivered_after_latency() {
        let mut r = RangeSim::new(RangeSimParams { latency_s: 0.3, ..clean() }, 1);
        let mut first_t = None;
        for k in 1..=2000 {
            if r.tick(0.001, 20.0, 0.0, 1.0).is_some() {
                first_t = Some(k as f32 * 0.001);
                break;
            }
        }
        // First measurement at 0.1 s, delivered at 0.4 s.
        assert!((first_t.unwrap() - 0.4).abs() < 0.0015, "{:?}", first_t);
    }

    #[test]
    fn range_off_produces_nothing() {
        let mut r = RangeSim::new(RangeSimParams::OFF, 1);
        for _ in 0..10_000 {
            assert!(r.tick(0.001, 20.0, 0.0, 1.0).is_none());
        }
    }
}
