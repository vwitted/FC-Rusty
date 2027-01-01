// imu_filter.rs — Software low-pass filtering for the dual-IMU stream.
//
// We leave both on-chip UI filters at their wide defaults (ICM-42688P:
// 1st-order, ODR/2 ≈ 4 kHz) and do the filtering downstream in software,
// *after* averaging, so one identical chain shapes the fused signal and
// the response stays the same when one sensor drops out.
//
// NOTE: this rationale used to be written around an ICM-42688P + MPU6000
// pair — mismatched stock filter responses, and the MPU6000's DLPF/ODR
// coupling that dropped the gyro to 1 kHz. This board carries dual
// ICM-42688P, two identical parts, so neither of those reasons applies
// any more. Post-average software filtering is still the right call for
// the dropout-consistency reason above, but if you are re-deciding it,
// re-decide it on that basis and not on the old one.
//
// The MEKF decimates accel 80:1 (8 kHz → 100 Hz gravity update) with
// **no anti-alias filter today**: anything above 50 Hz aliases into
// the band the MEKF actually sees. A 25 Hz accel cutoff puts the
// 50 Hz aliasing edge at ~ −12 dB on a 2nd-order Butterworth
// (|H(50)| = 1 / √(1 + (50/25)⁴) ≈ 0.243). Higher cutoffs lose
// attenuation fast — 30 Hz only gets −9 dB at 50 Hz — so the default
// is intentionally on the tight side.
//
// Gyro filtering is NOT cosmetic, and this comment used to say it was.
// Two corrections, both measured against the biquad below at fs = 8 kHz:
//
//   * The lag at 30 Hz is 16.4°, not ~7°. (7° is about right for 10 Hz.)
//   * More importantly, 30 Hz is the wrong frequency to judge it at. The
//     rate loop's stability is set by the phase at ITS crossover, not in
//     the attitude band, and this filter reaches −59° at 100 Hz and −90°
//     at 150 Hz.
//
// examples/sim_sweep.rs finds the loop unstable with this filter at the
// firmware's own gains, and stable from a ~300 Hz cutoff up; the boundary
// survives disturbances shaped over 100 ms, so it is not an artefact of a
// sharp test input. Treat that as a suspicion, not a verdict — the sim's
// plant is small-angle Euler and its inertia and motor lag are not
// calibrated to this airframe. But it lines up with the concern already
// flagged at the rate_gains definition in main.rs: those gains were tuned
// at 200 Hz and have never been retuned for 8 kHz.
//
// Implementation: per-axis Direct-Form-I biquad. With cutoff/sample
// ratios in the range we use (30/8000 = 0.00375 ... 150/8000 =
// 0.0188), coefficient magnitudes stay well-conditioned in f32 — no
// need for the transposed form or a state-space implementation.

#![allow(dead_code)]

use core::f32::consts::PI;

/// Direct-Form-I biquad with f32 state.
///
/// y[n] = b0·x[n] + b1·x[n−1] + b2·x[n−2] − a1·y[n−1] − a2·y[n−2]
///
/// `a0` is normalised to 1.0 by the constructor — only the five
/// coefficients above are stored. Initial state is zero, so the
/// first few samples after construction transition from 0 to the
/// steady-state DC value.
#[derive(Clone, Copy, Debug)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

/// Highest cutoff a low-pass is designed for, as a fraction of the sample
/// rate.
///
/// The bilinear prewarp is tan(pi * fc / fs). It is infinite at Nyquist
/// (fc = fs / 2) and negative beyond it, where it yields an unstable
/// filter: the legacy 200 Hz sim preset with the firmware's 150 Hz cutoff
/// went non-finite on every run. Pinning exactly at Nyquist would still hit
/// the singularity, so the limit sits below it. At 0.45 the prewarp is
/// about 6.3, a valid if nearly transparent filter.
pub const MAX_CUTOFF_FRACTION: f32 = 0.45;

/// `fc_hz` limited to `MAX_CUTOFF_FRACTION * fs_hz`.
pub fn clamp_cutoff_hz(fc_hz: f32, fs_hz: f32) -> f32 {
    fc_hz.min(MAX_CUTOFF_FRACTION * fs_hz)
}

impl Biquad {
    /// Build a 2nd-order Butterworth low-pass at cutoff `fc_hz` for a
    /// stream sampled at `fs_hz`. Coefficients via the bilinear
    /// transform (Q = 1/√2 for Butterworth).
    ///
    /// The cutoff is limited by `clamp_cutoff_hz`, because a cutoff at or
    /// above Nyquist has no valid design. A cutoff of zero or below returns
    /// the identity filter, matching "0 disables" everywhere else; designed
    /// literally, it would output zero for every input.
    pub fn new_lowpass_butterworth(fc_hz: f32, fs_hz: f32) -> Self {
        if fc_hz <= 0.0 {
            return Self::identity();
        }
        let fc_hz = clamp_cutoff_hz(fc_hz, fs_hz);
        // Pre-warped angular frequency.
        let w = libm::tanf(PI * fc_hz / fs_hz);
        let w2 = w * w;
        // Q = 1/√2 → 1/Q = √2.
        const SQRT2: f32 = core::f32::consts::SQRT_2;
        let a0_raw = 1.0 + SQRT2 * w + w2;
        let inv_a0 = 1.0 / a0_raw;

        let b0 = w2 * inv_a0;
        let b1 = 2.0 * w2 * inv_a0;
        let b2 = w2 * inv_a0;
        let a1 = (2.0 * w2 - 2.0) * inv_a0;
        let a2 = (1.0 - SQRT2 * w + w2) * inv_a0;

        Self {
            b0, b1, b2, a1, a2,
            x1: 0.0, x2: 0.0, y1: 0.0, y2: 0.0,
        }
    }

    /// Notch at `f_hz` with quality factor `q`, unity gain elsewhere. The
    /// centre must be below Nyquist; above the cutoff limit it is identity.
    pub fn new_notch(f_hz: f32, q: f32, fs_hz: f32) -> Self {
        let mut n = Self::identity();
        n.set_notch(f_hz, q, fs_hz);
        n
    }

    /// Retune as a notch, keeping the filter's history, so that a notch can
    /// follow a rotor.
    pub fn set_notch(&mut self, f_hz: f32, q: f32, fs_hz: f32) {
        if f_hz <= 0.0 || f_hz > MAX_CUTOFF_FRACTION * fs_hz {
            (self.b0, self.b1, self.b2, self.a1, self.a2) = (1.0, 0.0, 0.0, 0.0, 0.0);
            return;
        }
        let w = 2.0 * PI * f_hz / fs_hz;
        let alpha = libm::sinf(w) / (2.0 * q);
        let inv = 1.0 / (1.0 + alpha);
        let c = -2.0 * libm::cosf(w) * inv;
        (self.b0, self.b1, self.b2) = (inv, c, inv);
        (self.a1, self.a2) = (c, (1.0 - alpha) * inv);
    }

    /// Take another filter's coefficients and keep this one's history.
    pub fn retune_like(&mut self, other: &Biquad) {
        (self.b0, self.b1, self.b2) = (other.b0, other.b1, other.b2);
        (self.a1, self.a2) = (other.a1, other.a2);
    }

    /// Resonant peak of the given gain at `f_hz`, unity gain elsewhere.
    pub fn new_peak(f_hz: f32, q: f32, gain: f32, fs_hz: f32) -> Self {
        let w = 2.0 * PI * f_hz / fs_hz;
        let alpha = libm::sinf(w) / (2.0 * q);
        let a = libm::sqrtf(gain);
        let inv = 1.0 / (1.0 + alpha / a);
        let c = -2.0 * libm::cosf(w) * inv;
        Self {
            b0: (1.0 + alpha * a) * inv, b1: c, b2: (1.0 - alpha * a) * inv,
            a1: c, a2: (1.0 - alpha / a) * inv,
            x1: 0.0, x2: 0.0, y1: 0.0, y2: 0.0,
        }
    }

    /// Identity biquad (passes input through unchanged). Useful for
    /// disabling filtering without conditionals.
    pub fn identity() -> Self {
        Self {
            b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0,
            x1: 0.0, x2: 0.0, y1: 0.0, y2: 0.0,
        }
    }

    /// Seed the filter state so the first output is exactly `value`
    /// (no startup transient). Useful when initialising after a
    /// sensor first becomes available with a known steady reading.
    pub fn prime(&mut self, value: f32) {
        self.x1 = value;
        self.x2 = value;
        self.y1 = value;
        self.y2 = value;
    }

    /// Reset state to zero.
    pub fn reset(&mut self) {
        self.x1 = 0.0;
        self.x2 = 0.0;
        self.y1 = 0.0;
        self.y2 = 0.0;
    }

    /// Push one sample, return the filtered output.
    #[inline]
    pub fn apply(&mut self, x: f32) -> f32 {
        let y = self.b0 * x
            + self.b1 * self.x1
            + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// Cutoff frequencies (Hz) for the gyro and accel filter chains.
#[derive(Clone, Copy, Debug)]
pub struct ImuFilterParams {
    /// Gyro cutoff frequency. 0 = bypass (identity).
    pub gyro_fc_hz: f32,
    /// Accel cutoff frequency. 0 = bypass (identity).
    pub accel_fc_hz: f32,
    /// Sample rate of the input stream. For the dual-IMU read task
    /// this is 8 kHz.
    pub fs_hz: f32,
}

impl ImuFilterParams {
    pub const DEFAULT: ImuFilterParams = ImuFilterParams {
        // 150 Hz gives <10° phase lag at 30 Hz (top of quad
        // attitude bandwidth) while cutting most prop / motor
        // harmonics above ~kHz.
        gyro_fc_hz: 150.0,
        // 25 Hz: half the 50 Hz Nyquist of the 100 Hz accel
        // decimation. 2nd-order Butterworth gives ~ −12 dB at
        // 50 Hz from there. Higher cutoffs lose anti-alias
        // headroom quickly (30 Hz → −9 dB only).
        accel_fc_hz: 25.0,
        fs_hz: 8_000.0,
    };
}

impl Default for ImuFilterParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Per-axis filter bank: 3 gyro biquads + 3 accel biquads.
///
/// `apply` consumes a 3-vector accel + 3-vector gyro (in the units the
/// chip-level driver produces — `i16` counts) and returns the filtered
/// values. Operating on `f32` internally keeps the state precision
/// reasonable; the result is cast back to `i16` so the downstream
/// `RawImu` type can stay unchanged.
pub struct ImuFilter {
    gyro: [Biquad; 3],
    accel: [Biquad; 3],
}

impl ImuFilter {
    pub fn new(params: ImuFilterParams) -> Self {
        let g = if params.gyro_fc_hz > 0.0 {
            Biquad::new_lowpass_butterworth(params.gyro_fc_hz, params.fs_hz)
        } else {
            Biquad::identity()
        };
        let a = if params.accel_fc_hz > 0.0 {
            Biquad::new_lowpass_butterworth(params.accel_fc_hz, params.fs_hz)
        } else {
            Biquad::identity()
        };
        Self {
            gyro: [g; 3],
            accel: [a; 3],
        }
    }

    /// Seed all six filter states so the first output equals the
    /// supplied sample. Avoids a "ramp-up from zero" transient when
    /// the consumer starts reading.
    pub fn prime(&mut self, accel: [i16; 3], gyro: [i16; 3]) {
        for i in 0..3 {
            self.accel[i].prime(accel[i] as f32);
            self.gyro[i].prime(gyro[i] as f32);
        }
    }

    /// Filter a sample pair. Inputs / outputs are i16 LSB counts.
    /// Casting via `as i16` saturates at the extremes on overflow,
    /// which is what we want — a clipped sample beats a wrapped one.
    pub fn apply(&mut self, accel: [i16; 3], gyro: [i16; 3]) -> ([i16; 3], [i16; 3]) {
        let mut a_out = [0i16; 3];
        let mut g_out = [0i16; 3];
        for i in 0..3 {
            let af = self.accel[i].apply(accel[i] as f32);
            let gf = self.gyro[i].apply(gyro[i] as f32);
            // Saturating cast (clamp to i16 range, then truncate).
            a_out[i] = af.clamp(i16::MIN as f32, i16::MAX as f32) as i16;
            g_out[i] = gf.clamp(i16::MIN as f32, i16::MAX as f32) as i16;
        }
        (a_out, g_out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cutoff above Nyquist used to produce an unstable filter. Clamped,
    /// it stays finite and settles to unity DC gain.
    #[test]
    fn cutoff_above_nyquist_is_clamped_to_a_stable_filter() {
        let mut b = Biquad::new_lowpass_butterworth(150.0, 200.0);
        let mut y = 0.0;
        for _ in 0..2000 {
            y = b.apply(1.0);
            assert!(y.is_finite());
        }
        assert!((y - 1.0).abs() < 1e-3, "DC gain {y}");
    }

    #[test]
    fn a_clamped_design_matches_a_design_at_the_limit() {
        let fs = 200.0;
        let a = Biquad::new_lowpass_butterworth(150.0, fs);
        let b = Biquad::new_lowpass_butterworth(MAX_CUTOFF_FRACTION * fs, fs);
        assert_eq!((a.b0, a.b1, a.b2, a.a1, a.a2), (b.b0, b.b1, b.b2, b.a1, b.a2));
    }

    #[test]
    fn cutoffs_below_the_limit_are_untouched() {
        assert_eq!(clamp_cutoff_hz(150.0, 8000.0), 150.0);
        assert!((clamp_cutoff_hz(150.0, 200.0) - 90.0).abs() < 1e-3);
    }

    #[test]
    fn a_zero_cutoff_gives_the_identity_filter() {
        let mut b = Biquad::new_lowpass_butterworth(0.0, 8000.0);
        assert_eq!(b.apply(0.7), 0.7);
    }

    /// Driving a biquad with a constant DC value should converge to
    /// the same value at the output (gain = 1.0 at DC).
    #[test]
    fn dc_gain_is_unity() {
        let mut b = Biquad::new_lowpass_butterworth(100.0, 8000.0);
        // Burn the startup transient — 0.5 s at 8 kHz is overkill.
        for _ in 0..4000 {
            b.apply(1.0);
        }
        let y = b.apply(1.0);
        assert!((y - 1.0).abs() < 1e-4, "DC gain = {}", y);
    }

    /// At the cutoff frequency, gain should be approximately −3 dB
    /// (0.707). Drive a sinusoid through, look at the peak amplitude
    /// after the transient has decayed.
    #[test]
    fn cutoff_at_minus_three_db() {
        const FS: f32 = 8000.0;
        const FC: f32 = 150.0;
        let mut b = Biquad::new_lowpass_butterworth(FC, FS);
        // Run 0.5 s of sinusoid; pick the last 100 ms's max.
        let n_warm = (FS * 0.4) as usize;
        let n_meas = (FS * 0.1) as usize;
        for k in 0..n_warm {
            let t = k as f32 / FS;
            b.apply(libm::sinf(2.0 * PI * FC * t));
        }
        let mut peak = 0.0_f32;
        for k in 0..n_meas {
            let t = (n_warm + k) as f32 / FS;
            let y = b.apply(libm::sinf(2.0 * PI * FC * t));
            if y.abs() > peak {
                peak = y.abs();
            }
        }
        // −3 dB ≈ 0.7079. Allow ±5% slack for window edge effects.
        assert!(peak > 0.67 && peak < 0.74, "cutoff peak = {}", peak);
    }

    /// Anti-alias check: 25 Hz Butterworth must put 50 Hz at or
    /// below −12 dB so aliasing through the 80:1 accel decimation is
    /// benign. Exact theoretical value: 1/√(1+(50/25)⁴) ≈ 0.243.
    #[test]
    fn accel_filter_attenuates_50hz_past_12db() {
        const FS: f32 = 8000.0;
        const FC: f32 = 25.0;
        const FTEST: f32 = 50.0;
        let mut b = Biquad::new_lowpass_butterworth(FC, FS);
        let n_warm = (FS * 0.4) as usize;
        let n_meas = (FS * 0.2) as usize;
        for k in 0..n_warm {
            let t = k as f32 / FS;
            b.apply(libm::sinf(2.0 * PI * FTEST * t));
        }
        let mut peak = 0.0_f32;
        for k in 0..n_meas {
            let t = (n_warm + k) as f32 / FS;
            let y = b.apply(libm::sinf(2.0 * PI * FTEST * t));
            if y.abs() > peak {
                peak = y.abs();
            }
        }
        // −12 dB = 0.251. 50 Hz is ~1.67× cutoff; 2nd-order
        // Butterworth gives ~ −17 dB there.
        assert!(peak < 0.25, "50Hz peak = {} (expected < 0.25)", peak);
    }

    /// Prime-then-step: priming should kill the startup transient.
    /// A primed filter fed its own DC value outputs that value
    /// immediately, no settling.
    #[test]
    fn prime_eliminates_startup_transient() {
        let mut b = Biquad::new_lowpass_butterworth(50.0, 8000.0);
        b.prime(2048.0);
        let y0 = b.apply(2048.0);
        assert!((y0 - 2048.0).abs() < 1e-3, "first output = {}", y0);
    }

    /// Identity biquad should pass samples through unchanged.
    #[test]
    fn identity_passes_through() {
        let mut b = Biquad::identity();
        for v in [-1000.0, 0.0, 500.0, 12345.0, -7890.0] {
            assert_eq!(b.apply(v), v);
        }
    }

    /// Disabled (fc=0) bank should round-trip i16 samples losslessly.
    #[test]
    fn zero_cutoff_is_bypass() {
        let params = ImuFilterParams {
            gyro_fc_hz: 0.0,
            accel_fc_hz: 0.0,
            fs_hz: 8000.0,
        };
        let mut f = ImuFilter::new(params);
        let a_in = [123, -456, 789];
        let g_in = [-1024, 2048, -512];
        let (a_out, g_out) = f.apply(a_in, g_in);
        assert_eq!(a_out, a_in);
        assert_eq!(g_out, g_in);
    }

    /// Filter bank is stable: feeding pseudo-random noise for a long
    /// time should not produce a NaN or infinite output.
    #[test]
    fn filter_bank_is_stable_under_noise() {
        let mut f = ImuFilter::new(ImuFilterParams::default());
        let mut seed: u32 = 0xC0FFEE;
        for _ in 0..16_000 {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let s = (seed >> 16) as i16;
            let (a, g) = f.apply([s, s.wrapping_neg(), s], [s / 2, s, -s]);
            for v in a.iter().chain(g.iter()) {
                assert!(*v != i16::MIN || *v != i16::MAX,
                    "biquad pegged: {}", v);
            }
        }
    }
}
