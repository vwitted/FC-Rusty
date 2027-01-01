//! Identical filtering for body rate and rotor thrust.
//!
//! INDI subtracts the angular acceleration it measures from the torque the
//! rotors are known to be making. Both must refer to the same instant, or
//! the difference contains the controller's own past action. So every
//! filter the gyro passes through, rotor speed squared passes through too:
//! the front-end low-pass, the rotor notches and the final low-pass.

#![allow(dead_code)]

use crate::airframe::Airframe;
use crate::imu_filter::Biquad;

const HARMONICS: usize = 2;
/// Notches stop following the rotors below this, where they would cost the
/// rate loop phase. Hz.
const NOTCH_MIN_HZ: f32 = 60.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SyncConfig {
    /// Sample rate, Hz.
    pub fs_hz: f32,
    /// Low-pass the gyro has already been through, Hz. 0 is none.
    pub gyro_fc_hz: f32,
    /// Final low-pass, Hz.
    pub sync_fc_hz: f32,
    /// Notches per rotor, 0 to 2.
    pub harmonics: usize,
    pub notch_q: f32,
}

/// One signal's path. Every channel has the same coefficients.
#[derive(Clone, Copy)]
struct Channel {
    front: Biquad,
    notch: [[Biquad; HARMONICS]; 4],
    sync: Biquad,
}

impl Channel {
    /// Returns (after the notches, after the final low-pass).
    fn apply(&mut self, x: f32, harmonics: usize) -> (f32, f32) {
        let mut y = self.front.apply(x);
        for rotor in self.notch.iter_mut() {
            for n in rotor.iter_mut().take(harmonics) {
                y = n.apply(y);
            }
        }
        (y, self.sync.apply(y))
    }

    fn prime(&mut self, x: f32) {
        self.front.prime(x);
        self.sync.prime(x);
        for n in self.notch.iter_mut().flatten() {
            n.prime(x);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Synced {
    /// Body rate after the notches, for feedback. Units of the input.
    pub rate: [f32; 3],
    /// Body rate after the whole chain, for differentiation.
    pub rate_sync: [f32; 3],
    /// Rotor speed squared after the whole chain.
    pub thrust_sync: [f32; 4],
}

pub struct SyncFilter {
    cfg: SyncConfig,
    rate: [Channel; 3],
    thrust: [Channel; 4],
    primed: bool,
}

impl SyncFilter {
    pub fn new(cfg: SyncConfig) -> Self {
        let lp = |fc: f32| Biquad::new_lowpass_butterworth(fc, cfg.fs_hz);
        let c = Channel {
            front: lp(cfg.gyro_fc_hz),
            notch: [[Biquad::identity(); HARMONICS]; 4],
            sync: lp(cfg.sync_fc_hz),
        };
        // The gyro has been through the front-end filter already.
        let r = Channel { front: Biquad::identity(), ..c };
        Self { cfg, rate: [r; 3], thrust: [c; 4], primed: false }
    }

    /// Point the notches at the rotors. Cheap enough per controller step,
    /// not per sample.
    pub fn track(&mut self, model: &Airframe, speed: &[f32; 4]) {
        for m in 0..4 {
            let hz = speed[m] * model.max_speed / (2.0 * core::f32::consts::PI);
            for h in 0..self.cfg.harmonics.min(HARMONICS) {
                let f = (hz * (h + 1) as f32).max(NOTCH_MIN_HZ);
                // One set of trigonometry for all seven channels.
                let tuned = Biquad::new_notch(f, self.cfg.notch_q, self.cfg.fs_hz);
                for c in self.rate.iter_mut().chain(self.thrust.iter_mut()) {
                    c.notch[m][h].retune_like(&tuned);
                }
            }
        }
    }

    /// One sample. `rate` is the front-end-filtered gyro.
    pub fn push(&mut self, rate: [f32; 3], speed: &[f32; 4]) -> Synced {
        let thrust = speed.map(|s| s * s);
        if !self.primed {
            self.primed = true;
            for i in 0..3 {
                self.rate[i].prime(rate[i]);
            }
            for i in 0..4 {
                self.thrust[i].prime(thrust[i]);
            }
        }
        let n = self.cfg.harmonics.min(HARMONICS);
        let mut out = Synced::default();
        for i in 0..3 {
            (out.rate[i], out.rate_sync[i]) = self.rate[i].apply(rate[i], n);
        }
        for i in 0..4 {
            out.thrust_sync[i] = self.thrust[i].apply(thrust[i], n).1;
        }
        out
    }

    pub fn reset(&mut self) {
        self.primed = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::DEADCAT_7IN;

    const FS: f32 = 8000.0;
    const CFG: SyncConfig =
        SyncConfig { fs_hz: FS, gyro_fc_hz: 150.0, sync_fc_hz: 20.0, harmonics: 2, notch_q: 5.0 };

    /// Feed the same tone to the gyro, through its real front end, and to
    /// rotor thrust. The outputs must coincide.
    #[test]
    fn gyro_and_rotor_paths_match_at_every_frequency() {
        for hz in [1.0f32, 5.0, 15.0, 40.0] {
            let mut front = Biquad::new_lowpass_butterworth(CFG.gyro_fc_hz, FS);
            let mut f = SyncFilter::new(CFG);
            f.track(&DEADCAT_7IN, &[0.3; 4]);
            front.prime(0.09);
            let (mut err, mut peak) = (0.0f32, 0.0f32);
            for k in 0..16_000 {
                let x = 0.09 + 0.02 * libm::sinf(2.0 * core::f32::consts::PI * hz * k as f32 / FS);
                let s = f.push([front.apply(x); 3], &[x.sqrt(); 4]);
                if k > 8000 {
                    err = err.max((s.rate_sync[0] - s.thrust_sync[0]).abs());
                    peak = peak.max((s.thrust_sync[0] - 0.09).abs());
                }
            }
            // 1 degree of phase is 1.7 % of the amplitude.
            assert!(err < 0.01 * peak + 1e-5, "{hz} Hz: {err} of {peak}");
        }
    }

    #[test]
    fn notches_follow_the_rotors() {
        let rms = |tone_speed: f32, tracked: f32| {
            let hz = tone_speed * DEADCAT_7IN.max_speed / (2.0 * core::f32::consts::PI);
            let mut f = SyncFilter::new(SyncConfig { gyro_fc_hz: 0.0, ..CFG });
            f.track(&DEADCAT_7IN, &[tracked; 4]);
            let mut sum = 0.0;
            for k in 0..16_000 {
                let x = libm::sinf(2.0 * core::f32::consts::PI * hz * k as f32 / FS);
                let y = f.push([x; 3], &[tracked; 4]).rate[0];
                if k >= 8000 {
                    sum += y * y;
                }
            }
            libm::sqrtf(sum / 8000.0)
        };
        assert!(rms(0.3, 0.3) < 0.02, "on the rotor: {}", rms(0.3, 0.3));
        assert!(rms(0.5, 0.5) < 0.02, "after it speeds up: {}", rms(0.5, 0.5));
        assert!(rms(0.3, 0.9) > 0.5, "elsewhere: {}", rms(0.3, 0.9));
    }
}
