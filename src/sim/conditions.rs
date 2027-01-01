// conditions.rs — flight conditions and aids that act through the rotors:
// battery sag, prop wash, rotor-borne vibration and ESC telemetry.
//
// Airframe facts belong in `airframes/`; these are the circumstances of one
// flight. Everything is off by default, and off is exact: a run without
// them is bit-identical to one from before they existed.

use super::sensors::Rng;
use crate::airframe::Airframe;
use crate::imu_filter::Biquad;

const PI: f32 = core::f32::consts::PI;

// ---- Battery ----

/// Supply voltage, as a fraction of a full pack at rest. Rotor speed at a
/// given throttle scales with it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Battery {
    /// Open-circuit voltage at this state of charge. A LiPo is about 0.88
    /// of full at 20 %.
    pub open_circuit: f32,
    /// Further drop with all four motors at full speed, from internal
    /// resistance. Current is taken as the cube of speed.
    pub sag_at_full: f32,
}

impl Battery {
    /// Full and stiff: the datasheet's bench supply.
    pub const FULL: Battery = Battery { open_circuit: 1.0, sag_at_full: 0.0 };

    pub fn voltage_frac(&self, rotor_speed: &[f32; 4]) -> f32 {
        if *self == Self::FULL {
            return 1.0;
        }
        let load = rotor_speed.iter().map(|s| s * s * s).sum::<f32>() / 4.0;
        (self.open_circuit - self.sag_at_full * load).max(0.0)
    }
}

// ---- Prop wash ----

/// Random torque while descending into the rotors' own wake.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropWash {
    /// Roll and pitch torque, 1-sigma N·m, when descending fast enough.
    pub sigma_nm: f32,
}

impl PropWash {
    pub const OFF: PropWash = PropWash { sigma_nm: 0.0 };
    /// Descent rate at which it is fully developed, m/s. None below 1 m/s.
    const FULL_SINK: f32 = 4.0;
    /// Forward speed that carries the aircraft clear of the wake, m/s.
    const CLEAR_SPEED: f32 = 4.0;
    /// Correlation time: buffeting is mostly under 10 Hz.
    const TAU_S: f32 = 0.03;
}

pub struct PropWashState {
    cfg: PropWash,
    rng: Rng,
    torque: [f32; 2],
}

impl PropWashState {
    pub fn new(cfg: PropWash, seed: u64) -> Self {
        Self { cfg, rng: Rng::new(seed), torque: [0.0; 2] }
    }

    /// Torque [roll, pitch, yaw], N·m. Draws nothing when off.
    pub fn tick(&mut self, sink: f32, ground_speed: f32, dt: f32) -> [f32; 3] {
        if self.cfg == PropWash::OFF {
            return [0.0; 3];
        }
        let sinking = ((sink - 1.0) / (PropWash::FULL_SINK - 1.0)).clamp(0.0, 1.0);
        let in_wake = (1.0 - ground_speed / PropWash::CLEAR_SPEED).clamp(0.0, 1.0);
        let a = (dt / PropWash::TAU_S).min(1.0);
        let kick = libm::sqrtf(a * (2.0 - a));
        for t in self.torque.iter_mut() {
            *t += -a * *t + kick * self.rng.normal();
        }
        let scale = self.cfg.sigma_nm * sinking * in_wake;
        [self.torque[0] * scale, self.torque[1] * scale, 0.0]
    }
}

// ---- Vibration ----

/// Gyro vibration from rotor imbalance, at each rotor's own speed, so it
/// moves with throttle. `ChannelFault::vib_hz` is a fixed tone.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RotorVibration {
    /// Amplitude per rotor at hover speed, deg/s. Grows as speed squared.
    pub amp_dps: f32,
    /// Second harmonic, relative to the first.
    pub second: f32,
    /// A frame mode it passes through: (Hz, peak gain). Gain 1 is none.
    pub mode: (f32, f32),
}

impl RotorVibration {
    pub const OFF: RotorVibration = RotorVibration { amp_dps: 0.0, second: 0.0, mode: (0.0, 1.0) };
}

pub struct RotorVibrationState {
    cfg: RotorVibration,
    phase: [f32; 4],
    mode: [Biquad; 3],
}

impl RotorVibrationState {
    pub fn new(cfg: RotorVibration, fs_hz: f32) -> Self {
        let mode = if cfg.mode.1 > 1.0 && cfg.mode.0 > 0.0 {
            Biquad::new_peak(cfg.mode.0, 5.0, cfg.mode.1, fs_hz)
        } else {
            Biquad::identity()
        };
        // Arbitrary fixed starting phases: four rotors are never aligned.
        Self { cfg, phase: [0.0, 1.9, 3.7, 5.1], mode: [mode; 3] }
    }

    /// Gyro error [x, y, z], deg/s.
    pub fn tick(&mut self, plant: &Airframe, rotor_speed: &[f32; 4], dt: f32) -> [f32; 3] {
        if self.cfg == RotorVibration::OFF {
            return [0.0; 3];
        }
        let hover = plant.hover_speed().max(1e-3);
        let mut sum = [0.0f32; 3];
        for i in 0..4 {
            let rel = rotor_speed[i] / hover;
            let amp = self.cfg.amp_dps * rel * rel;
            self.phase[i] =
                libm::fmodf(self.phase[i] + rotor_speed[i] * plant.max_speed * dt, 2.0 * PI);
            let ph = self.phase[i];
            // An unbalanced rotor shakes x and y a quarter turn apart.
            sum[0] += amp * (libm::sinf(ph) + self.cfg.second * libm::sinf(2.0 * ph));
            sum[1] += amp * (libm::cosf(ph) + self.cfg.second * libm::cosf(2.0 * ph));
            sum[2] += 0.5 * amp * libm::sinf(ph + 1.0);
        }
        core::array::from_fn(|a| self.mode[a].apply(sum[a]))
    }
}

// ---- ESC telemetry ----

/// Bidirectional DShot, as the decoder delivers it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TelemetryFault {
    /// Probability that a frame is lost, per motor.
    pub loss: f32,
    /// A motor whose telemetry never arrives.
    pub dead: Option<usize>,
}

impl TelemetryFault {
    pub const NONE: TelemetryFault = TelemetryFault { loss: 0.0, dead: None };
}

pub struct EscTelemetry {
    fault: TelemetryFault,
    rng: Rng,
    /// The reply to the previous frame: one frame of delay.
    pending: [Option<f32>; 4],
}

impl EscTelemetry {
    pub fn new(fault: TelemetryFault, seed: u64) -> Self {
        Self { fault, rng: Rng::new(seed), pending: [None; 4] }
    }

    /// Exchange one frame per motor. Returns eRPM periods in microseconds.
    pub fn exchange(&mut self, plant: &Airframe, rotor_speed: &[f32; 4]) -> [Option<f32>; 4] {
        let out = self.pending;
        for i in 0..4 {
            let lost = self.fault.dead == Some(i)
                || (self.fault.loss > 0.0 && self.rng.uniform() < self.fault.loss);
            self.pending[i] =
                if lost { None } else { quantised_period_us(plant, rotor_speed[i]) };
        }
        out
    }
}

/// The period as DShot carries it: nine bits of mantissa, three of
/// exponent, whole microseconds. `None` when it does not fit (stopped).
pub fn quantised_period_us(plant: &Airframe, speed: f32) -> Option<f32> {
    let electrical_hz = speed * plant.max_speed * plant.pole_pairs as f32 / (2.0 * PI);
    if electrical_hz <= 0.0 {
        return None;
    }
    let period = (1.0e6 / electrical_hz) as u32;
    (0..8).find(|e| period >> e < 512).filter(|_| period > 0).map(|e| ((period >> e) << e) as f32)
}

// ---- Command delay ----

pub const MAX_DELAY: usize = 8;

/// Holds motor commands back by a fixed number of samples.
pub struct CommandDelay {
    line: [[f32; 4]; MAX_DELAY],
    n: usize,
    at: usize,
}

impl CommandDelay {
    pub fn new(n: usize, initial: [f32; 4]) -> Self {
        Self { line: [initial; MAX_DELAY], n: n.min(MAX_DELAY), at: 0 }
    }

    pub fn push(&mut self, cmd: [f32; 4]) -> [f32; 4] {
        if self.n == 0 {
            return cmd;
        }
        let out = core::mem::replace(&mut self.line[self.at], cmd);
        self.at = (self.at + 1) % self.n;
        out
    }
}

// ---- All of them ----

/// The conditions of one flight.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Conditions {
    pub battery: Battery,
    pub prop_scale: [f32; 4],
    pub prop_wash: PropWash,
    pub vibration: RotorVibration,
    pub telemetry: TelemetryFault,
    /// Samples between computing a motor command and the ESC acting on it:
    /// the DShot frame plus the ESC's own update. At most `MAX_DELAY`.
    pub command_delay: usize,
    /// Step torque on the airframe: (start s, [roll, pitch, yaw] N·m).
    pub torque_step: (f32, [f32; 3]),
}

impl Conditions {
    pub const CALM: Conditions = Conditions {
        battery: Battery::FULL,
        prop_scale: [1.0; 4],
        prop_wash: PropWash::OFF,
        vibration: RotorVibration::OFF,
        telemetry: TelemetryFault::NONE,
        command_delay: 0,
        torque_step: (f32::INFINITY, [0.0; 3]),
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::{DEADCAT_7IN, RACER_5IN};
    use crate::sim::{MotorForces, QuadSim};

    const FS: f32 = 8000.0;

    /// Time for a rotor to cover 63 % of a step, s.
    fn rise(plant: Airframe, motor: usize, from: f32, to: f32) -> f32 {
        let mut sim = QuadSim::new_hovering(plant, 1000.0);
        sim.rotor_speed = [plant.speed_curve.speed(from); 4];
        let (a, b) = (plant.speed_curve.speed(from), plant.speed_curve.speed(to));
        for k in 1..8000 {
            sim.step(&MotorForces { motors: [to; 4] }, 1.0 / FS);
            if (sim.rotor_speed[motor] - a) / (b - a) >= 0.632 {
                return k as f32 / FS;
            }
        }
        f32::NAN
    }

    #[test]
    fn motors_match_the_bench_lag_per_motor_and_direction() {
        let p = DEADCAT_7IN;
        for m in 0..4 {
            let (up, down) = (rise(p, m, 0.1, 0.25), rise(p, m, 0.25, 0.1));
            assert!((0.5 * (up + down) - p.motor_tau[m]).abs() < 5e-4, "M{}: {up} {down}", m + 1);
            assert!((up / down - p.motor_tau_up_down).abs() < 0.03, "M{}: {}", m + 1, up / down);
        }
    }

    #[test]
    fn speed_curve_matches_the_bench_capture() {
        // Mean settled rpm of the four motors, 2026-09-14 capture.
        for (throttle, rpm) in [(0.08, 2686.0), (0.15, 4428.5), (0.25, 6724.0)] {
            let got = DEADCAT_7IN.speed_curve.speed(throttle) * DEADCAT_7IN.max_speed * 60.0
                / (2.0 * PI);
            assert!((got - rpm).abs() < 30.0, "{throttle}: {got} vs {rpm}");
        }
    }

    /// Speeding up the CCW rotors must yaw the nose right, by far more at
    /// first than their drag alone.
    #[test]
    fn rotor_acceleration_yaws_the_frame() {
        let yaw_after = |inertia: f32| {
            let p = Airframe { rotor_inertia: inertia, ..DEADCAT_7IN };
            let h = p.hover_throttle();
            let mut sim = QuadSim::new_hovering(p, 50.0);
            for _ in 0..40 {
                sim.step(&MotorForces { motors: [h, h + 0.05, h + 0.05, h] }, 1.0 / FS);
            }
            sim.state.yaw_rate
        };
        let (without, with) = (yaw_after(0.0), yaw_after(DEADCAT_7IN.rotor_inertia));
        assert!(without > 0.0 && with > 5.0 * without, "without {without}, with {with}");
    }

    #[test]
    fn linear_drag_opposes_motion() {
        let p = Airframe { drag_lin: [0.3, 0.3, 0.0], drag_k: 0.0, ..RACER_5IN };
        let mut sim = QuadSim::new_hovering(p, 50.0);
        sim.state.vx = 5.0;
        sim.step(&MotorForces { motors: [p.hover_throttle(); 4] }, 1.0 / FS);
        assert!((sim.last_accel_world[0] + 1.5).abs() < 1e-3, "{:?}", sim.last_accel_world);
    }

    #[test]
    fn a_low_battery_slows_the_rotors() {
        let low = Battery { open_circuit: 0.88, sag_at_full: 0.15 };
        assert_eq!(Battery::FULL.voltage_frac(&[1.0; 4]), 1.0);
        assert!((low.voltage_frac(&[0.0; 4]) - 0.88).abs() < 1e-6);
        assert!((low.voltage_frac(&[1.0; 4]) - 0.73).abs() < 1e-6);
    }

    #[test]
    fn telemetry_is_one_frame_late_quantised_and_droppable() {
        let p = DEADCAT_7IN;
        let mut t = EscTelemetry::new(TelemetryFault { loss: 0.0, dead: Some(2) }, 1);
        assert_eq!(t.exchange(&p, &[0.3; 4]), [None; 4]);
        let r = t.exchange(&p, &[0.6; 4]);
        let s = p.speed_from_erpm_period_us(r[0].unwrap());
        assert!((s / 0.3 - 1.0).abs() < 0.005, "should report the earlier speed: {s}");
        assert_eq!(r[2], None);
        // Slow enough to need the exponent: the error is still under 1 %.
        let slow = p.speed_from_erpm_period_us(quantised_period_us(&p, 0.1).unwrap());
        assert!((slow / 0.1 - 1.0).abs() < 0.01, "{slow}");
        assert_eq!(quantised_period_us(&p, 0.0), None);
    }

    #[test]
    fn commands_arrive_late_by_the_set_number_of_samples() {
        let mut d = CommandDelay::new(3, [0.0; 4]);
        let seen: Vec<f32> = (1..=6).map(|k| d.push([k as f32; 4])[0]).collect();
        assert_eq!(seen, [0.0, 0.0, 0.0, 1.0, 2.0, 3.0]);
        assert_eq!(CommandDelay::new(0, [0.0; 4]).push([5.0; 4]), [5.0; 4]);
    }

    #[test]
    fn vibration_follows_rotor_speed() {
        // Count zero crossings of x with one rotor turning.
        let p = DEADCAT_7IN;
        let freq = |speed: f32| {
            let cfg = RotorVibration { amp_dps: 1.0, ..RotorVibration::OFF };
            let mut v = RotorVibrationState::new(cfg, FS);
            let (mut last, mut n) = (0.0f32, 0);
            for _ in 0..8000 {
                let x = v.tick(&p, &[speed, 0.0, 0.0, 0.0], 1.0 / FS)[0];
                if x * last < 0.0 {
                    n += 1;
                }
                last = x;
            }
            n as f32 / 2.0
        };
        for speed in [0.25, 0.5] {
            let want = speed * p.max_speed / (2.0 * PI);
            assert!((freq(speed) - want).abs() < 2.0, "{} vs {want}", freq(speed));
        }
    }

    #[test]
    fn prop_wash_needs_a_steep_descent() {
        let rms = |sink: f32, ground: f32| {
            let mut w = PropWashState::new(PropWash { sigma_nm: 0.05 }, 3);
            let n = 40_000;
            let s: f32 = (0..n).map(|_| w.tick(sink, ground, 1.0 / FS)[0].powi(2)).sum();
            (s / n as f32).sqrt()
        };
        assert_eq!(rms(0.5, 0.0), 0.0);
        assert_eq!(rms(5.0, 6.0), 0.0);
        let full = rms(5.0, 0.0);
        assert!((0.04..0.06).contains(&full), "{full}");
    }
}
