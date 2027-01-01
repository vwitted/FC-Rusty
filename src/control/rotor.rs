//! Rotor speed: estimating it from ESC telemetry, and controlling it.
//!
//! Speeds are fractions of `Airframe::max_speed`. Motor order is the
//! mixer's.

#![allow(dead_code)]

use crate::airframe::Airframe;

/// Rotor speeds, from telemetry where it arrives and from the motor model
/// where it does not.
///
/// A lost frame is normal and a lost motor must not stop control, so each
/// motor falls back to its own lag model on the last command.
///
/// Also learns how fast each rotor really turns for a given command,
/// relative to the speed curve. A sagging battery, a worn motor or a prop
/// unlike the one on the bench all make it less. INDI corrects only from
/// the speed it measures, so an uncorrected shortfall leaves a standing
/// attitude error: 3 degrees on a low battery in the sim.
pub struct RotorState {
    speed: [f32; 4],
    command: [f32; 4],
    /// What the lag model makes of the commands, at a ratio of 1.
    expected: [f32; 4],
    ratio: [f32; 4],
    missing_s: [f32; 4],
    started: bool,
}

/// Without telemetry for this long, a motor is reported as estimated.
pub const TELEMETRY_STALE_S: f32 = 0.02;

/// Averaging time of the learned ratio, s. Slow against the rotors, so that
/// lag is not mistaken for shortfall; fast against the battery.
const RATIO_TAU_S: f32 = 0.3;
const RATIO_MIN: f32 = 0.6;
const RATIO_MAX: f32 = 1.2;

impl RotorState {
    pub const fn new() -> Self {
        Self {
            speed: [0.0; 4],
            command: [0.0; 4],
            expected: [0.0; 4],
            ratio: [1.0; 4],
            missing_s: [0.0; 4],
            started: false,
        }
    }

    /// Take one telemetry reading per motor, as eRPM periods.
    pub fn update(&mut self, model: &Airframe, period_us: &[Option<f32>; 4], dt: f32) -> [f32; 4] {
        for i in 0..4 {
            let lag = (dt / model.motor_tau[i]).min(1.0);
            self.expected[i] += (self.command[i] - self.expected[i]) * lag;
            match period_us[i].filter(|p| p.is_finite() && *p > 0.0) {
                Some(p) => {
                    self.speed[i] = model.speed_from_erpm_period_us(p).clamp(0.0, 1.2);
                    self.missing_s[i] = 0.0;
                    // Near a standstill the ratio is all offset.
                    if self.expected[i] > 0.1 {
                        let now = (self.speed[i] / self.expected[i]).clamp(RATIO_MIN, RATIO_MAX);
                        self.ratio[i] += (now - self.ratio[i]) * (dt / RATIO_TAU_S).min(1.0);
                    }
                }
                None => {
                    self.speed[i] += (self.command[i] * self.ratio[i] - self.speed[i]) * lag;
                    self.missing_s[i] += dt;
                }
            }
        }
        self.started |= period_us.iter().all(|p| p.is_some());
        self.speed
    }

    /// Record the speed, on the curve, of the throttle just sent.
    pub fn commanded(&mut self, speed: [f32; 4]) {
        // Before the first telemetry, assume the rotors are where they were
        // told to be.
        if !self.started {
            self.speed = speed;
            self.expected = speed;
            self.started = true;
        }
        self.command = speed;
    }

    pub fn speed(&self) -> [f32; 4] {
        self.speed
    }

    /// Speed each motor will settle at on its present command.
    pub fn target(&self) -> [f32; 4] {
        core::array::from_fn(|i| self.command[i] * self.ratio[i])
    }

    /// Learned speed over expected speed, per motor.
    pub fn ratio(&self) -> [f32; 4] {
        self.ratio
    }

    pub fn is_measured(&self, motor: usize) -> bool {
        self.missing_s[motor] < TELEMETRY_STALE_S
    }
}

/// Speed command that makes a rotor approach `want` with time constant
/// `tau`, whatever its own. Overdrives a slow motor, and so brings unequal
/// motors to the same response. Divided by the learned ratio, so that the
/// rotor settles at `want` and not at what the speed curve says.
pub fn lead(model: &Airframe, tau: f32, want: [f32; 4], state: &RotorState, floor: f32) -> [f32; 4] {
    if tau <= 0.0 {
        return want;
    }
    core::array::from_fn(|i| {
        let s = state.speed[i];
        let cmd = s + model.motor_tau[i] / tau * (want[i] - s);
        (cmd / state.ratio[i]).clamp(floor, 1.0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::DEADCAT_7IN;
    use crate::sim::conditions::{Battery, EscTelemetry, TelemetryFault};
    use crate::sim::{MotorForces, QuadSim};

    const DT: f32 = 125e-6;
    /// Samples to let the ratio settle before the step.
    const SETTLE: usize = 12_000;

    /// Step all rotors from 0.25 to 0.32 and return each motor's 63 % rise
    /// time, s, and final speed.
    fn respond(tau: f32, battery: Battery) -> ([f32; 4], [f32; 4]) {
        let p = DEADCAT_7IN;
        let mut sim = QuadSim::new_hovering(p, 1000.0);
        sim.battery = battery;
        sim.rotor_speed = [0.25; 4];
        let mut esc = EscTelemetry::new(TelemetryFault::NONE, 1);
        let mut rs = RotorState::new();
        rs.commanded([0.25; 4]);
        let mut t63 = [f32::NAN; 4];
        for k in 0..SETTLE + 2400 {
            rs.update(&p, &esc.exchange(&p, &sim.rotor_speed), DT);
            let want = if k < SETTLE { 0.25 } else { 0.32 };
            let cmd = lead(&p, tau, [want; 4], &rs, 0.05);
            rs.commanded(cmd);
            sim.step(&MotorForces { motors: cmd.map(|c| p.speed_curve.throttle(c)) }, DT);
            for m in 0..4 {
                if t63[m].is_nan() && sim.rotor_speed[m] >= 0.25 + 0.632 * 0.07 {
                    t63[m] = (k - SETTLE) as f32 * DT;
                }
            }
        }
        (t63, sim.rotor_speed)
    }

    #[test]
    fn lead_makes_unequal_motors_respond_alike_and_faster() {
        let spread = |t: &[f32; 4]| {
            t.iter().cloned().fold(0.0, f32::max) - t.iter().cloned().fold(f32::MAX, f32::min)
        };
        let (open, _) = respond(0.0, Battery::FULL);
        let (fast, end) = respond(0.015, Battery::FULL);
        assert!(spread(&open) > 0.010, "{open:?}");
        assert!(spread(&fast) < 0.002, "{fast:?}");
        assert!(fast.iter().all(|t| (0.013..0.022).contains(t)), "{fast:?}");
        assert!(end.iter().all(|s| (s - 0.32).abs() < 0.003), "{end:?}");
    }

    /// On a tired battery the throttle curve alone leaves the rotors slow.
    #[test]
    fn the_learned_ratio_removes_the_error_from_a_low_battery() {
        let low = Battery { open_circuit: 0.85, sag_at_full: 0.0 };
        let error = |s: [f32; 4]| s.iter().fold(0.0f32, |w, v| w.max((v / 0.32 - 1.0).abs()));
        let (open, closed) = (error(respond(0.0, low).1), error(respond(0.015, low).1));
        assert!(open > 0.14 && closed < 0.01, "open {open}, closed {closed}");
    }

    /// One motor's telemetry stops while its speed is changing. The model
    /// must follow, and telemetry returning must not jump.
    #[test]
    fn a_silent_motor_follows_its_model() {
        let p = DEADCAT_7IN;
        let mut sim = QuadSim::new_hovering(p, 1000.0);
        let mut esc = EscTelemetry::new(TelemetryFault::NONE, 1);
        let mut rs = RotorState::new();
        rs.commanded(sim.rotor_speed);
        let mut worst = 0.0f32;
        for k in 0..16_000 {
            let mut r = esc.exchange(&p, &sim.rotor_speed);
            let silent = (4000..12_000).contains(&k);
            if silent {
                r[1] = None;
            }
            let s = rs.update(&p, &r, DT);
            if k > 10 {
                worst = worst.max((s[1] / sim.rotor_speed[1] - 1.0).abs());
            }
            if !(4150..4170).contains(&k) {
                assert_eq!(rs.is_measured(1), !(4160..12_000).contains(&k), "at {k}");
            }
            let cmd = 0.28 + 0.03 * libm::sinf(k as f32 * DT * 12.0);
            rs.commanded([cmd; 4]);
            sim.step(&MotorForces { motors: [p.speed_curve.throttle(cmd); 4] }, DT);
        }
        assert!(worst < 0.03, "worst error {worst}");
    }
}
