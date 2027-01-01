//! What each motor really does to this aircraft, learned in flight.
//!
//! INDI needs, for every motor and axis, the angular acceleration one unit of
//! thrust gives: torque arm and thrust over inertia. Only that ratio matters
//! to it, so that ratio is what is identified, as a multiple of the
//! airframe's figure. Each motor's lag is identified the same way.
//!
//! Recursive least squares on quantities with their slow part removed, which
//! leaves out constant disturbances: centre of gravity, wind, trim. After
//! Blaha et al. 2024 (arXiv 2406.11723), who identify from nothing; this
//! starts at the airframe's figures and corrects them.
//!
//! Learning stops unless the aircraft is being moved about. In a quiet hover
//! the rotors follow the gyro's noise, and the fit would return the
//! controller's own gain in place of the aircraft's.

#![allow(dead_code)]

use crate::airframe::Airframe;

/// Length of one observation, s. What is fitted are integrals over it, exact
/// for any length; the longer it is, the less of the vibration is left.
const WINDOW_S: f32 = 0.02;
/// Time constant of the slow part removed, s.
const TREND_S: f32 = 0.3;
/// Prior 1σ of a multiplier, and the most it may grow back to.
const SIGMA_PRIOR: f32 = 0.15;
/// Seconds of excitation after which old evidence has faded.
const MEMORY_S: f32 = 10.0;
/// Commanded angular acceleration, by axis, below which an observation is
/// mostly noise, rad/s². Yaw has a tenth of the authority.
const EXCITED: [f32; 3] = [8.0, 8.0, 3.0];
/// The same for a motor: distance of speed from command, fraction of full.
const EXCITED_ROTOR: f32 = 0.01;
/// Least squared correlation between measurement and the airframe's figures.
const CORRELATED: f32 = 0.9;
/// Averaging time of that, s of excitation.
const QUALITY_S: f32 = 0.5;
/// An estimate outside these ends the fit it belongs to, until power-off,
/// and returns it to the airframe's figures. Strong vibration at one
/// low frequency (15 deg/s at 30 Hz) passes every other check and ends here.
const RANGE: [f32; 2] = [0.4, 2.0];

/// Recursive least squares for `y = x·θ`, θ near 1.
#[derive(Debug, Clone, Copy)]
struct Fit<const N: usize> {
    theta: [f32; N],
    p: [[f32; N]; N],
    /// Running mean square of the residual.
    noise: f32,
    /// Running means of y², of its value by the airframe's figures squared,
    /// and of their product.
    power: [f32; 3],
    count: u32,
    /// An estimate left `RANGE`. Nothing more is learned.
    rejected: bool,
}

impl<const N: usize> Fit<N> {
    fn new(noise: f32) -> Self {
        let mut p = [[0.0; N]; N];
        for (i, row) in p.iter_mut().enumerate() {
            row[i] = SIGMA_PRIOR * SIGMA_PRIOR;
        }
        Self { theta: [1.0; N], p, noise, power: [0.0; 3], count: 0, rejected: false }
    }

    fn update(&mut self, x: [f32; N], y: f32, dt: f32) {
        if self.rejected {
            return;
        }
        let px: [f32; N] = core::array::from_fn(|i| (0..N).map(|j| self.p[i][j] * x[j]).sum());
        let gain: f32 = (0..N).map(|i| x[i] * px[i]).sum();
        let fitted: f32 = (0..N).map(|i| x[i] * self.theta[i]).sum();
        let miss = y - fitted;
        let told: f32 = x.iter().sum();
        let s = gain + self.noise;
        let blend = (dt / QUALITY_S).min(1.0);
        if !(miss.is_finite() && s.is_finite() && s > 0.0) {
            return;
        }
        for (mean, now) in self.power.iter_mut().zip([y * y, told * told, y * told]) {
            *mean += (now - *mean) * blend;
        }
        // A knock is not evidence about the motors.
        if miss * miss > 16.0 * s {
            self.noise += (miss * miss - self.noise).min(self.noise) * blend;
            return;
        }
        self.noise += (miss * miss - self.noise) * blend;
        // Vibration reaches the gyro without turning the aircraft, and the
        // controller answers it. Measurement and expectation then go
        // different ways, and nothing is to be learned. By correlation, so
        // that a figure wrong by a factor does not look like vibration; with
        // the airframe's figures, because fitted ones can follow a pure tone.
        let [yy, tt, yt] = self.power;
        if yt <= 0.0 || yt * yt < CORRELATED * yy * tt {
            return;
        }
        for i in 0..N {
            self.theta[i] += px[i] * miss / s;
        }
        // No aircraft is that far from its description. What was learned did
        // not come from the motors, and whatever caused it is still there.
        if self.theta.iter().any(|t| !(RANGE[0]..=RANGE[1]).contains(t)) {
            *self = Self { rejected: true, ..Self::new(self.noise) };
            return;
        }
        let prior = SIGMA_PRIOR * SIGMA_PRIOR;
        for i in 0..N {
            for j in 0..N {
                self.p[i][j] -= px[i] * px[j] / s;
            }
        }
        // Old evidence fades, never past the prior.
        for i in 0..N {
            self.p[i][i] = (self.p[i][i] + prior * dt / MEMORY_S).min(prior);
        }
        self.count = self.count.wrapping_add(1);
    }
}

/// One sample of a flight, on one time base (`sync_filter`).
#[derive(Debug, Clone, Copy)]
pub struct IdInput {
    /// Body rate, rad/s.
    pub rate: [f32; 3],
    /// Thrust fraction (speed squared) per motor.
    pub thrust: [f32; 4],
    /// Measured speed per motor, fraction of full.
    pub speed: [f32; 4],
    /// Speed each motor is told to go to, as it would settle.
    pub target: [f32; 4],
    /// Flying, unsaturated, with telemetry from every motor.
    pub usable: bool,
    pub dt: f32,
}

/// Multiples of the airframe's figures.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Identified {
    /// [roll, pitch, yaw][motor]: angular acceleration per thrust. Yaw is
    /// one figure for all motors.
    pub effect: [[f32; 4]; 3],
    /// Angular acceleration in yaw per rotor acceleration.
    pub rotor_inertia: f32,
    /// Motor lag.
    pub lag: [f32; 4],
    /// Seconds of evidence, per axis and per motor.
    pub axis_s: [f32; 3],
    pub motor_s: [f32; 4],
    /// A fit gave impossible figures and was dropped: strong vibration, or
    /// an airframe file that is far out.
    pub rejected: bool,
}

impl Identified {
    pub const NOMINAL: Identified = Identified {
        effect: [[1.0; 4]; 3],
        rotor_inertia: 1.0,
        lag: [1.0; 4],
        axis_s: [0.0; 3],
        motor_s: [0.0; 4],
        rejected: false,
    };

    /// Evidence, s, below which an estimate is still mostly the prior.
    pub const ENOUGH_S: f32 = 1.0;

    /// The estimate furthest from 1 among those with enough evidence.
    pub fn worst(&self) -> f32 {
        let axes = (0..3)
            .filter(|&a| self.axis_s[a] >= Self::ENOUGH_S)
            .flat_map(|a| self.effect[a].iter().copied());
        let lags = (0..4).filter(|&m| self.motor_s[m] >= Self::ENOUGH_S).map(|m| self.lag[m]);
        axes.chain(lags).fold(1.0, |w: f32, v| {
            if libm::fabsf(v - 1.0) > libm::fabsf(w - 1.0) { v } else { w }
        })
    }
}

pub struct OnlineId {
    /// Angular acceleration per thrust fraction, rad/s²: [axis][motor].
    per_thrust: [[f32; 4]; 3],
    /// Yaw acceleration per normalised rotor acceleration.
    per_spin: [f32; 4],
    inertia: [f32; 3],
    tau: [f32; 4],
    /// Sums over the present window.
    time: f32,
    sum_thrust: [f32; 4],
    sum_gap: [f32; 4],
    sum_gyro: [f32; 3],
    start_rate: [f32; 3],
    start_speed: [f32; 4],
    start_root: [f32; 4],
    good: bool,
    /// Slow part of each observation: acceleration, thrust, rotor
    /// acceleration, rotor gap, rotor acceleration as measured.
    trend: Option<[f32; 19]>,
    roll_pitch: [Fit<4>; 2],
    /// Thrust of all motors alike, and rotor acceleration. Yaw commands move
    /// the motors together, so a figure for each could not be told apart.
    yaw: Fit<2>,
    lag: [Fit<1>; 4],
}

impl OnlineId {
    pub fn new(model: &Airframe) -> Self {
        let mut per_thrust = [[0.0; 4]; 3];
        for m in 0..4 {
            let t = model.motor_torque(m);
            for a in 0..3 {
                per_thrust[a][m] = t[a] / model.inertia[a];
            }
        }
        Self {
            per_thrust,
            per_spin: core::array::from_fn(|m| {
                model.spin_sign(m) * model.rotor_inertia * model.max_speed / model.inertia[2]
            }),
            inertia: model.inertia,
            tau: model.motor_tau,
            time: 0.0,
            sum_thrust: [0.0; 4],
            sum_gap: [0.0; 4],
            sum_gyro: [0.0; 3],
            start_rate: [0.0; 3],
            start_speed: [0.0; 4],
            start_root: [0.0; 4],
            good: false,
            trend: None,
            roll_pitch: [Fit::new(4.0); 2],
            yaw: Fit::new(1.0),
            lag: [Fit::new(0.01); 4],
        }
    }

    /// The flight was interrupted: keep what was learned, drop the
    /// unfinished observation.
    pub fn interrupt(&mut self) {
        self.time = 0.0;
        self.good = false;
        self.trend = None;
    }

    pub fn estimate(&self) -> Identified {
        let s = |n: u32| n as f32 * WINDOW_S;
        let y = self.yaw.theta;
        Identified {
            effect: [self.roll_pitch[0].theta, self.roll_pitch[1].theta, [y[0]; 4]],
            rotor_inertia: y[1],
            // The fit is of 1/τ.
            lag: core::array::from_fn(|m| 1.0 / self.lag[m].theta[0]),
            axis_s: [s(self.roll_pitch[0].count), s(self.roll_pitch[1].count), s(self.yaw.count)],
            motor_s: core::array::from_fn(|m| s(self.lag[m].count)),
            rejected: self.yaw.rejected
                || self.roll_pitch.iter().any(|f| f.rejected)
                || self.lag.iter().any(|f| f.rejected),
        }
    }

    /// One sample. Returns the length, s, of the observation it completed.
    pub fn push(&mut self, x: &IdInput) -> Option<f32> {
        if !x.usable {
            self.interrupt();
            return None;
        }
        let root = x.thrust.map(|t| libm::sqrtf(t.max(0.0)));
        if !self.good {
            self.begin(x, root);
            return None;
        }
        self.time += x.dt;
        for m in 0..4 {
            self.sum_thrust[m] += x.thrust[m] * x.dt;
            self.sum_gap[m] += (x.target[m] - x.speed[m]) * x.dt;
        }
        let [p, q, r] = x.rate;
        let [ix, iy, iz] = self.inertia;
        for (a, v) in
            [q * r * (iz - iy) / ix, r * p * (ix - iz) / iy, p * q * (iy - ix) / iz].into_iter().enumerate()
        {
            self.sum_gyro[a] += v * x.dt;
        }
        if self.time < WINDOW_S - 0.5 * x.dt {
            return None;
        }
        let length = self.time;
        self.observe(x, root);
        self.begin(x, root);
        Some(length)
    }

    fn begin(&mut self, x: &IdInput, root: [f32; 4]) {
        self.time = 0.0;
        self.sum_thrust = [0.0; 4];
        self.sum_gap = [0.0; 4];
        self.sum_gyro = [0.0; 3];
        self.start_rate = x.rate;
        self.start_speed = x.speed;
        self.start_root = root;
        self.good = true;
    }

    fn observe(&mut self, x: &IdInput, root: [f32; 4]) {
        let t = self.time;
        let mut now = [0.0f32; 19];
        for a in 0..3 {
            now[a] = (x.rate[a] - self.start_rate[a] + self.sum_gyro[a]) / t;
        }
        for m in 0..4 {
            now[3 + m] = self.sum_thrust[m] / t;
            now[7 + m] = (root[m] - self.start_root[m]) / t;
            now[11 + m] = self.sum_gap[m] / t;
            now[15 + m] = (x.speed[m] - self.start_speed[m]) / t;
        }
        let Some(trend) = self.trend.as_mut() else {
            self.trend = Some(now);
            return;
        };
        let blend = (t / TREND_S).min(1.0);
        let mut d = [0.0f32; 19];
        for i in 0..19 {
            d[i] = now[i] - trend[i];
            trend[i] += d[i] * blend;
        }

        for a in 0..2 {
            let g: [f32; 4] = core::array::from_fn(|m| self.per_thrust[a][m] * d[3 + m]);
            if libm::fabsf(g.iter().sum()) > EXCITED[a] {
                self.roll_pitch[a].update(g, d[a], t);
            }
        }
        let g = [
            (0..4).map(|m| self.per_thrust[2][m] * d[3 + m]).sum(),
            (0..4).map(|m| self.per_spin[m] * d[7 + m]).sum(),
        ];
        if libm::fabsf(g[0] + g[1]) > EXCITED[2] {
            self.yaw.update(g, d[2], t);
        }
        for m in 0..4 {
            if libm::fabsf(d[11 + m]) > EXCITED_ROTOR {
                self.lag[m].update([d[11 + m] / self.tau[m]], d[15 + m], t);
            }
        }
    }
}

/// Estimates on their way into the controller: slowly, and never far.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Applied {
    pub effect: [[f32; 4]; 3],
    pub lag: [f32; 4],
}

impl Applied {
    /// Furthest from the airframe's figure.
    pub const MAX: f32 = 0.3;
    /// Fastest change, 1/s.
    pub const SLEW: f32 = 0.05;

    pub const NOMINAL: Applied = Applied { effect: [[1.0; 4]; 3], lag: [1.0; 4] };

    pub fn follow(&mut self, id: &Identified, dt: f32) {
        let step = Self::SLEW * dt;
        let go = |now: &mut f32, want: f32| {
            let want = want.clamp(1.0 - Self::MAX, 1.0 + Self::MAX);
            *now += (want - *now).clamp(-step, step);
        };
        for a in 0..3 {
            if id.axis_s[a] >= Identified::ENOUGH_S {
                for m in 0..4 {
                    go(&mut self.effect[a][m], id.effect[a][m]);
                }
            }
        }
        for m in 0..4 {
            if id.motor_s[m] >= Identified::ENOUGH_S {
                go(&mut self.lag[m], id.lag[m]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::{deadcat_7in::TUNING_INDI, DEADCAT_7IN};
    use crate::control::stack::{InnerInput, InnerLoop, Setpoint, Tuning};
    use crate::sim::conditions::{EscTelemetry, TelemetryFault};
    use crate::sim::sensors::Rng;
    use crate::sim::{MotorForces, QuadSim};

    const DT: f32 = 125e-6;

    struct Trial {
        truth: Airframe,
        prop_scale: [f32; 4],
        /// Rate commands, deg/s, at time t.
        command: fn(f32) -> [f32; 3],
        noise_dps: f32,
        /// Gyro vibration on every axis: deg/s, Hz.
        shake: (f32, f32),
        telemetry: TelemetryFault,
        live: bool,
        total_s: f32,
    }

    fn still(_: f32) -> [f32; 3] {
        [0.0; 3]
    }

    /// Small, quick commands on all three axes together.
    fn brisk(t: f32) -> [f32; 3] {
        let square = |hz: f32, phase: f32| if libm::sinf(6.2832 * hz * t + phase) > 0.0 { 1.0 } else { -1.0 };
        [60.0 * square(1.3, 0.0), 60.0 * square(1.7, 1.0), 50.0 * square(0.9, 2.0)]
    }

    const PLAIN: Trial = Trial {
        truth: DEADCAT_7IN,
        prop_scale: [1.0; 4],
        command: brisk,
        noise_dps: 1.0,
        shake: (0.0, 1.0),
        telemetry: TelemetryFault::NONE,
        live: false,
        total_s: 15.0,
    };

    fn fly(t: &Trial) -> InnerLoop {
        let mut sim = QuadSim::new_hovering(t.truth, 1000.0);
        sim.prop_scale = t.prop_scale;
        let mut esc = EscTelemetry::new(t.telemetry, 3);
        let mut rng = Rng::new(7);
        let tuning = Tuning { live_id: t.live, gyro_fc_hz: 0.0, ..TUNING_INDI };
        let mut inner = InnerLoop::new(&DEADCAT_7IN, &tuning, 1.0 / DT);
        inner.start_airborne();
        for k in 0..(t.total_s / DT) as usize {
            let mut gyro = sim.read_imu().gyro;
            assert!(gyro.iter().all(|g| g.abs() < 250.0), "out of hand at {} s: {gyro:?}", k as f32 * DT);
            for (i, g) in gyro.iter_mut().enumerate() {
                let turn = 6.2832 * t.shake.1 * k as f32 * DT + i as f32;
                *g += t.noise_dps * rng.normal() + t.shake.0 * libm::sinf(turn);
            }
            let out = inner.step(&InnerInput {
                thrust: t.truth.hover_throttle(),
                setpoint: Setpoint::Rate((t.command)(k as f32 * DT)),
                attitude: [1.0, 0.0, 0.0, 0.0],
                gyro_dps: gyro,
                erpm_period_us: esc.exchange(&t.truth, &sim.rotor_speed),
                specific_force: 9.81,
                dt: DT,
            });
            sim.step(&MotorForces { motors: out.motors }, DT);
        }
        inner
    }

    /// Largest relative error of the estimates against `want`.
    fn furthest(id: &Identified, want: [[f32; 4]; 3]) -> f32 {
        let pairs = (0..3).flat_map(|a| (0..4).map(move |m| (a, m)));
        pairs.map(|(a, m)| (id.effect[a][m] / want[a][m] - 1.0).abs()).fold(0.0, f32::max)
    }

    #[test]
    fn recovers_what_the_airframe_file_got_wrong() {
        let p = DEADCAT_7IN;
        let plain = fly(&PLAIN).identified();
        assert!(furthest(&plain, [[1.0; 4]; 3]) < 0.1, "nothing wrong: {plain:?}");
        assert!(plain.axis_s.iter().all(|&s| s > Identified::ENOUGH_S), "{plain:?}");

        let heavy = fly(&Trial { truth: Airframe { inertia: p.inertia.map(|i| i * 1.25), ..p }, ..PLAIN });
        let id = heavy.identified();
        assert!(furthest(&id, [[0.8; 4]; 3]) < 0.15, "inertia x1.25: {id:?}");
        assert!((id.rotor_inertia / 0.8 - 1.0).abs() < 0.15, "{id:?}");

        let slow = fly(&Trial {
            truth: Airframe {
                motor_tau: p.motor_tau.map(|t| t * 1.3),
                yaw_torque_coeff: p.yaw_torque_coeff * 1.3,
                ..p
            },
            ..PLAIN
        });
        let id = slow.identified();
        assert!(id.lag.iter().all(|l| (l / 1.3 - 1.0).abs() < 0.15), "lag x1.3: {id:?}");
        assert!((id.effect[2][0] / 1.3 - 1.0).abs() < 0.15, "yaw x1.3: {id:?}");
    }

    /// One prop at 75 %: the weak motor stands out from the others.
    #[test]
    fn finds_the_weak_motor() {
        let id = fly(&Trial { prop_scale: [1.0, 1.0, 0.75, 1.0], ..PLAIN }).identified();
        for a in 0..2 {
            let others = [0, 1, 3].map(|m| id.effect[a][m]);
            assert!(others.iter().all(|&o| o > id.effect[a][2] + 0.05), "axis {a}: {id:?}");
        }
        assert!((id.effect[0][2] / 0.75 - 1.0).abs() < 0.15, "{id:?}");
    }

    /// The controller reacting to gyro noise must not pass for evidence.
    #[test]
    fn a_hover_teaches_nothing() {
        for noise_dps in [1.0, 4.0] {
            let id = fly(&Trial { command: still, noise_dps, total_s: 60.0, ..PLAIN }).identified();
            assert!(id.axis_s.iter().all(|&s| s < Identified::ENOUGH_S), "{noise_dps}: {id:?}");
            assert!(furthest(&id, [[1.0; 4]; 3]) < 0.02, "{noise_dps}: {id:?}");
        }
    }

    /// Vibration the aircraft does not follow. Every estimate must be right
    /// or not given.
    #[test]
    fn vibration_teaches_nothing_false() {
        for shake in [(3.0, 110.0), (5.0, 80.0), (3.0, 45.0), (10.0, 50.0), (5.0, 30.0)] {
            for command in [still as fn(f32) -> [f32; 3], brisk] {
                let id = fly(&Trial { command, shake, total_s: 20.0, ..PLAIN }).identified();
                for a in (0..3).filter(|&a| id.axis_s[a] >= Identified::ENOUGH_S) {
                    assert!(id.effect[a].iter().all(|e| (e - 1.0).abs() < 0.2), "{shake:?}: {id:?}");
                }
                for m in (0..4).filter(|&m| id.motor_s[m] >= Identified::ENOUGH_S) {
                    assert!((id.lag[m] - 1.0).abs() < 0.1, "{shake:?}: {id:?}");
                }
            }
        }
    }

    /// A tone so strong and low that it cannot be told from motion. The
    /// estimates may be wrong. Using them must still fly: `fly` checks that
    /// the aircraft stays in hand.
    #[test]
    fn live_use_survives_vibration_that_fools_it() {
        for command in [still as fn(f32) -> [f32; 3], brisk] {
            let l = fly(&Trial { command, shake: (15.0, 30.0), live: true, total_s: 20.0, ..PLAIN });
            let a = l.applied();
            assert!(a.effect.iter().flatten().chain(&a.lag).all(|v| (v - 1.0).abs() <= Applied::MAX + 1e-3), "{a:?}");
        }
    }

    #[test]
    fn bad_telemetry_is_ignored() {
        let dead = TelemetryFault { loss: 0.0, dead: Some(1) };
        let id = fly(&Trial { telemetry: dead, ..PLAIN }).identified();
        // The first 20 ms pass before the motor counts as silent.
        assert!(id.axis_s.iter().chain(&id.motor_s).all(|&s| s < 0.02), "{id:?}");
        let lossy = TelemetryFault { loss: 0.05, dead: None };
        let id = fly(&Trial { telemetry: lossy, ..PLAIN }).identified();
        assert!(furthest(&id, [[1.0; 4]; 3]) < 0.1, "{id:?}");
    }

    #[test]
    fn nothing_is_applied_unless_asked_and_then_slowly_and_not_far() {
        let truth = Airframe { inertia: DEADCAT_7IN.inertia.map(|i| i * 2.0), ..DEADCAT_7IN };
        let off = fly(&Trial { truth, ..PLAIN });
        assert_eq!(off.applied(), Applied::NOMINAL);
        let early = fly(&Trial { truth, live: true, total_s: 3.0, ..PLAIN }).applied();
        let late = fly(&Trial { truth, live: true, total_s: 25.0, ..PLAIN }).applied();
        for v in early.effect.iter().flatten() {
            assert!((1.0 - v).abs() <= 3.0 * Applied::SLEW + 1e-3, "{early:?}");
        }
        // Truth is 0.5; the limit is 0.7.
        assert!(late.effect[0].iter().all(|v| (v - 0.7).abs() < 0.01), "{late:?}");
    }

    /// Live use must stay off in everything that can be selected to fly.
    #[test]
    fn no_shipped_tuning_uses_it_live() {
        assert!(!Tuning::BASE.live_id);
        for (name, t) in crate::airframes::deadcat_7in::TUNINGS {
            assert!(!t.live_id, "{name}");
        }
    }
}
