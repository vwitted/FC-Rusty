//! Incremental nonlinear dynamic inversion: an angular-acceleration loop.
//!
//! The torque to command is the torque the rotors are making now, known from
//! their measured speed, plus inertia times the angular acceleration still
//! missing:
//!
//! ```text
//! tau = G·w_f² + I·(k·(Ω_sp - Ω) + Ω̇_sp - Ω̇_f)
//! ```
//!
//! Whatever else turns the aircraft (centre-of-gravity offset, a damaged
//! prop, prop wash) is already in Ω̇_f, so it is cancelled without being
//! modelled. The law integrates, so it needs telemetry it can trust, filters
//! that match (`sync_filter`), and to be told when it is on the ground.
//!
//! References: Smeur et al. 2016; Sun et al. 2022 (arXiv 2109.01365) eq.
//! 31-35; Blaha et al. 2024 (arXiv 2406.11723) for the gain rule.
//!
//! Body FRD, SI units. Rotor speeds are fractions of full, and the unknowns
//! of the allocation are their squares, i.e. thrust fractions.

#![allow(dead_code)]

use crate::airframe::{Airframe, GRAVITY};
use crate::control::allocation::allocate;
use crate::control::sync_filter::{SyncConfig, SyncFilter, Synced};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IndiTuning {
    /// Rate error to angular acceleration, 1/s: [roll, pitch, yaw].
    pub rate_gain: [f32; 3],
    /// Integral of rate error, as a fraction of the proportional term per
    /// second. Pure INDI has none: it cancels every torque it can measure,
    /// but a rotor that does not reach the speed asked of it leaves a
    /// standing rate error. Yaw shows it first, because it turns on small
    /// differences in speed.
    pub integral: f32,
    /// Low-pass on angular acceleration and rotor thrust, Hz.
    pub sync_fc_hz: f32,
    /// Notches per rotor, 0 to 2.
    pub notch_harmonics: usize,
    pub notch_q: f32,
    /// Allocation priority: [thrust, roll, pitch, yaw].
    pub weight: [f32; 4],
    /// Lowest throttle in flight. Keeps the rotors turning and their
    /// telemetry alive.
    pub idle_throttle: f32,
    /// Samples per controller step.
    pub divider: u32,
}

impl IndiTuning {
    /// Starting values. The gain for an actuator of time constant `tau` is
    /// 1/(4·ζ²·tau); this is ζ = 0.7 at the 15 ms the rotor loop is set to.
    /// Weights are those of Sun et al., Table I.
    pub const BASE: IndiTuning = IndiTuning {
        rate_gain: [34.0, 34.0, 12.0],
        integral: 4.0,
        sync_fc_hz: 20.0,
        notch_harmonics: 1,
        notch_q: 5.0,
        weight: [0.001, 10.0, 10.0, 0.1],
        idle_throttle: 0.05,
        divider: 4,
    };
}

#[derive(Debug, Clone, Copy)]
pub struct IndiInput {
    /// Collective thrust, N.
    pub thrust: f32,
    pub rate_sp: [f32; 3],
    /// Angular acceleration feedforward, rad/s².
    pub rate_dot_sp: [f32; 3],
    /// Front-end-filtered gyro, rad/s.
    pub rate: [f32; 3],
    /// Rotor speeds, fractions of full.
    pub speed: [f32; 4],
    /// Magnitude of the accelerometer reading, m/s².
    pub specific_force: f32,
    pub dt: f32,
}

/// Is the aircraft resting on something?
///
/// On the ground the aircraft does not respond, and an integrating law
/// winds up until it flips at take-off.
struct ContactDetector {
    contact: bool,
    for_s: f32,
}

impl ContactDetector {
    /// Flying needs enough lift and a sign of movement, together: the
    /// accelerometer away from 1 g, or rotation. Lift is calculated from
    /// `max_thrust`, and if that is overstated the sum says "flying" while
    /// the aircraft still stands on the ground. A perfectly still hover is
    /// left on the ground law, which flies it; the first disturbance ends
    /// that.
    const LIFT_OFF: f32 = 0.9;
    const MOVING_G: f32 = 0.07;
    const LIFT_OFF_S: f32 = 0.05;
    /// Landing needs low commanded thrust, no rotation, and the ground's
    /// reaction on the accelerometer, together and for a while. A fast
    /// descent has the first, never the other two.
    const LANDED: f32 = 0.5;
    const LANDED_RATE: f32 = 0.09; // 5 deg/s
    const LANDED_S: f32 = 0.3;

    fn update(&mut self, weight: f32, lift: f32, x: &IndiInput) -> bool {
        let still = x.rate.iter().all(|r| libm::fabsf(*r) < Self::LANDED_RATE);
        let (changing, hold) = if self.contact {
            let moving = libm::fabsf(x.specific_force - GRAVITY) > Self::MOVING_G * GRAVITY;
            (lift > Self::LIFT_OFF * weight && (moving || !still), Self::LIFT_OFF_S)
        } else {
            let supported = x.specific_force > 0.9 * GRAVITY;
            (x.thrust < Self::LANDED * weight && still && supported, Self::LANDED_S)
        };
        self.for_s = if changing { self.for_s + x.dt } else { 0.0 };
        if self.for_s >= hold {
            self.contact = !self.contact;
            self.for_s = 0.0;
        }
        self.contact
    }
}

pub struct Indi {
    tuning: IndiTuning,
    model: Airframe,
    /// [thrust, roll, pitch, yaw] per unit thrust fraction of each motor.
    g: [[f32; 4]; 4],
    /// Time constant the rotors respond with, for the yaw reaction.
    rotor_tau: [f32; 4],
    filter: SyncFilter,
    contact: ContactDetector,
    last_rate: [f32; 3],
    last_thrust: [f32; 4],
    have_last: bool,
    elapsed: f32,
    count: u32,
    /// Thrust fractions last commanded.
    u: [f32; 4],
    torque: [f32; 3],
    /// Integral term, as an offset on the rate error, rad/s.
    integral: [f32; 3],
    saturated: bool,
    /// Multiples of the airframe's torques in use (`online_id`). All 1
    /// unless live identification is on.
    effect: [[f32; 4]; 3],
    synced: Synced,
}

/// Bound on the integral term, rad/s (57 deg/s).
const INTEGRAL_MAX: f32 = 1.0;

impl Indi {
    /// `fs_hz` is the rate `step` is called at; `rotor_loop_tau` the rotor
    /// loop's time constant, 0 if there is none.
    pub fn new(
        model: &Airframe,
        tuning: &IndiTuning,
        gyro_fc_hz: f32,
        fs_hz: f32,
        rotor_loop_tau: f32,
    ) -> Self {
        let mut g = [[0.0; 4]; 4];
        for m in 0..4 {
            let t = model.motor_torque(m);
            g[0][m] = model.max_thrust / 4.0;
            for axis in 0..3 {
                g[axis + 1][m] = t[axis];
            }
        }
        Self {
            tuning: *tuning,
            model: *model,
            g,
            rotor_tau: if rotor_loop_tau > 0.0 { [rotor_loop_tau; 4] } else { model.motor_tau },
            filter: SyncFilter::new(SyncConfig {
                fs_hz,
                gyro_fc_hz,
                sync_fc_hz: tuning.sync_fc_hz,
                harmonics: tuning.notch_harmonics,
                notch_q: tuning.notch_q,
            }),
            contact: ContactDetector { contact: true, for_s: 0.0 },
            last_rate: [0.0; 3],
            last_thrust: [0.0; 4],
            have_last: false,
            elapsed: 0.0,
            count: 0,
            u: model.hover_speeds().map(|s| s * s),
            torque: [0.0; 3],
            integral: [0.0; 3],
            saturated: false,
            effect: [[1.0; 4]; 3],
            synced: Synced::default(),
        }
    }

    /// Use these multiples of the airframe's torques from now on.
    pub fn set_effect(&mut self, effect: [[f32; 4]; 3]) {
        self.effect = effect;
    }

    /// The filtered signals of the last sample.
    pub fn synced(&self) -> &Synced {
        &self.synced
    }

    pub fn is_saturated(&self) -> bool {
        self.saturated
    }

    /// Start as if already flying. For sim runs that begin in the air.
    pub fn start_airborne(&mut self) {
        self.contact = ContactDetector { contact: false, for_s: 0.0 };
    }

    pub fn in_contact(&self) -> bool {
        self.contact.contact
    }

    pub fn idle_throttle(&self) -> f32 {
        self.tuning.idle_throttle
    }

    /// Torque demand of the last step, N·m.
    pub fn torque(&self) -> [f32; 3] {
        self.torque
    }

    /// One gyro sample. Returns the rotor speeds to hold.
    pub fn step(&mut self, x: &IndiInput) -> [f32; 4] {
        let s = self.filter.push(x.rate, &x.speed);
        self.synced = s;
        self.elapsed += x.dt;
        let lift: f32 = (0..4).map(|m| self.g[0][m] * x.speed[m] * x.speed[m]).sum();
        let contact = self.contact.update(self.model.mass * GRAVITY, lift, x);

        if self.count == 0 {
            self.filter.track(&self.model, &x.speed);
            self.control(x, &s, contact);
            self.last_rate = s.rate_sync;
            self.last_thrust = s.thrust_sync;
            self.have_last = true;
            self.elapsed = 0.0;
        }
        self.count = (self.count + 1) % self.tuning.divider.max(1);
        self.u.map(libm::sqrtf)
    }

    fn control(&mut self, x: &IndiInput, s: &Synced, contact: bool) {
        let t = &self.tuning;
        let floor = {
            let f = self.model.speed_curve.speed(t.idle_throttle);
            f * f
        };
        // Yaw torque per unit of normalised rotor acceleration, by motor.
        let spin_up: [f32; 4] = core::array::from_fn(|m| {
            self.model.spin_sign(m) * self.model.rotor_inertia * self.model.max_speed
        });

        let mut g = self.g;
        for axis in 0..3 {
            for m in 0..4 {
                g[axis + 1][m] *= self.effect[axis][m];
            }
        }

        // Torque the rotors are making, on the filters' time base. Zero in
        // contact, which leaves a plain proportional law.
        let mut made = [0.0f32; 3];
        let mut accel = [0.0f32; 3];
        if !contact && self.have_last && self.elapsed > 0.0 {
            for axis in 0..3 {
                made[axis] = (0..4).map(|m| g[axis + 1][m] * s.thrust_sync[m]).sum();
                accel[axis] = (s.rate_sync[axis] - self.last_rate[axis]) / self.elapsed;
            }
            for m in 0..4 {
                let speed = libm::sqrtf(s.thrust_sync[m].max(floor));
                let speed_dot =
                    (s.thrust_sync[m] - self.last_thrust[m]) / self.elapsed / (2.0 * speed);
                made[2] += spin_up[m] * speed_dot;
            }
        }
        for a in 0..3 {
            if contact {
                self.integral[a] = 0.0;
            } else if !self.saturated {
                let error = x.rate_sp[a] - s.rate[a];
                self.integral[a] = (self.integral[a] + t.integral * error * self.elapsed)
                    .clamp(-INTEGRAL_MAX, INTEGRAL_MAX);
            }
        }
        let want: [f32; 3] = core::array::from_fn(|a| {
            let error = x.rate_sp[a] - s.rate[a] + self.integral[a];
            let demand = t.rate_gain[a] * error + x.rate_dot_sp[a];
            made[a] + self.model.inertia[a] * (demand - accel[a])
        });

        // A commanded change in speed also yaws the frame while it happens:
        // spin_up·(w_cmd - w)/tau. Linearised about the present speed it is
        // one more term per motor in the yaw row.
        let mut rhs = [x.thrust, want[0], want[1], want[2]];
        for m in 0..4 {
            let speed = libm::sqrtf((x.speed[m] * x.speed[m]).max(floor));
            let per_u = spin_up[m] / (self.rotor_tau[m] * 2.0 * speed);
            g[3][m] += per_u;
            rhs[3] += per_u * speed * speed;
        }
        // On failure the last good command stands.
        if let Some(a) = allocate(&g, rhs, t.weight, [floor; 4], [1.0; 4], self.u) {
            self.u = a.u;
            self.saturated = a.saturated.contains(&true);
            self.torque = want;
        }
    }

    /// Armed but not flying: forget everything and expect the ground.
    pub fn reset(&mut self) {
        self.filter.reset();
        self.contact = ContactDetector { contact: true, for_s: 0.0 };
        self.have_last = false;
        self.elapsed = 0.0;
        self.count = 0;
        self.torque = [0.0; 3];
        self.integral = [0.0; 3];
        self.saturated = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::DEADCAT_7IN;
    use crate::control::stack::{InnerInput, InnerKind, InnerLoop, Setpoint, Stack, Tuning};
    use crate::sim::conditions::{EscTelemetry, TelemetryFault};
    use crate::sim::{MotorForces, QuadSim};

    const DT: f32 = 125e-6;
    const R2D: f32 = 180.0 / core::f32::consts::PI;

    fn tuning() -> Tuning {
        Tuning {
            stack: Stack { inner: InnerKind::Indi, ..Tuning::BASE.stack },
            gyro_fc_hz: 0.0, // the sim gyro below is unfiltered
            rotor_tau_s: 0.015,
            ..Tuning::BASE
        }
    }

    /// Fly `truth` on an INDI loop that believes `model`, holding `rate_sp`
    /// (deg/s). `gap` gives the samples skipped before each step. Calls
    /// `each(t, sim, motors)`.
    fn fly(
        truth: Airframe,
        model: Airframe,
        rate_sp: [f32; 3],
        seconds: f32,
        gap: impl Fn(usize) -> usize,
        mut each: impl FnMut(f32, &mut QuadSim, [f32; 4]),
    ) {
        let mut sim = QuadSim::new_hovering(truth, 1000.0);
        let mut esc = EscTelemetry::new(TelemetryFault::NONE, 1);
        let mut inner = InnerLoop::new(&model, &tuning(), 1.0 / DT);
        inner.start_airborne();
        let mut motors = [truth.hover_throttle(); 4];
        let (mut t, mut k) = (0.0, 0);
        while t < seconds {
            let n = 1 + gap(k);
            for _ in 0..n {
                sim.step(&MotorForces { motors }, DT);
            }
            t += n as f32 * DT;
            k += 1;
            let imu = sim.read_imu();
            motors = inner
                .step(&InnerInput {
                    thrust: model.hover_throttle(),
                    setpoint: Setpoint::Rate(rate_sp),
                    attitude: [1.0, 0.0, 0.0, 0.0],
                    gyro_dps: imu.gyro,
                    erpm_period_us: esc.exchange(&truth, &sim.rotor_speed),
                    specific_force: 9.81,
                    dt: n as f32 * DT,
                })
                .motors;
            each(t, &mut sim, motors);
        }
    }

    fn rates(s: &QuadSim) -> [f32; 3] {
        [s.state.roll_rate, s.state.pitch_rate, s.state.yaw_rate]
    }

    #[test]
    fn tracks_a_rate_on_each_axis() {
        let p = DEADCAT_7IN;
        for axis in 0..3 {
            let mut sp = [0.0; 3];
            sp[axis] = 30.0;
            let mut last = [0.0; 3];
            fly(p, p, sp, 0.6, |_| 0, |_, s, _| last = rates(s));
            for i in 0..3 {
                assert!((last[i] - sp[i]).abs() < 3.0, "axis {axis}: {last:?}");
            }
        }
    }

    /// A steady torque the model knows nothing about leaves no rate behind.
    #[test]
    fn rejects_a_steady_torque() {
        let p = DEADCAT_7IN;
        for (axis, nm) in [(0, 0.15), (1, -0.15), (2, 0.03)] {
            let (mut peak, mut end) = (0.0f32, 0.0);
            fly(p, p, [0.0; 3], 1.0, |_| 0, |_, s, _| {
                s.external_torque[axis] = nm;
                end = rates(s)[axis];
                peak = peak.max(end.abs());
            });
            assert!(peak > 2.0 && end.abs() < 1.0, "axis {axis}: peak {peak}, end {end}");
        }
    }

    /// Wrong inertia and thrust, in every combination of the errors expected
    /// before the aircraft has been measured.
    #[test]
    fn tolerates_a_wrong_model() {
        let p = DEADCAT_7IN;
        for inertia in [0.7, 1.0, 1.3] {
            for thrust in [0.8, 1.0, 1.2] {
                let truth = Airframe {
                    inertia: p.inertia.map(|i| i * inertia),
                    max_thrust: p.max_thrust * thrust,
                    ..p
                };
                let mut late = 0.0f32;
                fly(truth, p, [0.0; 3], 2.0, |_| 0, |t, s, _| {
                    s.external_torque[0] = if t < 0.2 { 0.15 } else { 0.0 };
                    if t > 1.5 {
                        late = late.max(rates(s).iter().fold(0.0, |a, r| a.max(r.abs())));
                    }
                });
                assert!(late < 2.0, "inertia x{inertia} thrust x{thrust}: still {late} deg/s");
            }
        }
    }

    /// Flash writes hold the loop off. A 2 ms hole must not read as a burst
    /// of angular acceleration.
    #[test]
    fn a_gap_in_the_samples_does_not_kick() {
        let p = DEADCAT_7IN;
        let jump = |gap: fn(usize) -> usize| {
            let (mut worst, mut last) = (0.0f32, None);
            fly(p, p, [40.0, 0.0, 0.0], 0.5, gap, |t, _, m| {
                if let Some(l) = last {
                    let l: [f32; 4] = l;
                    if t > 0.25 {
                        worst = (0..4).fold(worst, |w, i| w.max((m[i] - l[i]).abs()));
                    }
                }
                last = Some(m);
            });
            worst
        };
        let (steady, gappy) = (jump(|_| 0), jump(|k| if k % 400 == 399 { 15 } else { 0 }));
        assert!(gappy < 0.02 && gappy < steady + 0.015, "steady {steady}, with gaps {gappy}");
    }

    fn resting(thrust_of_weight: f32, rate_sp: f32) -> IndiInput {
        let p = DEADCAT_7IN;
        let weight = p.mass * GRAVITY;
        let speed = libm::sqrtf(thrust_of_weight * weight / p.max_thrust);
        IndiInput {
            thrust: thrust_of_weight * weight,
            rate_sp: [rate_sp, 0.0, 0.0],
            rate_dot_sp: [0.0; 3],
            rate: [0.0; 3],
            speed: [speed; 4],
            specific_force: GRAVITY,
            dt: DT,
        }
    }

    /// Armed on a slope, the attitude loop keeps asking for a correction the
    /// ground will not allow. The torque must not grow while it waits.
    #[test]
    fn does_not_wind_up_on_the_ground() {
        let mut c = Indi::new(&DEADCAT_7IN, &IndiTuning::BASE, 150.0, 1.0 / DT, 0.015);
        let x = resting(0.4, 10.0 / R2D);
        let mut first = None;
        for k in 0..40_000 {
            c.step(&x);
            if k == 800 {
                first = Some(c.torque());
            }
        }
        assert!(c.in_contact());
        assert_eq!(Some(c.torque()), first);

        // The same input does wind up a controller that thinks it is
        // flying, which is what the contact detector is for. Free fall on
        // the accelerometer keeps it believing that.
        let mut flying = Indi::new(&DEADCAT_7IN, &IndiTuning::BASE, 150.0, 1.0 / DT, 0.015);
        flying.start_airborne();
        let mut speed = x.speed;
        for _ in 0..8000 {
            let want = flying.step(&IndiInput { speed, specific_force: 0.0, ..x });
            for m in 0..4 {
                speed[m] += (want[m] - speed[m]) * DT / 0.015;
            }
        }
        assert!(flying.torque()[0] > 3.0 * c.torque()[0], "{:?}", flying.torque());
    }

    #[test]
    fn notices_take_off_and_landing_but_not_a_descent() {
        let mut c = Indi::new(&DEADCAT_7IN, &IndiTuning::BASE, 150.0, 1.0 / DT, 0.015);
        let mut run = |c: &mut Indi, x: IndiInput, s: f32| {
            for _ in 0..(s / DT) as usize {
                c.step(&x);
            }
            c.in_contact()
        };
        assert!(run(&mut c, resting(0.6, 0.0), 1.0), "idling on the ground");
        assert!(run(&mut c, resting(1.3, 0.0), 1.0), "thrust overstated, not moving yet");
        let rising = IndiInput { specific_force: 1.1 * GRAVITY, ..resting(1.1, 0.0) };
        assert!(!run(&mut c, rising, 0.2), "lifted off");
        // Throttle chopped in the air: nothing holds the aircraft up, so the
        // accelerometer reads well under 1 g.
        let falling = IndiInput { specific_force: 3.0, ..resting(0.3, 0.0) };
        assert!(!run(&mut c, falling, 2.0), "descending");
        assert!(run(&mut c, resting(0.3, 0.0), 0.5), "landed");
    }

    /// A rotor that falls short, or sensors that make the rotors work
    /// unevenly, must not leave the aircraft turning.
    #[test]
    fn a_weak_motor_leaves_no_rate_error() {
        let p = DEADCAT_7IN;
        let mut sim = QuadSim::new_hovering(p, 1000.0);
        let mut esc = EscTelemetry::new(TelemetryFault::NONE, 1);
        let mut inner = InnerLoop::new(&p, &tuning(), 1.0 / DT);
        inner.start_airborne();
        let (mut turned, mut late) = (0.0f32, 0.0f32);
        for k in 0..24_000 {
            let imu = sim.read_imu();
            let out = inner.step(&InnerInput {
                thrust: p.hover_throttle(),
                setpoint: Setpoint::Rate([0.0; 3]),
                attitude: [1.0, 0.0, 0.0, 0.0],
                gyro_dps: imu.gyro,
                erpm_period_us: esc.exchange(&p, &sim.rotor_speed),
                specific_force: 9.81,
                dt: DT,
            });
            let mut motors = out.motors;
            motors[2] *= 0.8;
            sim.step(&MotorForces { motors }, DT);
            turned += sim.state.yaw_rate * DT;
            if k > 20_000 {
                late = late.max(rates(&sim).iter().fold(0.0, |a, r| a.max(r.abs())));
            }
        }
        assert!(turned.abs() < 6.0 && late < 1.0, "turned {turned} deg, still {late} deg/s");
    }

    /// Take-off from a 4 degree slope, throttle rising over `ramp_s`, with
    /// the attitude loop asking to level. The ground holds the aircraft
    /// until real lift exceeds weight. Returns the largest tilt, deg, in the
    /// second after it leaves.
    fn take_off(thrust_error: f32, ramp_s: f32) -> f32 {
        let model = DEADCAT_7IN;
        let truth = Airframe { max_thrust: model.max_thrust * thrust_error, ..model };
        let mut sim = QuadSim::new(truth, crate::sim::QuadState::hovering(1000.0));
        sim.set_attitude_deg(4.0, 0.0, 0.0);
        let mut esc = EscTelemetry::new(TelemetryFault::NONE, 1);
        let mut inner = InnerLoop::new(&model, &tuning(), 1.0 / DT);
        let weight = truth.mass * GRAVITY;
        let (mut left_at, mut worst) = (None, 0.0f32);
        let steps = ((ramp_s * 2.0 + 1.5) / DT) as usize;
        for k in 0..steps {
            let t = k as f32 * DT;
            let imu = sim.read_imu();
            let flying = left_at.is_some();
            let sf = if flying {
                libm::sqrtf(imu.accel.iter().map(|a| a * a).sum())
            } else {
                GRAVITY
            };
            let out = inner.step(&InnerInput {
                thrust: (truth.hover_throttle() * t / ramp_s).min(1.15 * truth.hover_throttle()),
                setpoint: Setpoint::Rate([-6.0 * sim.state.roll, -6.0 * sim.state.pitch, 0.0]),
                attitude: [1.0, 0.0, 0.0, 0.0],
                gyro_dps: imu.gyro,
                erpm_period_us: esc.exchange(&truth, &sim.rotor_speed),
                specific_force: sf,
                dt: DT,
            });
            let held = (sim.state.clone(), sim.last_accel_world);
            sim.step(&MotorForces { motors: out.motors }, DT);
            let lift: f32 = sim.rotor_speed.iter().map(|s| s * s * truth.max_thrust / 4.0).sum();
            if left_at.is_none() {
                if lift > weight {
                    left_at = Some(t);
                } else {
                    (sim.state, sim.last_accel_world) = held;
                }
            } else if t < left_at.unwrap() + 1.0 {
                worst = worst.max(sim.state.roll.abs()).max(sim.state.pitch.abs());
            }
        }
        assert!(left_at.is_some(), "never left the ground");
        worst
    }

    #[test]
    fn takes_off_level_even_with_thrust_misjudged() {
        for error in [0.6, 0.7, 1.0, 1.2] {
            for ramp in [0.4, 1.5] {
                let worst = take_off(error, ramp);
                assert!(worst < 5.0, "thrust x{error}, {ramp} s: tilted {worst} deg");
            }
        }
    }
}
