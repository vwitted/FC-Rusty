//! Position control with feedforward: a smooth reference, and the flatness
//! map that turns it into an attitude, a turn rate and a throttle.
//!
//! `RefGen` turns a target that may jump into a path the aircraft can fly.
//! `FlatPosition` tracks that path. A quadrotor is differentially flat: the
//! acceleration of the path fixes where the thrust must point, and its jerk
//! fixes how fast that direction turns. Passing both down means feedback has
//! only the errors left to correct.
//!
//! Sun et al. 2022 (arXiv 2109.01365) eq. 14-22, without the snap term: INDI
//! follows a rate command in about 20 ms, much faster than these paths turn.
//!
//! World NED, body FRD, as conventions.rs. Altitudes in `Goal` are negated
//! down, like every other NED z.

#![allow(dead_code)]

use crate::airframe::{Airframe, GRAVITY};
use crate::control::force_observer::{ForceInput, ForceObserver};
use crate::control::traj_mpc::{self, AnyMpc, MpcStats, MpcTuning, TrajLqr};

type V3 = [f32; 3];

fn add(a: V3, b: V3) -> V3 {
    core::array::from_fn(|i| a[i] + b[i])
}
fn sub(a: V3, b: V3) -> V3 {
    core::array::from_fn(|i| a[i] - b[i])
}
fn scale(a: V3, k: f32) -> V3 {
    a.map(|v| v * k)
}
fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm_h(a: V3) -> f32 {
    libm::sqrtf(a[0] * a[0] + a[1] * a[1])
}
/// Shorten the horizontal part to `h`, and clamp the vertical to ±`z`.
fn limit(a: V3, h: f32, z: f32) -> V3 {
    let n = norm_h(a);
    let k = if n > h { h / n } else { 1.0 };
    [a[0] * k, a[1] * k, a[2].clamp(-z, z)]
}

// ---- Reference ----

/// A point on a path. NED: m, m/s, m/s², m/s³.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PosRef {
    pub p: V3,
    pub v: V3,
    pub a: V3,
    pub jerk: V3,
}

impl PosRef {
    pub const ORIGIN: PosRef = PosRef { p: [0.0; 3], v: [0.0; 3], a: [0.0; 3], jerk: [0.0; 3] };
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RefLimits {
    /// Horizontal and vertical speed, m/s.
    pub speed: [f32; 2],
    /// Horizontal and vertical acceleration, m/s².
    pub accel: [f32; 2],
    /// Horizontal and vertical jerk, m/s³. Horizontal jerk over g is the
    /// rate the aircraft must tilt at, rad/s.
    pub jerk: [f32; 2],
}

/// Moves a reference to a target within limits. The target may jump; the
/// path's acceleration does not, nor does its jerk.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RefGen {
    pub limits: RefLimits,
}

impl RefGen {
    /// Loop gains from position to jerk, 1/s. Each about 2.5 times the last,
    /// so the path settles without overshoot.
    const K: [f32; 4] = [1.2, 3.0, 8.0, 20.0];
    /// Share of the acceleration limit that braking is planned with. The
    /// rest covers the lag of the stages below.
    const BRAKE: f32 = 0.6;

    /// Speed to approach at from `d` metres: in proportion when close, and
    /// no faster than can be braked from when far.
    fn approach(d: f32, accel: f32) -> f32 {
        let k = Self::K[0];
        let a = Self::BRAKE * accel;
        let near = a / (k * k);
        if d <= near { k * d } else { libm::sqrtf(2.0 * a * (d - 0.5 * near)) }
    }

    pub fn step(&self, r: &mut PosRef, target: V3, dt: f32) {
        let l = &self.limits;
        let e = sub(target, r.p);
        let d = norm_h(e);
        let kh = if d > 1e-6 { Self::approach(d, l.accel[0]).min(l.speed[0]) / d } else { 0.0 };
        let vz = Self::approach(libm::fabsf(e[2]), l.accel[1]).min(l.speed[1]);
        let v = [e[0] * kh, e[1] * kh, libm::copysignf(vz, e[2])];
        let a = limit(scale(sub(v, r.v), Self::K[1]), l.accel[0], l.accel[1]);
        let j = limit(scale(sub(a, r.a), Self::K[2]), l.jerk[0], l.jerk[1]);
        r.jerk = add(r.jerk, scale(sub(j, r.jerk), (Self::K[3] * dt).min(1.0)));
        r.a = add(r.a, scale(r.jerk, dt));
        r.v = add(r.v, scale(r.a, dt));
        r.p = add(r.p, scale(r.v, dt));
    }
}

// ---- Tracking ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatTuning {
    pub limits: RefLimits,
    /// Position error to acceleration, 1/s²: horizontal, vertical.
    pub kp: [f32; 2],
    /// Velocity error to acceleration, 1/s.
    pub kd: [f32; 2],
    /// Integral of altitude error, 1/s³. Finds the throttle error left by a
    /// wrong mass or `max_thrust`, and by a falling battery.
    pub ki_z: f32,
    /// Smoothing of the force observer, s. 0 turns it off.
    pub observer_tau_s: f32,
    /// For `Law::Mpc` and `Law::Lqr`, in place of `kp` and `kd`.
    pub mpc: MpcTuning,
}

impl FlatTuning {
    pub const BASE: FlatTuning = FlatTuning {
        limits: RefLimits { speed: [10.0, 3.0], accel: [4.0, 3.0], jerk: [15.0, 15.0] },
        kp: [1.0, 3.0],
        kd: [1.8, 3.0],
        ki_z: 1.0,
        observer_tau_s: 0.2,
        mpc: MpcTuning::BASE,
    };
}

/// Where to go.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Goal {
    /// Fly to this point and stay. NED, m.
    Point(V3),
    /// Follow this path.
    Path(PathAt),
}

/// A path, and how far along it we are.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathAt {
    pub path: Path,
    /// Time on the path now, s, and its altitude, m up.
    pub t: f32,
    pub altitude: f32,
}

impl PathAt {
    /// Where the path is `s` seconds from now.
    pub fn ahead(&self, s: f32) -> PosRef {
        self.path.at(self.t + s, self.altitude)
    }
}

/// How position errors become acceleration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Law {
    /// Proportional and derivative about the reference.
    Feedback,
    /// The gain of `traj_mpc`'s problem, without its limits or preview.
    Lqr,
    /// `traj_mpc`.
    Mpc,
}

enum Planner {
    Feedback,
    Lqr(TrajLqr),
    Mpc {
        mpc: AnyMpc,
        /// Outer ticks since the last solve, and ticks per solve.
        since: u32,
        every: u32,
        /// Ticks left before another solve is tried.
        rest: u32,
    },
}

/// The aircraft now. NED; angles in rad, 3-2-1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion {
    pub p: V3,
    pub v: V3,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatOutput {
    /// Attitude in 3-2-1 angles about the heading asked for, rad.
    pub roll_rad: f32,
    pub pitch_rad: f32,
    /// Rate at which the thrust direction turns along the path: an angular
    /// velocity in world axes, rad/s.
    pub swing: V3,
    pub throttle: f32,
}

/// Body z axis in the world.
fn body_down(roll: f32, pitch: f32, yaw: f32) -> V3 {
    let (sr, cr) = libm::sincosf(roll);
    let (sp, cp) = libm::sincosf(pitch);
    let (sy, cy) = libm::sincosf(yaw);
    [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr]
}

pub struct FlatPosition {
    tuning: FlatTuning,
    model: Airframe,
    reference: PosRef,
    integral_z: f32,
    forces: ForceObserver,
    /// Ran on the previous tick, and on this one. After a gap the reference
    /// starts again from where the aircraft is.
    ran: [bool; 2],
    planner: Planner,
    /// Specific force last asked for along the body axis, m/s².
    lift: f32,
}

impl FlatPosition {
    /// Bounds on the integral term, m/s² of vertical acceleration in hover.
    /// Covers thrust a third below the airframe's figure.
    const INTEGRAL_MAX: f32 = 6.0;
    /// Throttle range, as `AltitudeController`.
    const THROTTLE: [f32; 2] = [0.1, 0.9];
    /// Least upward specific force, m/s². Keeps the thrust direction defined
    /// in a fast descent.
    const MIN_LIFT: f32 = 0.3 * GRAVITY;

    /// Longest time a solve may take, s, of the 10 ms an outer tick has.
    const SOLVE_MAX_S: f32 = 0.005;
    /// Ticks without the MPC after one that took longer.
    const REST: u32 = 100;

    /// `dt`: the period `step` will be called at, s. Costs or lags the MPC
    /// cannot be built from leave the feedback law in its place.
    pub fn new(model: &Airframe, tuning: FlatTuning, law: Law, dt: f32) -> Self {
        let planner = match law {
            Law::Feedback => None,
            Law::Lqr => TrajLqr::new(&tuning.mpc, dt).map(Planner::Lqr),
            Law::Mpc => AnyMpc::new(&tuning.mpc, dt).map(|mpc| Planner::Mpc {
                mpc,
                since: 0,
                every: (libm::roundf(tuning.mpc.dt_s / dt) as u32).max(1),
                rest: 0,
            }),
        };
        Self {
            planner: planner.unwrap_or(Planner::Feedback),
            lift: GRAVITY,
            tuning,
            model: *model,
            reference: PosRef::ORIGIN,
            integral_z: 0.0,
            forces: ForceObserver::new(tuning.observer_tau_s),
            ran: [false; 2],
        }
    }

    /// Call once per outer tick, whether or not `step` will run.
    pub fn begin_tick(&mut self) {
        self.ran = [self.ran[1], false];
    }

    /// Disarmed.
    pub fn reset(&mut self) {
        self.integral_z = 0.0;
        self.forces.reset();
        self.ran = [false; 2];
    }

    /// What the MPC has done, if there is one.
    pub fn mpc_stats(&self) -> Option<MpcStats> {
        match &self.planner {
            Planner::Mpc { mpc, .. } => Some(mpc.stats()),
            _ => None,
        }
    }

    /// Time the last `step` took, s. Too long, and the feedback law flies
    /// for the next second: a late command is worse than a simple one.
    pub fn step_took(&mut self, s: f32) {
        if let Planner::Mpc { rest, .. } = &mut self.planner {
            if s > Self::SOLVE_MAX_S {
                *rest = Self::REST;
            }
        }
    }

    /// The reference as it will be at `k` half steps of the MPC from now.
    /// Called with `k` rising.
    fn preview(goal: Goal, limits: RefLimits, now: PosRef, half_s: f32) -> impl FnMut(usize) -> PosRef {
        // As fine as the reference is made in flight.
        const FINE: f32 = 0.0125;
        let sub_steps = libm::ceilf(half_s / FINE).max(1.0) as usize;
        let (mut r, mut at) = (now, 0);
        move |k| match goal {
            Goal::Path(p) => p.ahead(k as f32 * half_s),
            Goal::Point(target) => {
                while at < k {
                    for _ in 0..sub_steps {
                        RefGen { limits }.step(&mut r, target, half_s / sub_steps as f32);
                    }
                    at += 1;
                }
                r
            }
        }
    }

    /// Acceleration to command, and whether the reference's own turn rate
    /// goes with it. The MPC and the LQR command ahead of the lag instead.
    fn plan(&mut self, goal: Goal, m: &Motion, max_tilt: f32, fresh: bool) -> (V3, bool) {
        let t = self.tuning;
        let r = self.reference;
        let push = self.forces.push();
        // The acceleration it has: thrust along the body axis, gravity, and
        // the push.
        let z = body_down(m.roll, m.pitch, m.yaw);
        let a_now: V3 =
            core::array::from_fn(|i| push[i] - z[i] * self.lift + if i == 2 { GRAVITY } else { 0.0 });
        let x = traj_mpc::state(m.p, m.v, a_now);
        match &mut self.planner {
            Planner::Feedback => {}
            Planner::Lqr(l) => return (l.command(&x, &r), false),
            Planner::Mpc { mpc, since, every, rest } => {
                if *rest > 0 {
                    *rest -= 1;
                    *since = 0;
                } else {
                    let mut good = true;
                    if fresh {
                        mpc.reset();
                        *since = 0;
                    }
                    if *since == 0 {
                        let limits = traj_mpc::Limits {
                            push,
                            max_tilt,
                            lift: [Self::MIN_LIFT, self.model.max_thrust / self.model.mass * 0.8],
                        };
                        let ahead = Self::preview(goal, t.limits, r, 0.5 * t.mpc.dt_s);
                        good = mpc.solve(x, &limits, ahead);
                    }
                    if good {
                        *since = (*since + 1) % *every;
                        return (mpc.command(&x), false);
                    }
                }
            }
        }
        let (ep, ev) = (sub(r.p, m.p), sub(r.v, m.v));
        let gain = |i: usize| if i == 2 { 1 } else { 0 };
        (core::array::from_fn(|i| r.a[i] + t.kp[gain(i)] * ep[i] + t.kd[gain(i)] * ev[i]), true)
    }

    /// Call every outer tick, in every mode, so that the estimate is ready
    /// when a position mode begins.
    pub fn observe(&mut self, x: &ForceInput) {
        self.forces.update(&self.model, x);
    }

    pub fn forces(&self) -> &ForceObserver {
        &self.forces
    }

    pub fn reference(&self) -> &PosRef {
        &self.reference
    }

    /// Start the path from the aircraft's own motion, so that taking over
    /// asks for the attitude it already has.
    fn seed(&mut self, m: &Motion) {
        let z = body_down(m.roll, m.pitch, m.yaw);
        let lean = if z[2] > 0.5 { GRAVITY / z[2] } else { 0.0 };
        let l = self.tuning.limits;
        let push = self.forces.push();
        self.reference = PosRef {
            p: m.p,
            v: m.v,
            a: limit([push[0] - z[0] * lean, push[1] - z[1] * lean, 0.0], l.accel[0], l.accel[1]),
            jerk: [0.0; 3],
        };
    }

    /// `yaw_target`: the heading the attitude will be built on, rad.
    /// `max_tilt`: rad.
    pub fn step(&mut self, goal: Goal, m: &Motion, yaw_target: f32, max_tilt: f32, dt: f32) -> FlatOutput {
        let t = self.tuning;
        match goal {
            Goal::Path(p) => self.reference = p.ahead(0.0),
            Goal::Point(target) => {
                if !self.ran[0] {
                    self.seed(m);
                }
                RefGen { limits: t.limits }.step(&mut self.reference, target, dt);
                // Blown away faster than it can fly back, the aircraft must
                // not have to chase a reference that went on without it. The
                // reach still allows the whole tilt limit to be used.
                let reach = GRAVITY * libm::tanf(max_tilt) / t.kp[0];
                let lead = limit(sub(self.reference.p, m.p), reach, f32::MAX);
                self.reference.p[0] = m.p[0] + lead[0];
                self.reference.p[1] = m.p[1] + lead[1];
            }
        }
        let fresh = !self.ran[0];
        self.ran[1] = true;

        let r = self.reference;
        let ep = sub(r.p, m.p);
        let (a, with_swing) = self.plan(goal, m, max_tilt, fresh);

        // Specific force: what the rotors must supply once the wind has done
        // its part. Height comes first, so a tilt limit shortens the
        // horizontal part.
        let a = sub(a, self.forces.push());
        let fz = (a[2] - GRAVITY).min(-Self::MIN_LIFT);
        let most = -fz * libm::tanf(max_tilt);
        let limited = norm_h(a) > most;
        let f = limit([a[0], a[1], fz], most, f32::MAX);
        let size = libm::sqrtf(dot(f, f));
        let up = scale(f, 1.0 / size);

        // Thrust acts along the body axis as it is now, not as it will be.
        let along = -dot(f, body_down(m.roll, m.pitch, m.yaw));
        // The integral scales the thrust and leaves its direction alone: what
        // it corrects is a wrong mass or `max_thrust`, which spoils every axis
        // in the same proportion.
        self.lift = along.max(0.0);
        let force = self.model.mass * self.lift * (1.0 - self.integral_z / GRAVITY)
            / self.forces.thrust_ratio();
        let throttle = self.model.throttle_for_thrust(force);
        let out = throttle.clamp(Self::THROTTLE[0], Self::THROTTLE[1]);

        // Integrate only while the throttle can act on it.
        let push = t.ki_z * ep[2] * dt;
        if (throttle < Self::THROTTLE[1] || push > 0.0) && (throttle > Self::THROTTLE[0] || push < 0.0) {
            self.integral_z = (self.integral_z + push).clamp(-Self::INTEGRAL_MAX, Self::INTEGRAL_MAX);
        }

        // up × d(up)/dt. The part of the jerk along `up` changes only the
        // size of the thrust and drops out of the product.
        let swing = if limited || !with_swing { [0.0; 3] } else { scale(cross(up, r.jerk), 1.0 / size) };

        // Angles about the target heading.
        let (sy, cy) = libm::sincosf(yaw_target);
        let fwd = cy * up[0] + sy * up[1];
        let right = -sy * up[0] + cy * up[1];
        FlatOutput {
            roll_rad: libm::asinf(right.clamp(-1.0, 1.0)),
            pitch_rad: -libm::atan2f(fwd, -up[2]),
            swing,
            throttle: out,
        }
    }
}

// ---- Paths ----

/// Closed level paths for the sim and for tests. Both start at rest at the
/// origin and reach their speed in `Path::RAMP_S`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Path {
    /// `radius` m at `speed` m/s, clockwise from above, centred south of
    /// the start.
    Circle { radius: f32, speed: f32 },
    /// Twice as long as wide; `size` m from the middle to an end, `speed`
    /// m/s at the middle.
    Figure8 { size: f32, speed: f32 },
    /// The same reference at all times.
    #[cfg(test)]
    Fixed(PosRef),
}

impl Path {
    pub const RAMP_S: f32 = 4.0;

    /// At time `t`, s, and altitude `alt`, m.
    pub fn at(&self, t: f32, alt: f32) -> PosRef {
        #[cfg(test)]
        if let Path::Fixed(r) = *self {
            return r;
        }
        let w = match *self {
            Path::Circle { radius, speed } => speed / radius,
            // Speed at the crossing is size·w·√2.
            Path::Figure8 { size, speed } => speed / (size * core::f32::consts::SQRT_2),
            #[cfg(test)]
            Path::Fixed(_) => 0.0,
        };
        // Phase and its derivatives. The rate rises as 10u³ - 15u⁴ + 6u⁵.
        let u = (t / Self::RAMP_S).clamp(0.0, 1.0);
        let ramp = Self::RAMP_S;
        let (u2, u3) = (u * u, u * u * u);
        let phase = [
            w * (ramp * u2 * u2 * (2.5 - 3.0 * u + u2) + (t - ramp).max(0.0)),
            w * u3 * (10.0 - 15.0 * u + 6.0 * u2),
            w * 30.0 * u2 * (1.0 - 2.0 * u + u2) / ramp,
            w * 60.0 * u * (1.0 - 3.0 * u + 2.0 * u2) / (ramp * ramp),
        ];
        // amp·sin(k·phase + shift) and its time derivatives.
        let axis = |amp: f32, k: f32, shift: f32| {
            let (s, c) = libm::sincosf(k * phase[0] + shift);
            let [d1, d2, d3] = [k * phase[1], k * phase[2], k * phase[3]];
            [
                amp * s,
                amp * c * d1,
                amp * (c * d2 - s * d1 * d1),
                amp * (c * (d3 - d1 * d1 * d1) - 3.0 * s * d1 * d2),
            ]
        };
        let (n, e) = match *self {
            Path::Circle { radius, .. } => {
                let mut n = axis(radius, 1.0, core::f32::consts::FRAC_PI_2);
                n[0] -= radius;
                (n, axis(radius, 1.0, 0.0))
            }
            // Gerono: (sin, sin·cos).
            Path::Figure8 { size, .. } => (axis(size, 1.0, 0.0), axis(0.5 * size, 2.0, 0.0)),
            #[cfg(test)]
            Path::Fixed(_) => ([0.0; 4], [0.0; 4]),
        };
        PosRef {
            p: [n[0], e[0], -alt],
            v: [n[1], e[1], 0.0],
            a: [n[2], e[2], 0.0],
            jerk: [n[3], e[3], 0.0],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::DEADCAT_7IN;

    const DT: f32 = 0.01;
    const D2R: f32 = core::f32::consts::PI / 180.0;
    const TILT: f32 = 45.0 * D2R;
    const T: FlatTuning = FlatTuning::BASE;

    fn still(p: V3) -> Motion {
        Motion { p, v: [0.0; 3], roll: 0.0, pitch: 0.0, yaw: 0.0 }
    }

    fn flat() -> FlatPosition {
        FlatPosition::new(&DEADCAT_7IN, T, Law::Feedback, DT)
    }

    fn fixed(r: PosRef) -> Goal {
        Goal::Path(PathAt { path: Path::Fixed(r), t: 0.0, altitude: 0.0 })
    }

    fn size(a: V3) -> f32 {
        libm::sqrtf(dot(a, a))
    }

    #[test]
    fn the_path_reaches_its_target_within_limits_and_without_overshoot() {
        let l = T.limits;
        for target in [[0.5, 0.0, 0.0], [100.0, 0.0, 0.0], [20.0, -30.0, -50.0], [0.0, 3.0, 8.0]] {
            let mut r = PosRef::ORIGIN;
            let path = RefGen { limits: l };
            for _ in 0..6000 {
                path.step(&mut r, target, DT);
                assert!(norm_h(r.v) < 1.02 * l.speed[0] && r.v[2].abs() < 1.02 * l.speed[1], "{target:?} {r:?}");
                assert!(norm_h(r.a) < 1.1 * l.accel[0] && r.a[2].abs() < 1.1 * l.accel[1], "{target:?} {r:?}");
                assert!(norm_h(r.jerk) < 1.01 * l.jerk[0], "{target:?} {r:?}");
                let past = (0..3).map(|i| (r.p[i] - target[i]) * target[i].signum()).fold(0.0, f32::max);
                assert!(past < 0.05, "{target:?}: {past} m past");
            }
            assert!(size(sub(r.p, target)) < 0.02, "{target:?} {r:?}");
        }
    }

    /// Feedforward is only right if each derivative is one.
    #[test]
    fn paths_are_consistent_with_their_derivatives() {
        let h = 0.01;
        for path in [Path::Circle { radius: 10.0, speed: 6.0 }, Path::Figure8 { size: 15.0, speed: 8.0 }] {
            for k in 0..200 {
                let t = k as f32 * 0.1;
                let (a, b, c) = (path.at(t - h, 5.0), path.at(t, 5.0), path.at(t + h, 5.0));
                let slope = |x: V3, y: V3| scale(sub(y, x), 0.5 / h);
                assert!(size(sub(slope(a.p, c.p), b.v)) < 0.02, "{path:?} v at {t}");
                assert!(size(sub(slope(a.v, c.v), b.a)) < 0.02, "{path:?} a at {t}");
                assert!(size(sub(slope(a.a, c.a), b.jerk)) < 0.02, "{path:?} jerk at {t}");
            }
        }
    }

    /// Signs, against conventions.rs: nose down to go north, right wing down
    /// to go east, and heading must not change where it goes.
    #[test]
    fn leans_towards_the_goal() {
        let go = |a: V3, yaw: f32| {
            let r = PosRef { a, ..PosRef::ORIGIN };
            let m = Motion { yaw, ..still([0.0; 3]) };
            flat().step(fixed(r), &m, yaw, TILT, DT)
        };
        let north = go([2.0, 0.0, 0.0], 0.0);
        assert!(north.pitch_rad < -0.1 && north.roll_rad.abs() < 1e-5, "{north:?}");
        let east = go([0.0, 2.0, 0.0], 0.0);
        assert!(east.roll_rad > 0.1 && east.pitch_rad.abs() < 1e-5, "{east:?}");
        for yaw in [0.0, 1.0, 2.5, -2.0] {
            let o = go([2.0, -3.0, 0.0], yaw);
            let up = scale(body_down(o.roll_rad, o.pitch_rad, yaw), -1.0);
            let want = [2.0, -3.0, -GRAVITY];
            let want = scale(want, 1.0 / size(want));
            assert!(size(sub(up, want)) < 1e-3, "yaw {yaw}: {up:?} {want:?}");
        }
    }

    #[test]
    fn level_hover_asks_for_hover_throttle() {
        let o = flat().step(Goal::Point([0.0; 3]), &still([0.0; 3]), 0.0, TILT, DT);
        assert!((o.throttle - DEADCAT_7IN.hover_throttle()).abs() < 1e-3, "{o:?}");
        assert!(o.roll_rad.abs() < 1e-5 && o.pitch_rad.abs() < 1e-5, "{o:?}");
    }

    /// The turn rate passed down is the rate the attitude target turns at.
    #[test]
    fn swing_is_the_rate_of_the_attitude_it_goes_with() {
        let path = Path::Figure8 { size: 10.0, speed: 7.0 };
        let at = |t: f32| {
            let r = path.at(t, 5.0);
            let m = Motion { p: r.p, v: r.v, ..still([0.0; 3]) };
            let o = flat().step(fixed(r), &m, 0.0, TILT, DT);
            (scale(body_down(o.roll_rad, o.pitch_rad, 0.0), -1.0), o.swing)
        };
        let h = 0.01;
        for k in 1..80 {
            let t = k as f32 * 0.1;
            let (a, (up, swing), b) = (at(t - h).0, at(t), at(t + h).0);
            let want = cross(up, scale(sub(b, a), 0.5 / h));
            assert!(size(sub(swing, want)) < 0.02, "{t}: {swing:?} {want:?}");
        }
    }

    /// A jump of the target must not jump the attitude. The PD goes straight
    /// to its tilt limit.
    #[test]
    fn a_jump_of_the_target_does_not_jump_the_attitude() {
        let mut c = flat();
        let m = still([0.0; 3]);
        let mut last = [0.0f32; 2];
        for k in 0..100 {
            let target = if k < 10 { [0.0; 3] } else { [80.0, -40.0, 0.0] };
            c.begin_tick();
            let o = c.step(Goal::Point(target), &m, 0.0, TILT, DT);
            let now = [o.roll_rad, o.pitch_rad];
            assert!((0..2).all(|i| (now[i] - last[i]).abs() < 2.0 * D2R), "tick {k}: {last:?} -> {now:?}");
            last = now;
        }
        assert!(last[1] < -5.0 * D2R, "{last:?}");
    }

    /// Taking over while banked and moving, and again after a gap.
    #[test]
    fn takes_over_at_the_attitude_it_finds() {
        let m = Motion { p: [50.0, 20.0, -30.0], v: [4.0, 1.0, 0.0], roll: 12.0 * D2R, pitch: -8.0 * D2R, yaw: 1.0 };
        let mut c = flat();
        for _ in 0..2 {
            c.begin_tick();
            let o = c.step(Goal::Point(m.p), &m, m.yaw, TILT, DT);
            assert!((o.roll_rad - m.roll).abs() < 2.0 * D2R && (o.pitch_rad - m.pitch).abs() < 2.0 * D2R, "{o:?}");
            for _ in 0..3 {
                c.begin_tick();
            }
        }
    }

    #[test]
    fn respects_the_tilt_limit_and_keeps_height_first() {
        let r = PosRef { a: [30.0, 0.0, 0.0], ..PosRef::ORIGIN };
        let o = flat().step(fixed(r), &still([0.0; 3]), 0.0, 20.0 * D2R, DT);
        assert!((o.pitch_rad + 20.0 * D2R).abs() < 1e-3, "{o:?}");
        // Falling faster than gravity has no thrust direction.
        let r = PosRef { a: [1.0, 0.0, 30.0], ..PosRef::ORIGIN };
        let o = flat().step(fixed(r), &still([0.0; 3]), 0.0, TILT, DT);
        assert!(o.pitch_rad.is_finite() && o.pitch_rad.abs() < 20.0 * D2R && o.throttle >= 0.1, "{o:?}");
    }

    /// Held back by wind, the reference waits within reach.
    #[test]
    fn the_reference_does_not_run_away() {
        let mut c = flat();
        for _ in 0..2000 {
            c.begin_tick();
            c.step(Goal::Point([500.0, 0.0, 0.0]), &still([0.0; 3]), 0.0, TILT, DT);
        }
        assert!(c.reference().p[0] <= GRAVITY / T.kp[0] + 0.01, "{:?}", c.reference());
    }

    use crate::airframes::deadcat_7in::{TUNING_INDI_FLAT, TUNING_INDI_LQR, TUNING_INDI_TILT};
    use crate::control::modes::{capture_targets, note_mode_change, EntryState, FlightMode, NavEvent, NavInputs, PosEstimate};
    use crate::control::stack::{InnerInput, InnerLoop, OuterLoop, PositionKind, Stack, Tuning};
    use crate::sim::{MotorForces, QuadSim};

    struct Flight {
        disarmed_at: Option<f32>,
        event: Option<NavEvent>,
        touchdown_speed: f32,
        max_tilt_deg: f32,
        max_speed: f32,
        end: V3,
        /// Largest change of the attitude target in one tick, deg.
        max_step_deg: f32,
    }

    /// Fly the firmware's mode logic from `start`, NED, on true state, with
    /// true thrust `thrust` times the figure the controllers hold. Halfway
    /// through, mass is multiplied by `load`.
    fn fly(t: &Tuning, mode: FlightMode, start: V3, wind: f32, thrust: f32, range: bool, load: f32, total_s: f32) -> Flight {
        let model = DEADCAT_7IN;
        let truth = Airframe { max_thrust: model.max_thrust * thrust, ..model };
        let dt = 1.0 / 8000.0;
        let mut sim = QuadSim::new_hovering(truth, -start[2]);
        [sim.state.x, sim.state.y] = [start[0], start[1]];
        sim.wind_ned = [wind, 0.0, 0.0];
        let mut outer = OuterLoop::new(&model, t, DT);
        let mut inner = InnerLoop::new(&model, t, 1.0 / dt);
        inner.start_airborne();
        let mut entry = EntryState::new();
        let mut f = Flight {
            disarmed_at: None,
            event: None,
            touchdown_speed: 0.0,
            max_tilt_deg: 0.0,
            max_speed: 0.0,
            end: start,
            max_step_deg: 0.0,
        };
        let mut setpoint = crate::control::stack::Setpoint::Rate([0.0; 3]);
        let mut last: Option<[f32; 2]> = None;
        for k in 0..(total_s / dt) as usize {
            if k == (0.5 * total_s / dt) as usize {
                sim.airframe.mass *= load;
            }
            let s = &sim.state;
            if k % 80 == 0 {
                let est = PosEstimate {
                    position_ned: [s.x, s.y, s.z],
                    velocity_ned: [s.vx, s.vy, s.vz],
                    altitude_up: -s.z,
                    vz_up: -s.vz,
                    altitude_ready: true,
                    home_latched: true,
                    gps_fresh: true,
                    hagl_m: -s.z,
                    hagl_sigma_m: 0.05,
                    hagl_fresh: range,
                    ..PosEstimate::default()
                };
                note_mode_change(mode, &mut entry);
                capture_targets(mode, Some(est), true, &mut entry, &mut outer.nav);
                let angles = [s.roll, s.pitch, s.yaw].map(|a| a * D2R);
                outer.observe(&ForceInput {
                    accel: sim.read_imu().accel,
                    invalid: false,
                    attitude: s.q,
                    thrust_fraction: inner.thrust_fraction(),
                    altitude_up: -s.z,
                    dt: DT,
                });
                let hover_throttle = outer.hover_throttle();
                let out = outer.navigate(&NavInputs {
                    mode,
                    roll_input: 0.0,
                    pitch_input: 0.0,
                    yaw_input: 0.0,
                    throttle_raw: 0.5,
                    max_angle_deg: 30.0,
                    yaw_rad: angles[2],
                    roll_rad: angles[0],
                    pitch_rad: angles[1],
                    pos_est: Some(est),
                    dt: DT,
                    hover_throttle,
                    gps_accel_fresh: true,
                });
                f.event = out.event.or(f.event);
                let now = [out.desired_roll_rad / D2R, out.desired_pitch_rad / D2R];
                if let Some(l) = last {
                    f.max_step_deg = f.max_step_deg.max((now[0] - l[0]).abs()).max((now[1] - l[1]).abs());
                }
                last = Some(now);
                setpoint = outer.attitude.solve(angles, [0.0; 3]).setpoint;
                if out.disarm {
                    f.disarmed_at = Some(k as f32 * dt);
                    f.end = [s.x, s.y, s.z];
                    return f;
                }
            }
            f.max_tilt_deg = f.max_tilt_deg.max(s.roll.abs()).max(s.pitch.abs());
            f.max_speed = f.max_speed.max(libm::hypotf(s.vx, s.vy));
            if s.z < -0.02 {
                f.touchdown_speed = s.vz;
            }
            let (attitude, period) = (s.q, sim.rotor_speed.map(|v| {
                Some(2.0e6 * core::f32::consts::PI / (v.max(0.02) * model.max_speed * model.pole_pairs as f32))
            }));
            let imu = sim.read_imu();
            let cmd = inner.step(&InnerInput {
                thrust: outer.thrust(),
                setpoint,
                attitude,
                gyro_dps: imu.gyro,
                erpm_period_us: period,
                specific_force: size(imu.accel),
                dt,
            });
            sim.step(&MotorForces { motors: cmd.motors }, dt);
        }
        f.end = [sim.state.x, sim.state.y, sim.state.z];
        f
    }

    /// Whole flights through the firmware's own mode logic.
    #[test]
    fn lands_and_comes_home() {
        for (mode, start, wind, total, done) in [
            (FlightMode::Land, [5.0, 3.0, -8.0], 4.0, 40.0, NavEvent::LandComplete),
            (FlightMode::GpsHome, [60.0, -40.0, -45.0], 4.0, 190.0, NavEvent::AutoLandComplete),
        ] {
            for thrust in [1.0, 0.7] {
                for (law, range) in [("feedback", true), ("feedback", false), ("lqr", true), ("lqr", false)] {
                    let t = if law == "lqr" { &TUNING_INDI_LQR } else { &TUNING_INDI_FLAT };
                    let f = fly(t, mode, start, wind, thrust, range, 1.0, total);
                    let at = format!(
                        "{law} {mode:?} thrust x{thrust} range {range}: done {:?} {:?}, touch {:.2} m/s, tilt {:.1}, speed {:.1}, step {:.2}, end {:?}",
                        f.disarmed_at, f.event, f.touchdown_speed, f.max_tilt_deg, f.max_speed, f.max_step_deg, f.end
                    );
                    assert!(f.disarmed_at.is_some() && f.event == Some(done), "{at}");
                    assert!(f.touchdown_speed < 0.9 && f.max_tilt_deg < 40.0 && f.max_speed < 12.0, "{at}");
                    let goal = if mode == FlightMode::Land { [start[0], start[1]] } else { [0.0; 2] };
                    assert!(libm::hypotf(f.end[0] - goal[0], f.end[1] - goal[1]) < 1.0, "{at}");
                }
            }
        }
    }

    /// The return home begins without the PD's lurch to its tilt limit.
    #[test]
    fn a_return_starts_gently() {
        let start = [60.0, -40.0, -45.0];
        let go = |t| fly(t, FlightMode::GpsHome, start, 0.0, 1.0, true, 1.0, 8.0);
        for t in [&TUNING_INDI_FLAT, &TUNING_INDI_LQR] {
            let f = go(t);
            assert!(f.max_step_deg < 2.0 && f.max_tilt_deg < 30.0, "{} {}", f.max_step_deg, f.max_tilt_deg);
        }
        let pd = go(&TUNING_INDI_TILT);
        assert!(pd.max_tilt_deg > 40.0, "{}", pd.max_tilt_deg);
    }

    /// Steady wind leaves no offset, which the PD and the feedback alone do.
    #[test]
    fn holds_its_place_in_wind() {
        let start = [5.0, -3.0, -10.0];
        let off = |t: &Tuning| {
            let f = fly(t, FlightMode::PosHold, start, 12.0, 1.0, false, 1.0, 14.0);
            size(sub(f.end, start))
        };
        let blind = Tuning { flat: FlatTuning { observer_tau_s: 0.0, ..T }, ..TUNING_INDI_FLAT };
        let (with, without) = (off(&TUNING_INDI_FLAT), off(&blind));
        assert!(with < 0.15 && without > 0.8, "with {with} m, without {without} m");
    }

    /// 30 % more mass all at once: back within 0.3 m after 2 s.
    #[test]
    fn carries_a_sudden_load() {
        let start = [0.0, 0.0, -10.0];
        for t in [&TUNING_INDI_FLAT, &TUNING_INDI_LQR] {
            let f = fly(t, FlightMode::PosHold, start, 0.0, 1.0, false, 1.3, 4.0);
            assert!((f.end[2] - start[2]).abs() < 0.3, "{:?}", f.end);
        }
    }

    fn with(position: PositionKind) -> Tuning {
        Tuning { stack: Stack { position, ..TUNING_INDI_FLAT.stack }, ..TUNING_INDI_FLAT }
    }

    /// Every law in the slot holds in wind without an offset, and brings the
    /// aircraft home and down through the firmware's mode logic.
    #[test]
    fn the_planned_laws_fly_the_same_missions() {
        for kind in [PositionKind::Lqr, PositionKind::Mpc] {
            let t = with(kind);
            let start = [5.0, -3.0, -10.0];
            let f = fly(&t, FlightMode::PosHold, start, 12.0, 1.0, false, 1.0, 14.0);
            assert!(size(sub(f.end, start)) < 0.15, "{kind:?} in wind: {:?}", f.end);
            for thrust in [1.0, 0.7] {
                let f = fly(&t, FlightMode::GpsHome, [30.0, -20.0, -12.0], 4.0, thrust, true, 1.0, 150.0);
                assert!(
                    f.event == Some(NavEvent::AutoLandComplete)
                        && f.touchdown_speed < 0.9
                        && f.max_tilt_deg < 40.0
                        && f.max_speed < 12.0
                        && libm::hypotf(f.end[0], f.end[1]) < 1.0,
                    "{kind:?} thrust x{thrust}: {:?}, touch {:.2} m/s, tilt {:.1}, speed {:.1}, end {:?}",
                    f.event, f.touchdown_speed, f.max_tilt_deg, f.max_speed, f.end
                );
            }
        }
    }

    /// Mean delay of a step in acceleration, s: the area between command and
    /// response over the size of the step. For a first-order lag, its time
    /// constant. Steps of `tilt` rad or of `lift` times hover thrust.
    fn lag(tilt: f32, lift: f32) -> f32 {
        let model = DEADCAT_7IN;
        let dt = 1.0 / 8000.0;
        let mut sim = QuadSim::new_hovering(model, 100.0);
        let mut inner = InnerLoop::new(&model, &TUNING_INDI_LQR, 1.0 / dt);
        inner.start_airborne();
        let hover = model.mass * GRAVITY;
        let (mut area, mut v0) = (0.0, [0.0; 3]);
        // A second to settle, then the step.
        for k in 0..16_000 {
            let on = k >= 8000;
            let force = hover * if on { lift } else { 1.0 };
            let roll = if on { tilt } else { 0.0 };
            let s = &sim.state;
            if k == 8000 {
                v0 = [s.vx, s.vy, s.vz];
            }
            let imu = sim.read_imu();
            let period = sim.rotor_speed.map(|v| {
                Some(2.0e6 * core::f32::consts::PI / (v.max(0.02) * model.max_speed * model.pole_pairs as f32))
            });
            let q = s.q;
            let cmd = inner.step(&InnerInput {
                thrust: model.throttle_for_thrust(force),
                setpoint: crate::control::stack::Setpoint::Attitude(
                    crate::control::attitude::AttitudeTarget::from_euler([roll, 0.0, 0.0], 0.0),
                ),
                attitude: q,
                gyro_dps: imu.gyro,
                erpm_period_us: period,
                specific_force: size(imu.accel),
                dt,
            });
            sim.step(&MotorForces { motors: cmd.motors }, dt);
            if on {
                // Velocity the command would have given by now, less what
                // there is: the area of the acceleration's shortfall.
                let time = (k - 7999) as f32 * dt;
                let s = &sim.state;
                area = if tilt != 0.0 {
                    time - (s.vy - v0[1]) / (GRAVITY * libm::sinf(tilt))
                } else {
                    time - (v0[2] - s.vz) / (GRAVITY * (lift - 1.0))
                };
            }
        }
        area
    }

    /// The lag the LQR and the MPC assume is the one below them. The thrust
    /// figure is set longer than it is.
    #[test]
    fn the_lag_assumed_is_the_one_there_is() {
        let want = TUNING_INDI_LQR.flat.mpc.lag_s;
        for tilt in [3.0, 10.0, 20.0] {
            let got = lag(tilt * D2R, 1.0);
            assert!((got / want[0] - 1.0).abs() < 0.2, "{tilt} deg: {got} s");
        }
        let got = lag(0.0, 1.3);
        assert!(got > 0.0 && got < want[1], "thrust: {got} s");
    }

    /// A solve that took too long hands over to the feedback law for a
    /// second, and then is tried again.
    #[test]
    fn a_late_solve_uses_the_feedback_law() {
        let m = still([1.0, 0.0, 0.0]);
        let goal = Goal::Point([1.0, 0.0, 0.0]);
        let mut c = FlatPosition::new(&DEADCAT_7IN, T, Law::Mpc, DT);
        let mut plain = flat();
        let mut run = |c: &mut FlatPosition| {
            c.begin_tick();
            c.step(goal, &m, 0.0, TILT, DT)
        };
        run(&mut c);
        run(&mut plain);
        let solves = |c: &FlatPosition| c.mpc_stats().unwrap().solves;
        assert_eq!(solves(&c), 1);
        c.step_took(0.008);
        for _ in 0..FlatPosition::REST {
            assert_eq!(run(&mut c), run(&mut plain));
        }
        assert_eq!(solves(&c), 1);
        run(&mut c);
        assert_eq!(solves(&c), 2);
        c.step_took(0.001);
        for _ in 0..50 {
            run(&mut c);
        }
        assert_eq!(solves(&c), 12, "one solve in five ticks");
    }
}
