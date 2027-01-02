//! Trajectory MPC: plans the next second of acceleration.
//!
//! Each axis is position, velocity and acceleration, with the acceleration
//! following its command through a lag: what the attitude law, INDI and the
//! motors look like from here. Linear and the same at all times, so the
//! solver's cached gains hold.
//!
//! What it can do that feedback cannot is see a limit coming. The tilt limit
//! couples the axes: the steeper the lean, the more thrust height needs. It is
//! a cone on the specific force, and the solver keeps the whole plan inside.
//!
//! The horizon follows the slowest motion predicted, moving through the air;
//! the step follows the fastest, the lag. The solver's terminal cost is the
//! cost-to-go of the unconstrained problem for all time after.
//!
//! Solved once per step, not at every outer tick: the solver shifts its
//! memory by one step before each solve. In between, `TrajMpc::command`
//! holds the aircraft to the plan with the gain of the same problem.
//!
//! World NED, SI units.

#![allow(dead_code)]

use nalgebra::{SMatrix, SVector};
use tinympc_rs::policy::FixedPolicy;
use tinympc_rs::{project, CircularCone, Constraint, Solver, TerminationReason};

use crate::airframe::GRAVITY;
use crate::control::trajectory::PosRef;

pub const NX: usize = 9; // position, velocity, acceleration
pub const NU: usize = 3; // commanded acceleration
/// 20 steps of `MpcTuning::dt_s`.
pub const PH: usize = 20;
pub const CH: usize = PH - 1;

type State = SVector<f32, NX>;
type Input = SVector<f32, NU>;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MpcTuning {
    /// Steps planned: `PH`, or in host builds one of `AnyMpc`'s.
    pub steps: usize,
    /// Length of a step, s.
    pub dt_s: f32,
    /// Lag of acceleration behind its command, s: horizontal (tilt) and
    /// vertical (thrust).
    pub lag_s: [f32; 2],
    /// Cost of an error in position, m, and in velocity, m/s: horizontal and
    /// vertical. Against 1 for a command 1 m/s² from the reference's own.
    pub q_pos: [f32; 2],
    pub q_vel: [f32; 2],
    /// Weight of the constraint in the solver. Changes how fast it
    /// converges, not what it converges to.
    pub rho: f32,
    /// Iterations allowed per solve.
    pub max_iter: usize,
}

impl MpcTuning {
    /// Costs that give about the gains of `FlatTuning::BASE`.
    pub const BASE: MpcTuning = MpcTuning {
        steps: PH,
        dt_s: 0.05,
        lag_s: [0.125, 0.05],
        q_pos: [1.5, 9.0],
        q_vel: [1.5, 4.0],
        rho: 0.5,
        max_iter: 10,
    };
}

/// The lagged double integrator over `h` seconds of constant input, exactly.
pub fn model(lag_s: [f32; 2], h: f32) -> (SMatrix<f32, NX, NX>, SMatrix<f32, NX, NU>) {
    let (mut a, mut b) = (SMatrix::zeros(), SMatrix::zeros());
    for i in 0..3 {
        let tau = lag_s[if i == 2 { 1 } else { 0 }];
        let keep = libm::expf(-h / tau);
        // Integrals of the decaying part, once and twice.
        let once = tau * (1.0 - keep);
        let twice = tau * (h - once);
        a[(i, i)] = 1.0;
        a[(i, 3 + i)] = h;
        a[(i, 6 + i)] = twice;
        a[(3 + i, 3 + i)] = 1.0;
        a[(3 + i, 6 + i)] = once;
        a[(6 + i, 6 + i)] = keep;
        b[(i, i)] = 0.5 * h * h - twice;
        b[(3 + i, i)] = h - once;
        b[(6 + i, i)] = 1.0 - keep;
    }
    (a, b)
}

fn costs(t: &MpcTuning) -> SMatrix<f32, NX, NX> {
    let pick = |v: [f32; 2], i: usize| v[if i == 2 { 1 } else { 0 }];
    SMatrix::from_fn(|i, j| match (i == j, i / 3) {
        (true, 0) => pick(t.q_pos, i % 3),
        (true, 1) => pick(t.q_vel, i % 3),
        _ => 0.0,
    })
}

/// Gain of the unconstrained problem for all time, by Riccati iteration.
/// `None` if it does not settle: costs or lags that make no sense.
pub fn lqr_gain(t: &MpcTuning, h: f32) -> Option<SMatrix<f32, NU, NX>> {
    let (a, b) = model(t.lag_s, h);
    // Costs are per step of `dt_s`; a shorter step counts for less.
    let share = h / t.dt_s;
    let q = costs(t) * share;
    let r = SMatrix::<f32, NU, NU>::identity() * share;
    let (at, bt) = (a.transpose(), b.transpose());
    let mut p = q;
    let mut k = SMatrix::<f32, NU, NX>::zeros();
    // Until the gain stands still; 20 s of motion at the most.
    for _ in 0..(20.0 / h) as usize {
        let next = (r + bt * p * b).try_inverse()? * (bt * p * a);
        let moved = (next - k).abs().max();
        k = next;
        p = q + at * p * (a - b * k);
        p = (p + p.transpose()) * 0.5;
        if moved < 1e-6 {
            break;
        }
    }
    k.iter().all(|v| v.is_finite()).then_some(k)
}

pub fn state(p: [f32; 3], v: [f32; 3], a: [f32; 3]) -> State {
    State::from_fn(|i, _| [p, v, a][i / 3][i % 3])
}

/// The command whose lagged result is the reference's acceleration.
fn lead(r: &PosRef, lag_s: [f32; 2]) -> Input {
    Input::from_fn(|i, _| r.a[i] + lag_s[if i == 2 { 1 } else { 0 }] * r.jerk[i])
}

/// What the rotors may be asked for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// Acceleration from outside forces, m/s²: `ForceObserver::push`.
    pub push: [f32; 3],
    /// Largest lean, rad.
    pub max_tilt: f32,
    /// Upward specific force, least and most, m/s².
    pub lift: [f32; 2],
}

/// Keeps every command of a plan within `Limits`.
///
/// The solver hands over commands less `offset`, per step; see
/// `TrajMpc::solve`.
#[derive(Debug, Clone)]
struct Reachable<const C: usize> {
    cone: CircularCone<f32, NU>,
    z: [f32; 2],
    offset: SMatrix<f32, NU, C>,
}

impl<const C: usize> Reachable<C> {
    /// In terms of commanded acceleration: specific force is that, less
    /// gravity and the push.
    fn set(&mut self, l: &Limits) {
        let apex = [l.push[0], l.push[1], l.push[2] + GRAVITY];
        self.cone.mut_vertex(Input::from(apex));
        self.cone.mut_mu(libm::tanf(l.max_tilt));
        self.z = [apex[2] - l.lift[1], apex[2] - l.lift[0]];
    }

    fn new() -> Self {
        Self {
            cone: CircularCone::new().axis(Input::new(0.0, 0.0, -1.0)),
            z: [0.0; 2],
            offset: SMatrix::zeros(),
        }
    }
}

impl<const C: usize> project::ProjectMulti<f32, NU, C> for Reachable<C> {
    fn project_multi(&self, points: &mut SMatrix<f32, NU, C>) {
        for (mut p, offset) in points.column_iter_mut().zip(self.offset.column_iter()) {
            p += offset;
            p[2] = p[2].clamp(self.z[0], self.z[1]);
            project::ProjectSingle::project_single(&self.cone, p.as_view_mut());
            // The cone may have asked for more lift than there is.
            p[2] = p[2].max(self.z[0]);
            p -= offset;
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MpcStats {
    pub solves: u32,
    /// Solves that used every iteration allowed.
    pub capped: u32,
    /// Solves refused as unusable.
    pub failed: u32,
    pub last_iterations: u32,
}

/// `C` must be `P - 1`.
pub struct TrajMpc<const P: usize = PH, const C: usize = CH> {
    tuning: MpcTuning,
    solver: Solver<f32, FixedPolicy<f32, NX, NU>, NX, NU, P, C>,
    reachable: Constraint<f32, Reachable<C>, NU, C>,
    x_ref: SMatrix<f32, NX, P>,
    /// The reference's commands, negated: see `solve`.
    minus_u_ref: SMatrix<f32, NU, C>,
    gain: SMatrix<f32, NU, NX>,
    /// The model over one outer tick.
    tick: (SMatrix<f32, NX, NX>, SMatrix<f32, NX, NU>),
    /// Where the plan has the aircraft now, and its first command.
    planned: State,
    command: Input,
    stats: MpcStats,
}

impl<const P: usize, const C: usize> TrajMpc<P, C> {
    const HORIZONS: () = assert!(P >= 2 && C + 1 == P, "TrajMpc needs C == P - 1");

    /// `tick_s`: the period `command` will be called at. `None` if the costs
    /// or lags make no sense.
    pub fn new(t: &MpcTuning, tick_s: f32) -> Option<Self> {
        let () = Self::HORIZONS;
        let (a, b) = model(t.lag_s, t.dt_s);
        // The policy adds `rho` to the cost of every state and input, for
        // constraints on them. The states have none here, and would only be
        // tracked harder than asked, so it is taken out beforehand.
        let q = costs(t) - SMatrix::<f32, NX, NX>::identity() * t.rho;
        let r = SMatrix::<f32, NU, NU>::identity();
        let steps = (20.0 / t.dt_s) as usize;
        let policy = FixedPolicy::new(t.rho, steps, &a, &b, &q, &r, &SMatrix::zeros()).ok()?;
        let mut solver = Solver::new(a, b, policy);
        solver.config.max_iter = t.max_iter;
        solver.config.do_check = 1;
        solver.config.prim_tol = 0.05;
        solver.config.dual_tol = 0.05;
        Some(Self {
            tuning: *t,
            solver,
            reachable: Constraint::new(Reachable::new()),
            x_ref: SMatrix::zeros(),
            minus_u_ref: SMatrix::zeros(),
            gain: lqr_gain(t, t.dt_s)?,
            tick: model(t.lag_s, tick_s),
            planned: State::zeros(),
            command: Input::zeros(),
            stats: MpcStats::default(),
        })
    }

    pub fn stats(&self) -> MpcStats {
        self.stats
    }

    /// Forget the last plan.
    pub fn reset(&mut self) {
        self.reachable.reset();
    }

    /// Plan from `x`. `reference(k)` is the path at `k` half steps from now,
    /// called with `k` rising from 0. Returns whether the plan is usable; if
    /// not, the last one is dropped too.
    pub fn solve(&mut self, x: State, limits: &Limits, mut reference: impl FnMut(usize) -> PosRef) -> bool {
        for k in 0..P {
            let r = reference(2 * k);
            self.x_ref.set_column(k, &state(r.p, r.v, r.a));
            if k < C {
                // One command for the whole step: that of its middle.
                self.minus_u_ref.set_column(k, &-lead(&reference(2 * k + 1), self.tuning.lag_s));
            }
        }
        // tinympc-rs 0.2.0 has a sign wrong in `set_initial_conditions`: it
        // subtracts B·u_ref from the mismatch of the reference, where the
        // error dynamics have it added. Given -u_ref it forms the right one.
        // Everywhere else it then adds -u_ref where u_ref is meant, which
        // leaves its commands 2·u_ref short.
        let reachable = self.reachable.projector_mut();
        reachable.set(limits);
        reachable.offset = self.minus_u_ref * -2.0;
        let s = self.solver.solve(
            x,
            Some(&self.x_ref),
            Some(&self.minus_u_ref),
            None::<&mut [Constraint<f32, (), NX, P>]>,
            Some(core::slice::from_mut(&mut self.reachable)),
        );
        let u = s.u_now() - self.minus_u_ref.column(0) * 2.0;
        self.stats.solves = self.stats.solves.wrapping_add(1);
        self.stats.last_iterations = s.iterations as u32;
        if s.reason == TerminationReason::MaxIters {
            self.stats.capped = self.stats.capped.wrapping_add(1);
        }
        if !u.iter().all(|v| libm::fabsf(*v) < 100.0) {
            self.stats.failed = self.stats.failed.wrapping_add(1);
            self.reset();
            return false;
        }
        self.command = u;
        self.planned = x;
        true
    }

    /// Commanded acceleration now, NED, m/s²: the plan's, corrected for how
    /// far the aircraft is from it. Call at every tick, after `solve` on
    /// those that solve.
    pub fn command(&mut self, x: &State) -> [f32; 3] {
        let u = self.command + self.gain * (self.planned - x);
        self.planned = self.tick.0 * self.planned + self.tick.1 * self.command;
        u.into()
    }

    /// The plan: state at step `k`, NED position, velocity, acceleration.
    #[cfg(test)]
    fn first_command(&self) -> Input {
        self.command
    }
}

/// `TrajMpc` at a horizon chosen at run time. The solver's buffers are sized
/// at compile time, so the firmware carries only `PH`.
macro_rules! any_mpc {
    ($($name:ident: $p:literal),+) => {
        #[allow(clippy::large_enum_variant)]
        pub enum AnyMpc {
            Flown(TrajMpc),
            $(#[cfg(not(feature = "firmware"))] $name(TrajMpc<$p, { $p - 1 }>),)+
        }

        impl AnyMpc {
            /// `None` also for a horizon this build does not have.
            pub fn new(t: &MpcTuning, tick_s: f32) -> Option<Self> {
                match t.steps {
                    PH => TrajMpc::new(t, tick_s).map(AnyMpc::Flown),
                    $(#[cfg(not(feature = "firmware"))] $p => TrajMpc::new(t, tick_s).map(AnyMpc::$name),)+
                    _ => None,
                }
            }

            pub fn stats(&self) -> MpcStats {
                match self {
                    AnyMpc::Flown(m) => m.stats(),
                    $(#[cfg(not(feature = "firmware"))] AnyMpc::$name(m) => m.stats(),)+
                }
            }

            pub fn reset(&mut self) {
                match self {
                    AnyMpc::Flown(m) => m.reset(),
                    $(#[cfg(not(feature = "firmware"))] AnyMpc::$name(m) => m.reset(),)+
                }
            }

            pub fn solve(&mut self, x: State, limits: &Limits, reference: impl FnMut(usize) -> PosRef) -> bool {
                match self {
                    AnyMpc::Flown(m) => m.solve(x, limits, reference),
                    $(#[cfg(not(feature = "firmware"))] AnyMpc::$name(m) => m.solve(x, limits, reference),)+
                }
            }

            pub fn command(&mut self, x: &State) -> [f32; 3] {
                match self {
                    AnyMpc::Flown(m) => m.command(x),
                    $(#[cfg(not(feature = "firmware"))] AnyMpc::$name(m) => m.command(x),)+
                }
            }
        }
    };
}
any_mpc!(H4: 4, H8: 8, H10: 10, H12: 12, H30: 30, H40: 40);

/// Starts for timing the solver: (state less the path's, tilt limit). From on
/// the path, through errors a flight has, to far outside the limits, where
/// it uses every iteration.
pub fn bench_cases() -> [([f32; NX], f32); 6] {
    let mut far = [0.0; NX];
    [far[0], far[1], far[2]] = [-25.0, 18.0, 6.0];
    [far[3], far[4], far[5]] = [6.0, -8.0, 2.0];
    [
        ([0.0; NX], 0.785),
        ([0.8, -0.5, 0.2, 0.4, 0.3, -0.1, 0.5, -0.5, 0.2], 0.785),
        ([2.0, 1.5, -0.8, -1.5, 1.0, 0.5, 3.0, 2.0, -1.0], 0.785),
        ([2.0, 1.5, -0.8, -1.5, 1.0, 0.5, 3.0, 2.0, -1.0], 0.35),
        (far, 0.785),
        (far, 0.35),
    ]
}

/// The same model and costs without limits or preview: feedback alone.
pub struct TrajLqr {
    gain: SMatrix<f32, NU, NX>,
    lag_s: [f32; 2],
}

impl TrajLqr {
    pub fn new(t: &MpcTuning, tick_s: f32) -> Option<Self> {
        Some(Self { gain: lqr_gain(t, tick_s)?, lag_s: t.lag_s })
    }

    pub fn command(&self, x: &State, r: &PosRef) -> [f32; 3] {
        (lead(r, self.lag_s) + self.gain * (state(r.p, r.v, r.a) - x)).into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::trajectory::Path;

    const T: MpcTuning = MpcTuning::BASE;
    const TICK: f32 = 0.01;
    const TILT: f32 = 0.785;
    const OPEN: Limits = Limits { push: [0.0; 3], max_tilt: TILT, lift: [3.0, 60.0] };

    fn still(_: usize) -> PosRef {
        PosRef::ORIGIN
    }

    fn lean(u: [f32; 3], push: [f32; 3]) -> f32 {
        let f = [u[0] - push[0], u[1] - push[1], u[2] - push[2] - GRAVITY];
        libm::atan2f(libm::hypotf(f[0], f[1]), -f[2])
    }

    #[test]
    fn the_model_is_the_exact_solution() {
        // Against the differential equation in small steps.
        let (a, b) = model(T.lag_s, 0.05);
        let (x0, u) = (state([1.0, -2.0, 3.0], [0.5, 1.0, -1.0], [2.0, 0.0, -4.0]), Input::new(3.0, -1.0, 2.0));
        let mut x: [f64; 9] = core::array::from_fn(|i| x0[i] as f64);
        let n = 50_000;
        let h = 0.05 / n as f64;
        for _ in 0..n {
            for i in 0..3 {
                let tau = T.lag_s[if i == 2 { 1 } else { 0 }] as f64;
                x[i] += x[3 + i] * h;
                x[3 + i] += x[6 + i] * h;
                x[6 + i] += (u[i] as f64 - x[6 + i]) / tau * h;
            }
        }
        let y = a * x0 + b * u;
        for i in 0..9 {
            assert!((y[i] as f64 - x[i]).abs() < 1e-4, "{i}: {} {}", y[i], x[i]);
        }
    }

    /// Away from its limits the MPC is the LQR, whatever the solver adds
    /// inside.
    #[test]
    fn unconstrained_matches_lqr() {
        let t = MpcTuning { max_iter: 200, ..T };
        let gain = lqr_gain(&t, t.dt_s).unwrap();
        for x in [
            state([0.5, 0.0, 0.0], [0.0; 3], [0.0; 3]),
            state([0.0, -0.3, 0.2], [0.4, 0.0, -0.3], [0.0; 3]),
            state([0.0; 3], [0.0; 3], [1.0, -0.5, 0.5]),
        ] {
            let mut m: TrajMpc = TrajMpc::new(&t, TICK).unwrap();
            m.solver.config.prim_tol = 1e-5;
            m.solver.config.dual_tol = 1e-5;
            assert!(m.solve(x, &OPEN, still));
            let want = -(gain * x);
            let miss = (m.first_command() - want).norm() / want.norm();
            assert!(miss < 0.01, "{miss}: {:?} against {want:?}", m.first_command());
        }
    }

    #[test]
    fn the_tilt_cone_holds_at_the_iterations_allowed() {
        for (x, push) in [
            (state([-20.0, 0.0, 0.0], [0.0; 3], [0.0; 3]), [0.0; 3]),
            (state([-10.0, 15.0, 6.0], [3.0, -8.0, 2.0], [0.0; 3]), [2.0, 1.0, 0.0]),
        ] {
            let limits = Limits { max_tilt: 0.5, push, ..OPEN };
            let mut m: TrajMpc = TrajMpc::new(&T, TICK).unwrap();
            let mut x = x;
            for _ in 0..10 {
                assert!(m.solve(x, &limits, still));
                x = m.solver_step(x);
            }
            let u: [f32; 3] = m.first_command().into();
            assert!(lean(u, push) < 0.5 + 0.0175, "{} deg, {u:?}", lean(u, push).to_degrees());
        }
    }

    /// On the model it plans with, nothing is left for the feedback.
    #[test]
    fn the_bridge_follows_the_plan() {
        let mut m: TrajMpc = TrajMpc::new(&T, TICK).unwrap();
        let mut x = state([2.0, -1.0, 0.5], [0.0; 3], [0.0; 3]);
        assert!(m.solve(x, &OPEN, still));
        let first: [f32; 3] = m.first_command().into();
        for _ in 0..5 {
            let u = m.command(&x);
            assert!((0..3).all(|i| (u[i] - first[i]).abs() < 1e-3), "{u:?} {first:?}");
            x = m.tick.0 * x + m.tick.1 * Input::from(u);
        }
        // Pushed off it, it corrects towards it.
        x[0] += 0.5;
        assert!(m.command(&x)[0] < first[0] - 0.3);
    }

    #[test]
    fn a_reference_out_of_reach_stays_finite() {
        let mut m: TrajMpc = TrajMpc::new(&T, TICK).unwrap();
        let far = |k: usize| PosRef { p: [500.0 * k as f32, 0.0, -900.0], a: [80.0, 0.0, 40.0], ..PosRef::ORIGIN };
        let mut x = State::zeros();
        for _ in 0..100 {
            if m.solve(x, &OPEN, far) {
                assert!(m.command(&x).iter().all(|v| v.is_finite()));
            }
            x = m.solver_step(x);
            assert!(x.iter().all(|v| v.is_finite()), "{x:?}");
        }
        assert!(!m.solve(State::repeat(f32::NAN), &OPEN, still));
        // And it recovers from that.
        assert!(m.solve(State::zeros(), &OPEN, still) && m.command(&State::zeros())[0].abs() < 0.01);
    }

    /// A path with feedforward is followed on the model without error.
    #[test]
    fn follows_a_path_it_can_fly() {
        let path = Path::Figure8 { size: 15.0, speed: 9.0 };
        let mut m: TrajMpc = TrajMpc::new(&T, TICK).unwrap();
        let r = path.at(0.0, 5.0);
        let mut x = state(r.p, r.v, r.a);
        let mut worst = 0.0f32;
        for k in 0..2000 {
            let t = k as f32 * TICK;
            if k % 5 == 0 {
                assert!(m.solve(x, &OPEN, |h| path.at(t + 0.025 * h as f32, 5.0)));
            }
            x = m.tick.0 * x + m.tick.1 * Input::from(m.command(&x));
            let r = path.at(t + TICK, 5.0);
            worst = worst.max(libm::hypotf(x[0] - r.p[0], x[1] - r.p[1]));
        }
        assert!(worst < 0.03, "{worst} m");
    }

    /// It lives in the navigation task, and is built on that task's stack.
    #[test]
    fn it_is_small_enough_to_build_on_the_stack() {
        let bytes = core::mem::size_of::<TrajMpc>();
        assert!(bytes < 12_000, "{bytes} bytes");
    }

    impl TrajMpc {
        /// The model over one step of the plan's first command, limited.
        fn solver_step(&self, x: State) -> State {
            let (a, b) = model(self.tuning.lag_s, self.tuning.dt_s);
            a * x + b * self.command.map(|v| v.clamp(-40.0, 40.0))
        }
    }
}
