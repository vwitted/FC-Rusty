//! The control stack: one implementation, run by the firmware, the sweep
//! harness and the estimator evaluation.
//!
//! Three slots with fixed interfaces between them:
//!
//! ```text
//! trajectory  modes::nav_step, or OuterLoop::hold   -> attitude reference, thrust
//! position    PD and altitude PID, or FlatPosition      -> attitude, throttle
//! attitude    AttitudeLoop                          -> Setpoint
//! inner       InnerLoop                             -> four motor commands
//! ```
//!
//! `Stack` chooses what occupies a slot. `Tuning` carries the settings of
//! every option, so a choice can change without touching the callers. Gains
//! are not independent of the choice: a layer is tuned around the one below
//! it, so a comparison needs each combination tuned separately.
//!
//! The firmware runs `OuterLoop` at 100 Hz and `InnerLoop` at 8 kHz in
//! different tasks, which is why they are separate types.
//!
//! The rotor-speed loop (`Tuning::rotor_tau_s`) is an add-on that sits under
//! either inner option.
//!
//! An attitude option either solves at 100 Hz and passes a body rate down, or
//! passes its target attitude down to be tracked at the inner rate. `Setpoint`
//! is one or the other.
//!
//! Units at these interfaces: angles and attitude rates in radians, rate
//! setpoints and gyro in deg/s, thrust and motor commands normalised 0..=1.
//! Signs: conventions.rs.

#![allow(dead_code)]

use crate::airframe::Airframe;
use crate::control::altitude::{AltitudeController, AltitudeGains};
use crate::control::attitude::{AttitudeTarget, TiltTuning};
use crate::control::force_observer::ForceInput;
use crate::control::indi::{Indi, IndiInput, IndiTuning};
use crate::control::mixer::{ControlDemand, Mixer, QUAD_X};
use crate::control::modes::{nav_step, Hold, NavInputs, NavOutputs, NavState};
use crate::control::mpc::{AttitudeMpc, MpcModel, MAX_CMD_RAD};
use crate::control::online_id::{Applied, IdInput, Identified, OnlineId};
use crate::control::pid::{PidGains, PidLimits, RatePidController};
use crate::control::position::{PositionController, PositionGains};
use crate::control::rotor::{lead, RotorState};
use crate::flight_log::{flag, InnerRecord};
use crate::control::trajectory::{FlatPosition, FlatTuning, Law, PathAt};

const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

// ---- Selection ----

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PositionKind {
    /// PD on position to a tilt angle, and a separate altitude PID.
    Pd,
    /// Smooth reference with acceleration and turn rate fed forward, in
    /// three axes together (control::trajectory).
    Flatness,
    /// `Flatness` with an LQR gain for its feedback (control::traj_mpc).
    Lqr,
    /// `Flatness` with its acceleration planned a second ahead within the
    /// tilt and thrust limits (control::traj_mpc). `Flatness` takes over
    /// where a plan is late or unusable.
    Mpc,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttitudeKind {
    /// Linear MPC on attitude and rate (control::mpc).
    Mpc,
    /// rate = kp * angle error, clamped: ordinary angle mode.
    AngleP,
    /// Tilt before heading, on the quaternion, at the inner loop's rate
    /// (control::attitude).
    TiltPriority,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InnerKind {
    /// Rate PID into a mix matrix.
    Pid,
    /// Angular-acceleration loop into constrained allocation
    /// (control::indi). Needs rotor telemetry.
    Indi,
}

/// Which controller occupies each slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stack {
    pub position: PositionKind,
    pub attitude: AttitudeKind,
    pub inner: InnerKind,
}

// ---- Tuning ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MpcTuning {
    /// Output bound, rad/s. See the note at `mpc::MAX_CMD_RAD`: it must not
    /// let the controller outrun the estimator.
    pub cmd_bound: f32,
    /// Closed rate-loop time constant the model assumes, s.
    pub tau_rate_s: f32,
    /// ADMM iteration cap per solve.
    pub max_iter: usize,
}

impl MpcTuning {
    /// The MPC's internal model for a solve period of `dt` seconds.
    pub fn model(&self, dt: f32) -> MpcModel {
        MpcModel { dt, tau_rate_s: self.tau_rate_s, max_iter: self.max_iter }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnglePTuning {
    /// deg/s per degree.
    pub kp: f32,
    pub max_rate_dps: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidTuning {
    /// Roll and pitch.
    pub rate: PidGains,
    pub yaw: PidGains,
    pub limits: PidLimits,
    /// Use the airframe's own mix matrix, whose thrust column balances the
    /// collective about the centre of gravity. False flies `QUAD_X`. The
    /// two are identical on a symmetric frame.
    pub geometry_mixer: bool,
}

/// Every setting a tuner may change, for every option in every slot.
///
/// Belongs to one airframe and one `Stack`. An airframe file provides one
/// per stack that has been tuned for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    pub stack: Stack,
    /// Gyro low-pass cutoff, Hz. 0 disables the filter.
    pub gyro_fc_hz: f32,
    pub altitude: AltitudeGains,
    /// The flatness option takes only its tilt limits from here.
    pub position: PositionGains,
    pub flat: FlatTuning,
    pub mpc: MpcTuning,
    pub angle_p: AnglePTuning,
    pub tilt: TiltTuning,
    pub pid: PidTuning,
    pub indi: IndiTuning,
    /// Time constant the rotor-speed loop gives every motor, s. 0 is off:
    /// throttle goes to the ESCs as computed. Needs rotor telemetry.
    pub rotor_tau_s: f32,
    /// Let INDI use what `online_id` learns in flight. Off, the estimates
    /// are only logged. Keep it off in any set that is flown until they have
    /// been compared with the airframe's figures over ordinary flights.
    pub live_id: bool,
}

impl Tuning {
    /// Starting values for a frame that has not been tuned, and the values
    /// the sim baselines are blessed against.
    ///
    /// The rate gains date from a 200 Hz loop. In the sim they limit-cycle
    /// (PROJECT_STATUS.md item 3); tune before flight.
    pub const BASE: Tuning = Tuning {
        stack: Stack { position: PositionKind::Pd, attitude: AttitudeKind::Mpc, inner: InnerKind::Pid },
        gyro_fc_hz: 150.0,
        altitude: AltitudeGains { kp: 0.15, kd: 0.1, ki: 0.05 },
        position: PositionGains::DEFAULT,
        flat: FlatTuning::BASE,
        mpc: MpcTuning {
            cmd_bound: MAX_CMD_RAD,
            tau_rate_s: MpcModel::FIRMWARE.tau_rate_s,
            max_iter: MpcModel::FIRMWARE.max_iter,
        },
        angle_p: AnglePTuning { kp: 6.0, max_rate_dps: 400.0 },
        tilt: TiltTuning::BASE,
        pid: PidTuning {
            rate: PidGains { kp: 0.02, ki: 0.005, kd: 0.001 },
            yaw: PidGains { kp: 0.03, ki: 0.005, kd: 0.0 },
            limits: PidLimits { integral_max: 0.3, output_max: 0.5, d_lpf_tau_s: 0.008 },
            geometry_mixer: true,
        },
        indi: IndiTuning::BASE,
        rotor_tau_s: 0.0,
        live_id: false,
    };
}

// ---- Attitude slot ----

/// What the attitude slot asks of the inner loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Setpoint {
    /// Body rates, deg/s.
    Rate([f32; 3]),
    /// An attitude, for the inner loop to track at its own rate.
    Attitude(AttitudeTarget),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeOutput {
    pub setpoint: Setpoint,
    /// Solver iterations; 0 for a closed-form law.
    pub iterations: usize,
}

pub enum AttitudeLoop {
    Mpc(AttitudeMpc),
    AngleP { tuning: AnglePTuning, angles: [f32; 3], rates: [f32; 3] },
    TiltPriority(AttitudeTarget),
}

impl AttitudeLoop {
    /// `dt` is the period `solve` will be called at, seconds.
    pub fn new(tuning: &Tuning, dt: f32) -> Self {
        match tuning.stack.attitude {
            AttitudeKind::Mpc => {
                let mut mpc = AttitudeMpc::with_model(tuning.mpc.model(dt));
                mpc.set_cmd_bound(tuning.mpc.cmd_bound);
                AttitudeLoop::Mpc(mpc)
            }
            AttitudeKind::AngleP => AttitudeLoop::AngleP {
                tuning: tuning.angle_p,
                angles: [0.0; 3],
                rates: [0.0; 3],
            },
            AttitudeKind::TiltPriority => AttitudeLoop::TiltPriority(AttitudeTarget::LEVEL),
        }
    }

    /// Target [roll, pitch, yaw], rad, and rates, rad/s. Held until the next
    /// call. The modes set only the yaw rate, and `TiltPriority` uses only
    /// that. Clears the swing.
    pub fn set_reference(&mut self, angles_rad: [f32; 3], rates_rad: [f32; 3]) {
        match self {
            AttitudeLoop::Mpc(m) => m.set_reference(angles_rad, rates_rad),
            AttitudeLoop::AngleP { angles, rates, .. } => {
                *angles = angles_rad;
                *rates = rates_rad;
            }
            AttitudeLoop::TiltPriority(t) => {
                *t = AttitudeTarget::from_euler(angles_rad, rates_rad[2]);
            }
        }
    }

    /// How fast the thrust direction of the target turns: see
    /// `AttitudeTarget::swing`. Only `TiltPriority` uses it.
    pub fn set_swing(&mut self, swing: [f32; 3]) {
        if let AttitudeLoop::TiltPriority(t) = self {
            t.swing = swing;
        }
    }

    pub fn solve(&mut self, angles_rad: [f32; 3], rates_rad: [f32; 3]) -> AttitudeOutput {
        match self {
            AttitudeLoop::Mpc(m) => {
                let out = m.solve(angles_rad, rates_rad);
                AttitudeOutput {
                    setpoint: Setpoint::Rate(out.rate_setpoints_rads.map(|r| r * RAD2DEG)),
                    iterations: out.iterations,
                }
            }
            AttitudeLoop::AngleP { tuning, angles, rates } => AttitudeOutput {
                setpoint: Setpoint::Rate(core::array::from_fn(|i| {
                    let error_deg = (angles[i] - angles_rad[i]) * RAD2DEG;
                    (tuning.kp * error_deg + rates[i] * RAD2DEG)
                        .clamp(-tuning.max_rate_dps, tuning.max_rate_dps)
                })),
                iterations: 0,
            },
            AttitudeLoop::TiltPriority(t) => {
                AttitudeOutput { setpoint: Setpoint::Attitude(*t), iterations: 0 }
            }
        }
    }

    pub fn reset(&mut self) {
        match self {
            AttitudeLoop::Mpc(m) => m.reset(),
            AttitudeLoop::AngleP { angles, rates, .. } => {
                *angles = [0.0; 3];
                *rates = [0.0; 3];
            }
            AttitudeLoop::TiltPriority(t) => *t = AttitudeTarget::LEVEL,
        }
    }
}

// ---- Trajectory and attitude: the 100 Hz half ----

/// Input to [`OuterLoop::hold`]. NED, metres, positive-up altitude.
#[derive(Debug, Clone, Copy)]
pub struct HoldInputs {
    pub altitude_target: f32,
    pub altitude_up: f32,
    pub vz_up: f32,
    /// Hold a horizontal position too. `None` leaves the attitude reference
    /// as last set.
    pub position: Option<PositionHold>,
    pub dt: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct PositionHold {
    pub position_ne: [f32; 2],
    pub velocity_ne: [f32; 2],
    pub target_ne: [f32; 2],
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub yaw_target_rad: f32,
    /// Follow this instead of `target_ne` and `altitude_target`.
    pub path: Option<PathAt>,
    /// See `modes::NavInputs::gps_accel_fresh`.
    pub gps_accel_fresh: bool,
}

pub struct OuterLoop {
    pub nav: NavState,
    pub attitude: AttitudeLoop,
    hover_throttle: f32,
}

impl OuterLoop {
    /// `model` is the controller's description of the aircraft; `dt` the
    /// period this loop runs at, seconds.
    pub fn new(model: &Airframe, tuning: &Tuning, dt: f32) -> Self {
        let hover_throttle = model.hover_throttle();
        let mut nav = NavState::new(
            AltitudeController::new(tuning.altitude, hover_throttle),
            PositionController::new(tuning.position),
            hover_throttle,
        );
        let law = match tuning.stack.position {
            PositionKind::Pd => None,
            PositionKind::Flatness => Some(Law::Feedback),
            PositionKind::Lqr => Some(Law::Lqr),
            PositionKind::Mpc => Some(Law::Mpc),
        };
        nav.flat = law.map(|law| FlatPosition::new(model, tuning.flat, law, dt));
        Self {
            nav,
            attitude: AttitudeLoop::new(tuning, dt),
            hover_throttle,
        }
    }

    pub fn hover_throttle(&self) -> f32 {
        self.hover_throttle
    }

    /// Collective command from the last `navigate` or `hold`.
    pub fn thrust(&self) -> f32 {
        self.nav.current_thrust
    }

    /// Accelerometer and rotor thrust for the force observer. Call once per
    /// tick, before `navigate` or `hold`. Only the flatness option uses it.
    pub fn observe(&mut self, x: &ForceInput) {
        if let Some(flat) = self.nav.flat.as_mut() {
            flat.observe(x);
        }
    }

    /// Time the last `navigate` took, s. The trajectory MPC steps aside for a
    /// while after one that took too long.
    pub fn navigate_took(&mut self, s: f32) {
        if let Some(flat) = self.nav.flat.as_mut() {
            flat.step_took(s);
        }
    }

    /// What the trajectory MPC has done, if it is the one flying.
    pub fn mpc_stats(&self) -> Option<crate::control::traj_mpc::MpcStats> {
        self.nav.flat.as_ref().and_then(|f| f.mpc_stats())
    }

    /// Run the flight-mode logic and pass its reference to the attitude
    /// loop.
    pub fn navigate(&mut self, inputs: &NavInputs) -> NavOutputs {
        let out = nav_step(inputs, &mut self.nav);
        self.attitude.set_reference(
            [out.desired_roll_rad, out.desired_pitch_rad, out.desired_yaw_rad],
            [0.0, 0.0, out.yaw_rate_dps * core::f32::consts::PI / 180.0],
        );
        self.attitude.set_swing(out.swing);
        out
    }

    /// Hold an altitude, and optionally a position, without mode logic. For
    /// sim scenarios that prescribe the target. Returns the [roll, pitch]
    /// reference, rad, when a position is held.
    pub fn hold(&mut self, h: &HoldInputs) -> Option<[f32; 2]> {
        if let Some(flat) = self.nav.flat.as_mut() {
            flat.begin_tick();
        }
        let Some(p) = h.position else {
            self.nav.current_thrust =
                self.nav.alt_ctrl.update(h.altitude_target, h.altitude_up, h.vz_up, h.dt);
            return None;
        };
        self.nav.pos_ctrl.set_compensation(p.gps_accel_fresh, h.dt);
        self.nav.pos_target = p.target_ne;
        self.nav.alt_target = h.altitude_target;
        let out = self.nav.hold_position(&Hold {
            position_ne: p.position_ne,
            velocity_ne: p.velocity_ne,
            altitude_up: h.altitude_up,
            vz_up: h.vz_up,
            roll_rad: p.roll_rad,
            pitch_rad: p.pitch_rad,
            yaw_rad: p.yaw_rad,
            yaw_target_rad: p.yaw_target_rad,
            path: p.path,
            dt: h.dt,
        });
        self.attitude.set_reference([out.roll_rad, out.pitch_rad, p.yaw_target_rad], [0.0; 3]);
        self.attitude.set_swing(out.swing);
        Some([out.roll_rad, out.pitch_rad])
    }

    /// Disarmed: clear controller state.
    pub fn reset(&mut self) {
        self.attitude.reset();
        self.nav.alt_ctrl.reset();
        if let Some(flat) = self.nav.flat.as_mut() {
            flat.reset();
        }
        self.nav.current_thrust = self.hover_throttle;
        self.nav.rescue_loiter_s = None;
        self.nav.rescue_landing = false;
    }
}

// ---- Inner slot: the 8 kHz half ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InnerInput {
    /// Collective command, as a throttle.
    pub thrust: f32,
    pub setpoint: Setpoint,
    /// Attitude estimate, body to world, [w, x, y, z].
    pub attitude: [f32; 4],
    /// Gyro after the front-end low-pass (`Tuning::gyro_fc_hz`).
    pub gyro_dps: [f32; 3],
    /// Latest eRPM period per motor, microseconds; `None` where a frame was
    /// lost.
    pub erpm_period_us: [Option<f32>; 4],
    /// Magnitude of the accelerometer reading, m/s².
    pub specific_force: f32,
    /// Time since the previous call, s.
    pub dt: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InnerOutput {
    /// Normalised motor commands, 0..=1.
    pub motors: [f32; 4],
    /// Roll, pitch and yaw demand, for traces: mixer units from the PID,
    /// N·m from INDI.
    pub torque: [f32; 3],
}

enum InnerController {
    Pid { pid: RatePidController, mixer: Mixer<4> },
    Indi(Indi),
}

pub struct InnerLoop {
    model: Airframe,
    controller: InnerController,
    rotors: RotorState,
    rotor_tau_s: f32,
    tilt: TiltTuning,
    id: OnlineId,
    /// `Some` when estimates are used and not only reported.
    live: Option<Applied>,
    /// The airframe's own motor lags, which `live` scales.
    motor_tau: [f32; 4],
    record: InnerRecord,
}

impl InnerLoop {
    /// What flight has shown so far. Nothing is learned under the PID.
    pub fn identified(&self) -> Identified {
        self.id.estimate()
    }

    /// The last step, for the flight log. Without INDI there is no matched
    /// pair, and those fields stay zero.
    pub fn record(&self) -> &InnerRecord {
        &self.record
    }

    /// What the controller uses of it.
    pub fn applied(&self) -> Applied {
        self.live.unwrap_or(Applied::NOMINAL)
    }

    /// Total thrust now over `max_thrust`, from rotor speeds.
    pub fn thrust_fraction(&self) -> f32 {
        self.rotors.speed().iter().map(|s| s * s).sum::<f32>() / 4.0
    }

    /// `fs_hz` is the rate this loop is called at.
    pub fn new(model: &Airframe, tuning: &Tuning, fs_hz: f32) -> Self {
        let controller = match tuning.stack.inner {
            InnerKind::Pid => {
                let t = &tuning.pid;
                InnerController::Pid {
                    pid: RatePidController::new(t.rate, t.rate, t.yaw, t.limits),
                    mixer: if t.geometry_mixer { model.mixer() } else { QUAD_X },
                }
            }
            InnerKind::Indi => InnerController::Indi(Indi::new(
                model,
                &tuning.indi,
                tuning.gyro_fc_hz,
                fs_hz,
                tuning.rotor_tau_s,
            )),
        };
        Self {
            model: *model,
            controller,
            rotors: RotorState::new(),
            rotor_tau_s: tuning.rotor_tau_s,
            tilt: tuning.tilt,
            id: OnlineId::new(model),
            live: tuning.live_id.then_some(Applied::NOMINAL),
            motor_tau: model.motor_tau,
            record: InnerRecord::default(),
        }
    }

    /// Begin in flight with the rotors at hover. For sim runs.
    pub fn start_airborne(&mut self) {
        self.rotors.commanded(self.model.hover_speeds());
        if let InnerController::Indi(c) = &mut self.controller {
            c.start_airborne();
        }
    }

    /// One tick in flight. Roll and pitch are kept at the cost of thrust.
    pub fn step(&mut self, x: &InnerInput) -> InnerOutput {
        let speed = self.rotors.update(&self.model, &x.erpm_period_us, x.dt);
        let rate_sp_dps = match &x.setpoint {
            Setpoint::Rate(r) => *r,
            Setpoint::Attitude(t) => self.tilt.rates(t, x.attitude).map(|r| r * RAD2DEG),
        };
        self.record = InnerRecord {
            speed,
            rate_sp: rate_sp_dps,
            flags: (0..4)
                .filter(|&m| self.rotors.is_measured(m))
                .fold(0, |f, m| f | flag::HEARD << m),
            ..InnerRecord::default()
        };
        match &mut self.controller {
            InnerController::Pid { pid, mixer } => {
                let torque = pid.update(rate_sp_dps, x.gyro_dps, x.dt);
                let demand = ControlDemand {
                    thrust: x.thrust,
                    roll: torque[0],
                    pitch: torque[1],
                    yaw: torque[2],
                };
                let motors = mixer.apply(&demand).motors;
                // Without the rotor loop the mixer's throttle is final.
                let motors = if self.rotor_tau_s > 0.0 {
                    let want = motors.map(|m| self.model.speed_curve.speed(m));
                    self.drive(want, 0.0)
                } else {
                    self.rotors.commanded(motors.map(|m| self.model.speed_curve.speed(m)));
                    motors
                };
                InnerOutput { motors, torque }
            }
            InnerController::Indi(c) => {
                let collective = self.model.speed_curve.speed(x.thrust);
                let want = c.step(&IndiInput {
                    thrust: self.model.max_thrust * collective * collective,
                    rate_sp: rate_sp_dps.map(|r| r * DEG2RAD),
                    rate_dot_sp: [0.0; 3],
                    rate: x.gyro_dps.map(|r| r * DEG2RAD),
                    speed,
                    specific_force: x.specific_force,
                    dt: x.dt,
                });
                let heard = (0..4).all(|m| self.rotors.is_measured(m));
                let usable = heard && !c.in_contact() && !c.is_saturated();
                self.record.thrust_sync = c.synced().thrust_sync;
                self.record.rate_sync = c.synced().rate_sync.map(|r| r * RAD2DEG);
                for (bit, on) in [
                    (flag::USABLE, usable),
                    (flag::CONTACT, c.in_contact()),
                    (flag::SATURATED, c.is_saturated()),
                ] {
                    if on {
                        self.record.flags |= bit;
                    }
                }
                let observed = self.id.push(&IdInput {
                    rate: c.synced().rate_sync,
                    thrust: c.synced().thrust_sync,
                    speed,
                    target: self.rotors.target(),
                    usable,
                    dt: x.dt,
                });
                if let (Some(live), Some(length)) = (self.live.as_mut(), observed) {
                    live.follow(&self.id.estimate(), length);
                    c.set_effect(live.effect);
                    self.model.motor_tau =
                        core::array::from_fn(|m| self.motor_tau[m] * live.lag[m]);
                }
                let torque = c.torque();
                let floor = self.model.speed_curve.speed(c.idle_throttle());
                InnerOutput { motors: self.drive(want, floor), torque }
            }
        }
    }

    /// Rotor speeds to throttles, through the rotor loop if it is on.
    fn drive(&mut self, want: [f32; 4], floor: f32) -> [f32; 4] {
        let cmd = lead(&self.model, self.rotor_tau_s, want, &self.rotors, floor);
        self.rotors.commanded(cmd);
        cmd.map(|s| self.model.speed_curve.throttle(s))
    }

    /// One tick armed but not yet flown: collective only, controller held
    /// in reset so that nothing winds up against the ground.
    pub fn step_grounded(&mut self, x: &InnerInput) -> InnerOutput {
        self.reset();
        self.rotors.update(&self.model, &x.erpm_period_us, x.dt);
        let demand = ControlDemand { thrust: x.thrust, roll: 0.0, pitch: 0.0, yaw: 0.0 };
        let motors = match &self.controller {
            InnerController::Pid { mixer, .. } => mixer.apply_no_airmode(&demand),
            InnerController::Indi(_) => self.model.mixer().apply_no_airmode(&demand),
        }
        .motors;
        self.rotors.commanded(motors.map(|m| self.model.speed_curve.speed(m)));
        InnerOutput { motors, torque: [0.0; 3] }
    }

    pub fn reset(&mut self) {
        match &mut self.controller {
            InnerController::Pid { pid, .. } => pid.reset(),
            InnerController::Indi(c) => {
                c.reset();
                self.id.interrupt();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::{DEADCAT_7IN, RACER_5IN};

    const DT: f32 = 0.01;
    const FS: f32 = 8000.0;

    fn inner_loop(model: Airframe, inner: InnerKind) -> InnerLoop {
        let t = Tuning { stack: Stack { inner, ..Tuning::BASE.stack }, ..Tuning::BASE };
        InnerLoop::new(&model, &t, FS)
    }

    fn input(thrust: f32, rate_sp_dps: [f32; 3]) -> InnerInput {
        InnerInput {
            thrust,
            setpoint: Setpoint::Rate(rate_sp_dps),
            attitude: [1.0, 0.0, 0.0, 0.0],
            gyro_dps: [0.0; 3],
            erpm_period_us: [None; 4],
            specific_force: 9.81,
            dt: 1.0 / FS,
        }
    }

    /// Both inner options must turn the same rate command into the same
    /// motor pattern.
    #[test]
    fn inner_options_agree_on_direction() {
        // Motors that speed up for +roll (left), +pitch (front), +yaw (CCW).
        let up = [[2, 3], [1, 3], [1, 2]];
        for inner in [InnerKind::Pid, InnerKind::Indi] {
            for axis in 0..3 {
                let mut l = inner_loop(RACER_5IN, inner);
                l.start_airborne();
                let mut r = [0.0; 3];
                r[axis] = 20.0;
                let m = l.step(&input(RACER_5IN.hover_throttle(), r)).motors;
                let raised: f32 = up[axis].iter().map(|&i| m[i]).sum();
                let total: f32 = m.iter().sum();
                assert!(raised > 0.505 * total, "{inner:?} axis {axis}: {m:?}");
            }
        }
    }

    fn with_attitude(kind: AttitudeKind) -> Tuning {
        Tuning { stack: Stack { attitude: kind, ..Tuning::BASE.stack }, ..Tuning::BASE }
    }

    /// Body rates a setpoint asks for at a level attitude.
    fn rates(o: AttitudeOutput) -> [f32; 3] {
        match o.setpoint {
            Setpoint::Rate(r) => r,
            Setpoint::Attitude(t) => {
                TiltTuning::BASE.rates(&t, [1.0, 0.0, 0.0, 0.0]).map(|r| r * RAD2DEG)
            }
        }
    }

    /// Every option in the slot must agree on direction: a positive
    /// reference gives a positive rate on that axis and nothing else.
    #[test]
    fn attitude_options_agree_on_direction() {
        for kind in [AttitudeKind::Mpc, AttitudeKind::AngleP, AttitudeKind::TiltPriority] {
            for axis in 0..3 {
                let mut a = AttitudeLoop::new(&with_attitude(kind), DT);
                let mut r = [0.0; 3];
                r[axis] = 0.1;
                a.set_reference(r, [0.0; 3]);
                let out = rates(a.solve([0.0; 3], [0.0; 3]));
                for (i, v) in out.iter().enumerate() {
                    if i == axis {
                        assert!(*v > 0.5, "{kind:?} axis {axis}: {out:?}");
                    } else {
                        assert!(v.abs() < 1e-3, "{kind:?} axis {axis}: {out:?}");
                    }
                }
            }
        }
    }

    /// The yaw stick arrives as a rate with no angle error, because the
    /// heading target follows the aircraft while the pilot is yawing.
    #[test]
    fn attitude_options_pass_a_yaw_rate_command() {
        for kind in [AttitudeKind::Mpc, AttitudeKind::AngleP, AttitudeKind::TiltPriority] {
            let mut a = AttitudeLoop::new(&with_attitude(kind), DT);
            a.set_reference([0.0; 3], [0.0, 0.0, 0.5]);
            let yaw = rates(a.solve([0.0; 3], [0.0; 3]))[2];
            assert!(yaw > 1.0, "{kind:?} ignored the yaw stick: {yaw}");
        }
    }

    #[test]
    fn reset_clears_the_attitude_reference() {
        for kind in [AttitudeKind::Mpc, AttitudeKind::AngleP, AttitudeKind::TiltPriority] {
            let mut a = AttitudeLoop::new(&with_attitude(kind), DT);
            a.set_reference([0.3, 0.0, 0.0], [0.0; 3]);
            a.solve([0.0; 3], [0.0; 3]);
            a.reset();
            let out = rates(a.solve([0.0; 3], [0.0; 3]));
            assert!(out.iter().all(|v| v.abs() < 1e-3), "{kind:?}: {out:?}");
        }
    }

    /// The controllers take hover from the airframe they are given.
    #[test]
    fn outer_loop_hovers_at_its_models_throttle() {
        for model in [RACER_5IN, DEADCAT_7IN] {
            let mut o = OuterLoop::new(&model, &Tuning::BASE, DT);
            o.hold(&HoldInputs {
                altitude_target: 5.0,
                altitude_up: 5.0,
                vz_up: 0.0,
                position: None,
                dt: DT,
            });
            assert_eq!(o.thrust(), model.hover_throttle(), "{}", model.name);
        }
    }

    /// North of the target must command nose-up (fly south).
    #[test]
    fn hold_steers_toward_the_target() {
        let mut o = OuterLoop::new(&RACER_5IN, &Tuning::BASE, DT);
        let tilt = o
            .hold(&HoldInputs {
                altitude_target: 5.0,
                altitude_up: 5.0,
                vz_up: 0.0,
                position: Some(PositionHold {
                    position_ne: [3.0, 0.0],
                    velocity_ne: [0.0; 2],
                    target_ne: [0.0; 2],
                    roll_rad: 0.0,
                    pitch_rad: 0.0,
                    path: None,
                    yaw_rad: 0.0,
                    yaw_target_rad: 0.0,
                    gps_accel_fresh: true,
                }),
                dt: DT,
            })
            .unwrap();
        assert!(tilt[1] > 0.0 && tilt[0].abs() < 1e-6, "{tilt:?}");
    }

    /// Stick input on the ground must not reach the motors, and the
    /// integrator must not carry anything into the take-off.
    #[test]
    fn grounded_inner_loop_has_no_torque_or_windup() {
        for inner in [InnerKind::Pid, InnerKind::Indi] {
            let mut l = inner_loop(RACER_5IN, inner);
            for _ in 0..1000 {
                l.step(&input(0.3, [20.0, 0.0, 0.0]));
            }
            let g = l.step_grounded(&input(0.04, [20.0, 0.0, 0.0]));
            assert!(g.motors.iter().all(|&m| m == 0.04), "{inner:?} {:?}", g.motors);
            let after = l.step(&input(0.3, [0.0; 3]));
            assert!(after.torque.iter().all(|t| t.abs() < 1e-6), "{inner:?} {:?}", after.torque);
        }
    }

    #[test]
    fn mixer_choice_is_honoured() {
        let mut t = Tuning::BASE;
        let level = input(0.5, [0.0; 3]);
        let trimmed = InnerLoop::new(&DEADCAT_7IN, &t, FS).step(&level);
        assert!(trimmed.motors[0] > trimmed.motors[1], "rear carries more: {:?}", trimmed.motors);
        t.pid.geometry_mixer = false;
        let flat = InnerLoop::new(&DEADCAT_7IN, &t, FS).step(&level);
        assert_eq!(flat.motors, [0.5; 4]);
    }
}
