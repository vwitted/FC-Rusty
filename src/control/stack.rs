//! The control stack: one implementation, run by the firmware, the sweep
//! harness and the estimator evaluation.
//!
//! Three slots with fixed interfaces between them:
//!
//! ```text
//! trajectory  modes::nav_step, or OuterLoop::hold   -> attitude reference, thrust
//! attitude    AttitudeLoop                          -> body-rate setpoints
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
//! Units at these interfaces: angles and attitude rates in radians, rate
//! setpoints and gyro in deg/s, thrust and motor commands normalised 0..=1.
//! Signs: conventions.rs.

#![allow(dead_code)]

use crate::airframe::Airframe;
use crate::control::altitude::{AltitudeController, AltitudeGains};
use crate::control::mixer::{ControlDemand, Mixer, QUAD_X};
use crate::control::modes::{nav_step, NavInputs, NavOutputs, NavState};
use crate::control::mpc::{AttitudeMpc, MpcModel, MAX_CMD_RAD};
use crate::control::pid::{PidGains, PidLimits, RatePidController};
use crate::control::position::{PositionController, PositionGains};

const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;

// ---- Selection ----

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttitudeKind {
    /// Linear MPC on attitude and rate (control::mpc).
    Mpc,
    /// rate = kp * angle error, clamped: ordinary angle mode.
    AngleP,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InnerKind {
    /// Rate PID into a mix matrix.
    Pid,
}

/// Which controller occupies each slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stack {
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
    pub position: PositionGains,
    pub mpc: MpcTuning,
    pub angle_p: AnglePTuning,
    pub pid: PidTuning,
}

impl Tuning {
    /// Starting values for a frame that has not been tuned, and the values
    /// the sim baselines are blessed against.
    ///
    /// The rate gains date from a 200 Hz loop. In the sim they limit-cycle
    /// (PROJECT_STATUS.md item 3); tune before flight.
    pub const BASE: Tuning = Tuning {
        stack: Stack { attitude: AttitudeKind::Mpc, inner: InnerKind::Pid },
        gyro_fc_hz: 150.0,
        altitude: AltitudeGains { kp: 0.15, kd: 0.1, ki: 0.05 },
        position: PositionGains::DEFAULT,
        mpc: MpcTuning {
            cmd_bound: MAX_CMD_RAD,
            tau_rate_s: MpcModel::FIRMWARE.tau_rate_s,
            max_iter: MpcModel::FIRMWARE.max_iter,
        },
        angle_p: AnglePTuning { kp: 6.0, max_rate_dps: 400.0 },
        pid: PidTuning {
            rate: PidGains { kp: 0.02, ki: 0.005, kd: 0.001 },
            yaw: PidGains { kp: 0.03, ki: 0.005, kd: 0.0 },
            limits: PidLimits { integral_max: 0.3, output_max: 0.5, d_lpf_tau_s: 0.008 },
            geometry_mixer: true,
        },
    };
}

// ---- Attitude slot ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeOutput {
    pub rate_sp_dps: [f32; 3],
    /// Solver iterations; 0 for a closed-form law.
    pub iterations: usize,
}

pub enum AttitudeLoop {
    Mpc(AttitudeMpc),
    AngleP { tuning: AnglePTuning, angles: [f32; 3], rates: [f32; 3] },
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
        }
    }

    /// Target [roll, pitch, yaw], rad, and body rates, rad/s. Held until
    /// the next call.
    pub fn set_reference(&mut self, angles_rad: [f32; 3], rates_rad: [f32; 3]) {
        match self {
            AttitudeLoop::Mpc(m) => m.set_reference(angles_rad, rates_rad),
            AttitudeLoop::AngleP { angles, rates, .. } => {
                *angles = angles_rad;
                *rates = rates_rad;
            }
        }
    }

    pub fn solve(&mut self, angles_rad: [f32; 3], rates_rad: [f32; 3]) -> AttitudeOutput {
        match self {
            AttitudeLoop::Mpc(m) => {
                let out = m.solve(angles_rad, rates_rad);
                AttitudeOutput {
                    rate_sp_dps: out.rate_setpoints_rads.map(|r| r * RAD2DEG),
                    iterations: out.iterations,
                }
            }
            AttitudeLoop::AngleP { tuning, angles, rates } => AttitudeOutput {
                rate_sp_dps: core::array::from_fn(|i| {
                    let error_deg = (angles[i] - angles_rad[i]) * RAD2DEG;
                    (tuning.kp * error_deg + rates[i] * RAD2DEG)
                        .clamp(-tuning.max_rate_dps, tuning.max_rate_dps)
                }),
                iterations: 0,
            },
        }
    }

    pub fn reset(&mut self) {
        match self {
            AttitudeLoop::Mpc(m) => m.reset(),
            AttitudeLoop::AngleP { angles, rates, .. } => {
                *angles = [0.0; 3];
                *rates = [0.0; 3];
            }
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
    pub yaw_rad: f32,
    pub yaw_target_rad: f32,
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
        Self {
            nav: NavState::new(
                AltitudeController::new(tuning.altitude, hover_throttle),
                PositionController::new(tuning.position),
                hover_throttle,
            ),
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

    /// Run the flight-mode logic and pass its reference to the attitude
    /// loop.
    pub fn navigate(&mut self, inputs: &NavInputs) -> NavOutputs {
        let out = nav_step(inputs, &mut self.nav);
        self.attitude.set_reference(
            [out.desired_roll_rad, out.desired_pitch_rad, out.desired_yaw_rad],
            [0.0, 0.0, out.yaw_rate_dps * core::f32::consts::PI / 180.0],
        );
        out
    }

    /// Hold an altitude, and optionally a position, without mode logic. For
    /// sim scenarios that prescribe the target. Returns the [roll, pitch]
    /// reference, rad, when a position is held.
    pub fn hold(&mut self, h: &HoldInputs) -> Option<[f32; 2]> {
        self.nav.current_thrust =
            self.nav.alt_ctrl.update(h.altitude_target, h.altitude_up, h.vz_up, h.dt);
        h.position.map(|p| {
            self.nav.pos_ctrl.set_compensation(p.gps_accel_fresh, h.dt);
            let out =
                self.nav.pos_ctrl.update(p.position_ne, p.velocity_ne, p.target_ne, p.yaw_rad);
            self.attitude
                .set_reference([out.roll_rad, out.pitch_rad, p.yaw_target_rad], [0.0; 3]);
            [out.roll_rad, out.pitch_rad]
        })
    }

    /// Disarmed: clear controller state.
    pub fn reset(&mut self) {
        self.attitude.reset();
        self.nav.alt_ctrl.reset();
        self.nav.current_thrust = self.hover_throttle;
        self.nav.rescue_loiter_s = None;
        self.nav.rescue_landing = false;
    }
}

// ---- Inner slot: the 8 kHz half ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InnerOutput {
    /// Normalised motor commands, 0..=1.
    pub motors: [f32; 4],
    /// Roll, pitch and yaw demand before mixing. For traces.
    pub torque: [f32; 3],
}

pub enum InnerLoop {
    Pid { pid: RatePidController, mixer: Mixer<4> },
}

impl InnerLoop {
    pub fn new(model: &Airframe, tuning: &Tuning) -> Self {
        match tuning.stack.inner {
            InnerKind::Pid => {
                let t = &tuning.pid;
                InnerLoop::Pid {
                    pid: RatePidController::new(t.rate, t.rate, t.yaw, t.limits),
                    mixer: if t.geometry_mixer { model.mixer() } else { QUAD_X },
                }
            }
        }
    }

    /// One tick in flight. Airmode: torque is kept at the cost of thrust.
    pub fn step(
        &mut self,
        thrust: f32,
        rate_sp_dps: [f32; 3],
        gyro_dps: [f32; 3],
        dt: f32,
    ) -> InnerOutput {
        match self {
            InnerLoop::Pid { pid, mixer } => {
                let torque = pid.update(rate_sp_dps, gyro_dps, dt);
                let demand =
                    ControlDemand { thrust, roll: torque[0], pitch: torque[1], yaw: torque[2] };
                InnerOutput { motors: mixer.apply(&demand).motors, torque }
            }
        }
    }

    /// One tick armed but not yet flown: collective only, controller held
    /// in reset so that nothing winds up against the ground.
    pub fn step_grounded(&mut self, thrust: f32) -> InnerOutput {
        self.reset();
        match self {
            InnerLoop::Pid { mixer, .. } => {
                let demand = ControlDemand { thrust, roll: 0.0, pitch: 0.0, yaw: 0.0 };
                InnerOutput { motors: mixer.apply_no_airmode(&demand).motors, torque: [0.0; 3] }
            }
        }
    }

    pub fn reset(&mut self) {
        match self {
            InnerLoop::Pid { pid, .. } => pid.reset(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::{DEADCAT_7IN, RACER_5IN};

    const DT: f32 = 0.01;

    fn with_attitude(kind: AttitudeKind) -> Tuning {
        Tuning { stack: Stack { attitude: kind, ..Tuning::BASE.stack }, ..Tuning::BASE }
    }

    /// Every option in the slot must agree on direction: a positive
    /// reference gives a positive rate on that axis and nothing else.
    #[test]
    fn attitude_options_agree_on_direction() {
        for kind in [AttitudeKind::Mpc, AttitudeKind::AngleP] {
            for axis in 0..3 {
                let mut a = AttitudeLoop::new(&with_attitude(kind), DT);
                let mut r = [0.0; 3];
                r[axis] = 0.1;
                a.set_reference(r, [0.0; 3]);
                let out = a.solve([0.0; 3], [0.0; 3]).rate_sp_dps;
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
        for kind in [AttitudeKind::Mpc, AttitudeKind::AngleP] {
            let mut a = AttitudeLoop::new(&with_attitude(kind), DT);
            a.set_reference([0.0; 3], [0.0, 0.0, 0.5]);
            let yaw = a.solve([0.0; 3], [0.0; 3]).rate_sp_dps[2];
            assert!(yaw > 1.0, "{kind:?} ignored the yaw stick: {yaw}");
        }
    }

    #[test]
    fn reset_clears_the_attitude_reference() {
        for kind in [AttitudeKind::Mpc, AttitudeKind::AngleP] {
            let mut a = AttitudeLoop::new(&with_attitude(kind), DT);
            a.set_reference([0.3, 0.0, 0.0], [0.0; 3]);
            a.solve([0.0; 3], [0.0; 3]);
            a.reset();
            let out = a.solve([0.0; 3], [0.0; 3]).rate_sp_dps;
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
        let mut l = InnerLoop::new(&RACER_5IN, &Tuning::BASE);
        for _ in 0..1000 {
            l.step(0.3, [20.0, 0.0, 0.0], [0.0; 3], 125e-6);
        }
        let g = l.step_grounded(0.04);
        assert!(g.motors.iter().all(|&m| m == 0.04), "{:?}", g.motors);
        let after = l.step(0.3, [0.0; 3], [0.0; 3], 125e-6);
        assert_eq!(after.torque, [0.0; 3]);
    }

    #[test]
    fn mixer_choice_is_honoured() {
        let mut t = Tuning::BASE;
        let trimmed = InnerLoop::new(&DEADCAT_7IN, &t).step(0.5, [0.0; 3], [0.0; 3], 1e-3);
        assert!(trimmed.motors[0] > trimmed.motors[1], "rear carries more: {:?}", trimmed.motors);
        t.pid.geometry_mixer = false;
        let flat = InnerLoop::new(&DEADCAT_7IN, &t).step(0.5, [0.0; 3], [0.0; 3], 1e-3);
        assert_eq!(flat.motors, [0.5; 4]);
    }
}
