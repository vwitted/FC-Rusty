// sim.rs — Simple quadrotor physics simulation
//
// A 6DOF rigid body model of a quadcopter with first-order motor
// dynamics. Rotor speed follows the motor command through a first-order
// lag (Airframe::motor_tau, measured at 36 ms) and thrust is
// proportional to its square, modelling ESC and motor/prop inertia.
//
// Quadratic aerodynamic drag on airspeed relative to the wind; no ground
// effect. Motor lag makes PID tuning transfer more realistically to real
// hardware — higher Kp and nonzero Kd are now stable and beneficial.
//
// Rotation is a full ZYX matrix via nalgebra, matching what read_imu
// already used. It did NOT match before: step() projected thrust with a
// hand-rolled small-angle expression that ignored yaw entirely and carried
// opposite lateral signs, so the dynamics and the sensor model disagreed
// about which way the aircraft was pointing. Invisible at hover, fatal for
// anything that translates.
//
// Good enough to validate the control loop before risking hardware.
//
// Coordinate system (NED — North-East-Down):
//   X = forward, Y = right, Z = down
//   Roll = rotation about X, Pitch = about Y, Yaw = about Z
//   Positive Z acceleration = downward (gravity is +9.81)

use crate::airframe::Airframe;
use crate::sim::conditions::{Battery, Conditions};

/// Full state of the quadcopter.
///
/// 13 states: position (3), velocity (3), attitude quaternion (4),
/// angular rate (3).
///
/// ATTITUDE IS THE QUATERNION. `roll`/`pitch`/`yaw` are a derived VIEW,
/// recomputed from `q` every step for readability and for the consumers
/// that want angles. Euler angles are singular at +/-90 deg pitch, so
/// storing them made the whole model unusable there -- which is exactly
/// where recovery-from-extreme-attitude testing lives. With the quaternion
/// authoritative, only the reported angles degrade at the singularity; the
/// dynamics never do.
///
/// Writing `state.roll` directly no longer changes the aircraft's
/// attitude. Use `QuadSim::set_attitude_deg`.
#[derive(Debug, Clone)]
pub struct QuadState {
    // ---- Position (metres, NED frame) ----
    pub x: f32,
    pub y: f32,
    pub z: f32,     // positive = down (NED)

    // ---- Velocity (m/s, NED frame) ----
    pub vx: f32,
    pub vy: f32,
    pub vz: f32,

    // ---- Attitude (degrees) ----
    pub roll: f32,  // degrees
    pub pitch: f32, // degrees
    pub yaw: f32,   // degrees

    // ---- Angular rates (°/s, body frame) ----
    pub roll_rate: f32,
    pub pitch_rate: f32,
    pub yaw_rate: f32,

    // ---- Attitude, authoritative ----
    /// Body->world rotation as [w, x, y, z]. The Euler fields above are
    /// derived from this.
    pub q: [f32; 4],
}

impl Default for QuadState {
    fn default() -> Self {
        Self {
            x: 0.0, y: 0.0, z: 0.0,
            vx: 0.0, vy: 0.0, vz: 0.0,
            roll: 0.0, pitch: 0.0, yaw: 0.0,
            roll_rate: 0.0, pitch_rate: 0.0, yaw_rate: 0.0,
            // Identity, NOT zero: a zero quaternion is not a rotation and
            // derive(Default) would have produced one.
            q: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

/// Build a body->world unit quaternion from Euler degrees (3-2-1 ZYX).
fn quat_from_euler_deg(roll: f32, pitch: f32, yaw: f32) -> [f32; 4] {
    const D2R: f32 = core::f32::consts::PI / 180.0;
    let r = nalgebra::UnitQuaternion::from_euler_angles(roll * D2R, pitch * D2R, yaw * D2R);
    let c = r.into_inner();
    [c.w, c.i, c.j, c.k]
}

/// Euler degrees (3-2-1 ZYX) from a body->world quaternion.
fn euler_deg_from_quat(q: [f32; 4]) -> (f32, f32, f32) {
    const R2D: f32 = 180.0 / core::f32::consts::PI;
    let u = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
        q[0], q[1], q[2], q[3],
    ));
    let (r, p, y) = u.euler_angles();
    (r * R2D, p * R2D, y * R2D)
}

impl QuadState {
    /// Create a state representing the quad sitting level on the
    /// ground (Z=0 means ground in our NED frame, but we'll use
    /// Z negative = above ground for intuition).
    pub fn on_ground() -> Self {
        Self::default()
    }

    /// Create a state hovering at a given altitude.
    /// altitude is in metres above ground (positive up).
    pub fn hovering(altitude: f32) -> Self {
        Self {
            z: -altitude, // NED: negative Z = above ground
            ..Default::default()
        }
    }
}

/// Motor forces — the output of the mixer, input to physics.
///
/// Each motor produces a thrust (0.0 - 1.0 normalised).
/// The simulation converts these to forces and torques.
pub struct MotorForces {
    pub motors: [f32; 4],
}

/// The physics simulation.
pub struct QuadSim {
    /// The aircraft as it really is. Controllers hold their own `Airframe`.
    pub airframe: Airframe,
    /// Steady wind in world NED, m/s. Reaches the aircraft only through
    /// `Airframe::drag_k`.
    pub wind_ned: [f32; 3],
    pub battery: Battery,
    /// Thrust each prop makes at a given speed, relative to the airframe's
    /// figure. Below 1 is a damaged prop: telemetry still reads the right
    /// speed.
    pub prop_scale: [f32; 4],
    /// Disturbance torque in body axes, N·m, held until changed.
    pub external_torque: [f32; 3],
    pub state: QuadState,
    /// Actual motor output after ESC+motor lag (0.0–1.0 per motor).
    /// Commands are filtered through a first-order lag before producing thrust.
    /// Normalised rotor speed per motor, 0..=1. NOT thrust: thrust is
    /// this squared (see `Airframe::thrust_frac`). Lags the commanded
    /// value with `motor_tau`.
    pub rotor_speed: [f32; 4],
    /// Kinematic acceleration in world NED frame [ax, ay, az] (m/s²).
    /// Saved at the end of every `step()` so sensor simulators and the
    /// state estimator can consume it as ground truth.
    pub last_accel_world: [f32; 3],
}

impl QuadSim {
    pub fn new(airframe: Airframe, initial_state: QuadState) -> Self {
        // Sync the quaternion from whatever Euler angles the caller set, so
        // constructing a tilted initial state still works.
        let mut initial_state = initial_state;
        initial_state.q = quat_from_euler_deg(
            initial_state.roll, initial_state.pitch, initial_state.yaw,
        );
        Self {
            airframe,
            wind_ned: [0.0; 3],
            battery: Battery::FULL,
            prop_scale: [1.0; 4],
            external_torque: [0.0; 3],
            state: initial_state,
            rotor_speed: [0.0; 4],
            last_accel_world: [0.0, 0.0, 0.0],
        }
    }

    /// Create a sim pre-initialised for hover: rotor speed already at the
    /// value that holds altitude, so the first step is an equilibrium.
    pub fn new_hovering(airframe: Airframe, altitude: f32) -> Self {
        let hover = airframe.hover_speed();
        Self {
            state: QuadState::hovering(altitude),
            rotor_speed: [hover; 4],
            airframe,
            wind_ned: [0.0; 3],
            battery: Battery::FULL,
            prop_scale: [1.0; 4],
            external_torque: [0.0; 3],
            // In hover the net specific force in world NED is zero
            // (thrust exactly cancels gravity). Kinematic accel is 0,0,0.
            last_accel_world: [0.0, 0.0, 0.0],
        }
    }

    /// Set attitude from Euler degrees, updating the authoritative
    /// quaternion as well as the derived view.
    ///
    /// Needed because writing `state.roll` no longer rotates anything --
    /// the quaternion is the attitude and the angles are a read-only view
    /// of it. Silently ignoring such a write would be the worst outcome,
    /// so anything that used to poke the Euler fields must come through
    /// here.
    pub fn set_attitude_deg(&mut self, roll: f32, pitch: f32, yaw: f32) {
        self.state.q = quat_from_euler_deg(roll, pitch, yaw);
        let (r, p, y) = euler_deg_from_quat(self.state.q);
        self.state.roll = r;
        self.state.pitch = p;
        self.state.yaw = y;
    }

    /// Step the simulation forward by dt seconds.
    ///
    /// Takes normalised motor outputs (0.0-1.0 each) and
    /// computes the resulting forces, torques, accelerations,
    /// and integrates the state.
    ///
    /// Uses simple Euler integration — not great for large dt
    /// but fine for 200 Hz (dt = 0.005s).
    pub fn step(&mut self, motors: &MotorForces, dt: f32) {
        let p = &self.airframe;

        // ---- Motor dynamics: first-order lag on ROTOR SPEED ----
        //
        // The lag is applied to speed and thrust is its square, rather
        // than lagging thrust directly.
        //
        // This used to lag thrust and map it linearly, which made
        // `motor_tau` a quantity with no physical referent: rotor speed is
        // what has a first-order response (it is a torque balance against
        // rotor inertia), and thrust is proportional to speed SQUARED. A
        // first-order model of thrust therefore has no single time
        // constant -- on the 2026-09-12 bench capture a thrust-domain fit
        // gives about 47 ms on a step up and 27 ms on the step back down
        // for the same motors, because
        // "the first-order time constant of a squared first-order
        // response" depends on where the step starts and which way it
        // goes. See plant_fit.rs.
        //
        // With the square here, `motor_tau` is the motor's own mechanical
        // time constant, measurable from a bench capture. What direction
        // dependence remains is `motor_tau_up_down`.
        //
        // The simplification was reasonable while the sim was a rough
        // check on firmware that did not exist yet. It stopped being
        // reasonable once the sim became the thing deciding rate gains,
        // because the throttle-to-thrust curve is what sets loop gain.
        let volts = self.battery.voltage_frac(&self.rotor_speed);
        let mut rotor_accel = [0.0f32; 4];
        for i in 0..4 {
            let target = p.speed_curve.speed(motors.motors[i]) * volts;
            let (up, down) = p.motor_tau_directions(i);
            let tau = if target > self.rotor_speed[i] { up } else { down };
            let step = (target - self.rotor_speed[i]) * (dt / tau).min(1.0);
            self.rotor_speed[i] += step;
            rotor_accel[i] = step / dt * p.max_speed;
        }

        // ---- Convert actual motor output to forces and torques ----

        // Thrust in Newtons. Square of normalised rotor speed, so full
        // speed gives max_thrust/4 and the curve through the middle is
        // quadratic -- which is why hover sits near 54% throttle at this
        // thrust-to-weight rather than 29%.
        let thrust_per_motor: [f32; 4] =
            core::array::from_fn(|i| {
            p.thrust_frac(self.rotor_speed[i]) * p.max_thrust / 4.0 * self.prop_scale[i]
        });

        // Total thrust (acts along body Z axis, which is "up" in body frame)
        let total_thrust: f32 = thrust_per_motor.iter().sum();

        // Torques from differential thrust (quad-X, props-in):
        //   M1 (rear-right, CW), M2 (front-right, CCW),
        //   M3 (rear-left, CCW), M4 (front-left, CW)
        //
        //   Roll torque:  (left motors - right motors) * arm_length
        //   Pitch torque: (front motors - rear motors) * arm_length
        //   Yaw torque:   (CCW reactions - CW reactions) * yaw_coeff
        // Summed per motor from its own position, rather than from a
        // left-minus-right difference times one arm length. Identical on a
        // symmetric frame; on this one it is what carries the collective
        // pitching moment that a single arm length cannot represent.
        //
        // +roll is right-wing-down, so a motor at negative y (left)
        // contributes positively: the lever is -y. +pitch is nose-up and
        // lifts the front motors (see conventions.rs), so the pitch lever
        // is +x.
        let mut roll_torque = 0.0;
        let mut pitch_torque = 0.0;
        for i in 0..4 {
            roll_torque -= thrust_per_motor[i] * p.motor_xy[i][1];
            pitch_torque += thrust_per_motor[i] * p.motor_xy[i][0];
        }

        // Yaw torque from motor reaction:
        //   CW motor → CCW reaction on frame (negative yaw)
        //   CCW motor → CW reaction on frame (positive yaw)
        let mut ccw = 0.0;
        let mut cw = 0.0;
        for i in 0..4 {
            if p.spin_ccw[i] {
                ccw += thrust_per_motor[i];
            } else {
                cw += thrust_per_motor[i];
            }
        }
        let mut yaw_torque = (ccw - cw) * p.yaw_torque_coeff;
        // Spinning a rotor up pushes the frame the opposite way, the same
        // sense as that rotor's drag reaction.
        for i in 0..4 {
            yaw_torque += p.spin_sign(i) * p.rotor_inertia * rotor_accel[i];
        }

        let roll_torque = roll_torque + self.external_torque[0];
        let pitch_torque = pitch_torque + self.external_torque[1];
        let yaw_torque = yaw_torque + self.external_torque[2];

        // ---- Angular acceleration (body frame) ----
        //
        // Euler's equation: I·omega_dot = tau - omega x (I·omega). The
        // gyroscopic term was missing, which is exactly the term that
        // matters when more than one axis is rotating at once -- i.e. in
        // every recovery or aggressive manoeuvre this sim is meant to test.
        const D2R: f32 = core::f32::consts::PI / 180.0;
        const R2D: f32 = 180.0 / core::f32::consts::PI;
        let w = [
            self.state.roll_rate * D2R,
            self.state.pitch_rate * D2R,
            self.state.yaw_rate * D2R,
        ];
        let iw = [w[0] * p.inertia[0], w[1] * p.inertia[1], w[2] * p.inertia[2]];
        // omega x (I omega)
        let gyro_c = [
            w[1] * iw[2] - w[2] * iw[1],
            w[2] * iw[0] - w[0] * iw[2],
            w[0] * iw[1] - w[1] * iw[0],
        ];
        let roll_accel = (roll_torque - gyro_c[0]) / p.inertia[0];
        let pitch_accel = (pitch_torque - gyro_c[1]) / p.inertia[1];
        let yaw_accel = (yaw_torque - gyro_c[2]) / p.inertia[2];

        // Convert torque-induced angular accel from rad/s² to °/s²
        let roll_accel_deg = roll_accel * R2D;
        let pitch_accel_deg = pitch_accel * R2D;
        let yaw_accel_deg = yaw_accel * R2D;

        // ---- Linear acceleration (world frame) ----
        //
        // Full ZYX rotation, the same one read_imu uses. Thrust acts along
        // -Z in body frame (up); rotating it into world NED is the whole
        // coupling between attitude and translation, and getting it right
        // is what makes yaw affect WHICH WAY the aircraft accelerates.
        use nalgebra::{Quaternion, UnitQuaternion, Vector3};
        let rot = UnitQuaternion::from_quaternion(Quaternion::new(
            self.state.q[0], self.state.q[1], self.state.q[2], self.state.q[3],
        ));
        let a_thrust = rot * Vector3::new(0.0, 0.0, -total_thrust / p.mass);

        // Quadratic drag on airspeed RELATIVE TO THE WIND. Without this the
        // aircraft has no terminal velocity and wind has no effect at all --
        // wind acts on a quad only through this term.
        let rel = Vector3::new(
            self.state.vx - self.wind_ned[0],
            self.state.vy - self.wind_ned[1],
            self.state.vz - self.wind_ned[2],
        );
        let speed = libm::sqrtf(rel.x * rel.x + rel.y * rel.y + rel.z * rel.z);
        let mut a_drag = rel * (-(p.drag_k / p.mass) * speed);
        if p.drag_lin != [0.0; 3] {
            let v = rot.inverse() * rel;
            let d = &p.drag_lin;
            a_drag += rot * Vector3::new(-d[0] * v.x, -d[1] * v.y, -d[2] * v.z);
        }

        // Gravity (NED: positive Z = down)
        let gravity = 9.81;

        let ax = a_thrust.x + a_drag.x;
        let ay = a_thrust.y + a_drag.y;
        let az = a_thrust.z + a_drag.z + gravity;

        // ---- Euler integration ----

        // Angular rates
        self.state.roll_rate += roll_accel_deg * dt;
        self.state.pitch_rate += pitch_accel_deg * dt;
        self.state.yaw_rate += yaw_accel_deg * dt;

        // Attitude: integrate the QUATERNION from body rates.
        //
        //     q_dot = 0.5 * q (x) (0, wx, wy, wz)
        //
        // This has no singularity, which is the point: the previous
        // Euler-rate transform blew up at +/-90 deg pitch and had to be
        // numerically guarded there. Recovery-from-inverted is now a
        // question the model can actually answer.
        let (qw, qx, qy, qz) = (
            self.state.q[0], self.state.q[1], self.state.q[2], self.state.q[3],
        );
        let (wx, wy, wz) = (w[0], w[1], w[2]); // body rates, rad/s
        let dq = [
            0.5 * (-qx * wx - qy * wy - qz * wz),
            0.5 * (qw * wx + qy * wz - qz * wy),
            0.5 * (qw * wy - qx * wz + qz * wx),
            0.5 * (qw * wz + qx * wy - qy * wx),
        ];
        let mut q = [
            qw + dq[0] * dt,
            qx + dq[1] * dt,
            qy + dq[2] * dt,
            qz + dq[3] * dt,
        ];
        // Renormalise: Euler integration drifts off the unit sphere.
        let n = libm::sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if n > 1e-9 {
            for c in q.iter_mut() {
                *c /= n;
            }
        }
        self.state.q = q;
        // Refresh the derived Euler view.
        let (r_deg, p_deg, y_deg) = euler_deg_from_quat(q);
        self.state.roll = r_deg;
        self.state.pitch = p_deg;
        self.state.yaw = y_deg;

        // Velocity
        self.state.vx += ax * dt;
        self.state.vy += ay * dt;
        self.state.vz += az * dt;

        // Position
        self.state.x += self.state.vx * dt;
        self.state.y += self.state.vy * dt;
        self.state.z += self.state.vz * dt;

        // ---- Ground collision (crude) ----
        if self.state.z > 0.0 {
            self.state.z = 0.0;
            self.state.vz = 0.0_f32.min(self.state.vz); // can't go through floor
        }

        // Save kinematic world-frame acceleration for sensor simulators
        // and state estimators (ground truth for the body-frame accel
        // that an IMU would measure: sf_body = R^T * (a_world - g)).
        self.last_accel_world = [ax, ay, az];
    }

    /// Apply the steady parts of a flight's conditions.
    pub fn set_conditions(&mut self, c: &Conditions) {
        self.battery = c.battery;
        self.prop_scale = c.prop_scale;
    }

    /// What the IMU would read (for feeding back to the controller).
    ///
    /// Returns simulated sensor data matching the WT901B format.
    ///
    /// `accel` is the body-frame **specific force** — the thing a real
    /// accelerometer measures — in m/s². It equals
    /// `R^T · (a_world − g_world)` where `g_world = [0, 0, +9.81]` (NED).
    /// At stationary hover this evaluates to `[0, 0, −9.81]` (the Z
    /// accelerometer reads the reaction force propping the quad up).
    ///
    /// The world → body rotation uses `nalgebra::Rotation3::from_euler_angles`
    /// so that a KF consumer can use the *same* call to decode it
    /// round-trip exactly, regardless of the small-angle approximation
    /// used inside `step()`.
    pub fn read_imu(&self) -> SimImu {
        use nalgebra::{Rotation3, Vector3};
        let r = self.state.roll * core::f32::consts::PI / 180.0;
        let p = self.state.pitch * core::f32::consts::PI / 180.0;
        let y = self.state.yaw * core::f32::consts::PI / 180.0;
        let rot = Rotation3::from_euler_angles(r, p, y);

        let a_world = Vector3::new(
            self.last_accel_world[0],
            self.last_accel_world[1],
            self.last_accel_world[2],
        );
        let g_world = Vector3::new(0.0, 0.0, 9.81);
        let sf_world = a_world - g_world;
        let sf_body = rot.inverse() * sf_world;

        SimImu {
            gyro: [
                self.state.roll_rate,
                self.state.pitch_rate,
                self.state.yaw_rate,
            ],
            angle: [
                self.state.roll,
                self.state.pitch,
                self.state.yaw,
            ],
            accel: [sf_body.x, sf_body.y, sf_body.z],
        }
    }
}

/// Simulated IMU reading (matches what the WT901B would output).
pub struct SimImu {
    pub gyro: [f32; 3],   // °/s
    pub angle: [f32; 3],  // degrees
    pub accel: [f32; 3],  // m/s²
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::{DEADCAT_7IN, RACER_5IN};
    use crate::control::mixer::{ControlDemand, QUAD_X};

    /// The asymmetry is worth modelling: holding hover with QUAD_X's flat
    /// thrust column pitches this airframe, because four equal thrusts
    /// about a centre of gravity that is not their centroid do not
    /// balance. This is the plant-side confirmation of the mixer defect —
    /// asserted here so it cannot be dismissed as an artifact of the
    /// mixer's own moment arithmetic.
    #[test]
    fn flat_thrust_column_pitches_this_airframe() {
        let p = DEADCAT_7IN;
        let hover = p.hover_throttle();
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        let motors = QUAD_X
            .apply_no_airmode(&ControlDemand {
                thrust: hover,
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
            })
            .motors;
        // Settled rotors: trim, not spin-up, is what is under test.
        sim.rotor_speed = motors.map(|d| p.speed_curve.speed(d));
        // Only 0.2 s: the moment is violent enough to carry the aircraft
        // through 90 degrees of pitch in under a second, and past that the
        // reported Euler angles go through the singularity and stop
        // meaning anything.
        for _ in 0..100 {
            sim.step(&MotorForces { motors }, 1.0 / 500.0);
        }
        assert!(
            sim.state.pitch.abs() > 1.0,
            "flat thrust should pitch the deadcat, got {} deg",
            sim.state.pitch,
        );
        // Roll stays put: the frame is left-right symmetric.
        assert!(sim.state.roll.abs() < 0.01, "roll drifted to {}", sim.state.roll);
    }

    /// ...and the geometry-derived thrust column holds it level.
    #[test]
    fn derived_thrust_column_holds_the_deadcat_level() {
        let p = DEADCAT_7IN;
        let hover = p.hover_throttle();
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        let motors = DEADCAT_7IN
            .mixer()
            .apply_no_airmode(&ControlDemand {
                thrust: hover,
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
            })
            .motors;
        // Settled rotors: trim, not spin-up, is what is under test.
        sim.rotor_speed = motors.map(|d| p.speed_curve.speed(d));
        for _ in 0..500 {
            sim.step(&MotorForces { motors }, 1.0 / 500.0);
        }
        assert!(
            sim.state.pitch.abs() < 0.01,
            "derived mix should hold level, got {} deg",
            sim.state.pitch,
        );
    }

    /// The per-motor torque sum must agree with the closed form it
    /// replaced, `(left - right) * arm_length`, on a symmetric frame.
    ///
    /// It does, to the last few bits — the two are the same arithmetic in
    /// a different association order. That is worth pinning because the
    /// change re-blessed the sweep baseline: 10 s of closed-loop sim
    /// amplifies a 1-ULP difference into visible digits on the chaotic
    /// rows, and this test is the evidence that nothing but rounding
    /// moved.
    #[test]
    fn per_motor_torque_matches_the_closed_form_on_a_symmetric_frame() {
        let l = 0.12f32;
        let p = Airframe {
            motor_xy: Airframe::symmetric_arms(l),
            ..RACER_5IN
        };
        // An asymmetric pattern, so roll and pitch are both non-zero.
        let motors = [0.30f32, 0.55, 0.70, 0.45];
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        // Start the rotors at the commanded speeds so motor lag does not
        // enter, then take one step and read the rates back out.
        sim.rotor_speed = motors;
        let dt = 1.0 / 8000.0;
        sim.step(&MotorForces { motors }, dt);

        let t: Vec<f32> = motors
            .iter()
            .map(|s| p.thrust_frac(*s) * p.max_thrust / 4.0)
            .collect();
        let roll_torque = ((t[2] + t[3]) - (t[0] + t[1])) * l;
        let pitch_torque = ((t[1] + t[3]) - (t[0] + t[2])) * l;
        const R2D: f32 = 180.0 / core::f32::consts::PI;
        let want_roll = roll_torque / p.inertia[0] * R2D * dt;
        let want_pitch = pitch_torque / p.inertia[1] * R2D * dt;

        assert!(
            (sim.state.roll_rate - want_roll).abs() < 1e-4 * want_roll.abs().max(1.0),
            "roll rate {} vs closed form {want_roll}",
            sim.state.roll_rate,
        );
        assert!(
            (sim.state.pitch_rate - want_pitch).abs() < 1e-4 * want_pitch.abs().max(1.0),
            "pitch rate {} vs closed form {want_pitch}",
            sim.state.pitch_rate,
        );
    }

    /// A symmetric frame is unaffected by any of this: the flat column is
    /// already balanced there. Guards against the per-motor torque sum
    /// having quietly changed the symmetric case.
    #[test]
    fn a_symmetric_frame_needs_no_rebalance() {
        let mut p = DEADCAT_7IN;
        p.motor_xy = Airframe::symmetric_arms(0.12);
        let hover = p.hover_throttle();
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        // Settled rotors: trim, not spin-up, is what is under test.
        sim.rotor_speed = [hover; 4].map(|d| p.speed_curve.speed(d));
        for _ in 0..500 {
            sim.step(&MotorForces { motors: [hover; 4] }, 1.0 / 500.0);
        }
        assert!(sim.state.pitch.abs() < 0.01, "pitch {}", sim.state.pitch);
        assert!(sim.state.roll.abs() < 0.01, "roll {}", sim.state.roll);
    }

    #[test]
    fn test_freefall() {
        // No motors, should fall under gravity
        let mut sim = QuadSim::new(
            RACER_5IN,
            QuadState::hovering(10.0),
        );

        let no_thrust = MotorForces { motors: [0.0; 4] };

        // Run for 1 second at 200 Hz
        for _ in 0..200 {
            sim.step(&no_thrust, 0.005);
        }

        // After 1s of freefall: z should have increased (NED: falling = +Z)
        // v = g*t = 9.81 m/s, z = -10 + 0.5*g*t² = -10 + 4.9 = -5.1
        assert!(sim.state.vz > 9.0, "should be falling fast: vz={}", sim.state.vz);
        assert!(sim.state.z > -6.0, "should have fallen significantly: z={}", sim.state.z);
    }

    #[test]
    fn test_hover_thrust() {
        // At hover, total thrust = weight = mass * g
        // Per motor normalised = (mass * g) / max_thrust
        //
        let params = RACER_5IN;
        let hover_throttle = params.hover_throttle();

        // Use new_hovering so motor state starts at hover throttle
        // (otherwise motor lag causes initial altitude drop)
        let mut sim = QuadSim::new_hovering(params, 10.0);

        let hover = MotorForces {
            motors: [hover_throttle; 4],
        };

        // Run for 2 seconds
        let initial_z = sim.state.z;
        for _ in 0..400 {
            sim.step(&hover, 0.005);
        }

        // Should stay roughly at the same altitude
        let drift = (sim.state.z - initial_z).abs();
        assert!(drift < 0.5, "should hover roughly in place, drifted {} m", drift);
    }

    #[test]
    fn test_roll_from_differential_thrust() {
        let mut sim = QuadSim::new(
            RACER_5IN,
            QuadState::hovering(10.0),
        );

        // More thrust on left motors (M3=RL, M4=FL) than right (M1=RR, M2=FR)
        let roll_right = MotorForces {
            motors: [0.2, 0.2, 0.4, 0.4],
        };

        // 0.1 s only. This used to run for 0.5 s and assert on the ANGLE,
        // which is a trap: nothing damps this roll, so the aircraft
        // reaches ~750 deg/s and passes 180 deg at about 0.45 s, at which
        // point the Euler angle wraps and reads NEGATIVE. The test then
        // fails while the sim is behaving correctly, and it only ever
        // passed because the old thrust curve happened to leave it just
        // short of the wrap.
        //
        // The rate cannot wrap, so it is the honest thing to assert on.
        for _ in 0..20 {
            sim.step(&roll_right, 0.005);
        }

        assert!(
            sim.state.roll_rate > 10.0,
            "differential thrust must produce a positive roll RATE: {} deg/s",
            sim.state.roll_rate
        );
        // And the angle, over a window short enough that it cannot wrap.
        assert!(
            sim.state.roll > 0.1 && sim.state.roll < 180.0,
            "should have rolled: roll={}°",
            sim.state.roll
        );
    }

    #[test]
    fn test_motor_lag() {
        // Rotor speed lags the command with time constant motor_tau. The
        // step size derives from the parameter, so the test follows a
        // change to the measured value instead of restating it.
        let params = RACER_5IN;
        let dt = params.mean_motor_tau() / 6.0; // six steps per time constant
        let mut sim = QuadSim::new(params, QuadState::hovering(10.0));

        // Command full throttle — motor state starts at 0
        let full = MotorForces { motors: [1.0; 4] };

        // After one time constant the first-order response should reach
        // about 63% of target.
        for _ in 0..6 {
            sim.step(&full, dt);
        }
        let reached = sim.rotor_speed[0];
        assert!(
            reached > 0.55 && reached < 0.75,
            "after 1τ should be ~63%, got {:.1}%",
            reached * 100.0
        );

        // After 5 time constants (30 steps), should be >99%
        for _ in 0..24 {
            sim.step(&full, dt);
        }
        assert!(
            sim.rotor_speed[0] > 0.99,
            "after 5τ should be ~100%, got {:.1}%",
            sim.rotor_speed[0] * 100.0
        );
    }

    #[test]
    fn test_ground_collision() {
        let mut sim = QuadSim::new(
            RACER_5IN,
            QuadState::hovering(1.0), // only 1m up
        );

        let no_thrust = MotorForces { motors: [0.0; 4] };

        // Fall for 2 seconds — should hit ground
        for _ in 0..400 {
            sim.step(&no_thrust, 0.005);
        }

        // Should be on the ground, not below it
        assert!(
            sim.state.z >= -0.01,
            "should be on ground, z={}",
            sim.state.z
        );
    }
    // ---- Physics fidelity ----

    /// The fidelity tests below assert things about gravity, drag, wind
    /// and frame rotation, and every one of them holds hover with four
    /// equal motor commands. That is an equilibrium only on a SYMMETRIC
    /// frame — on the real airframe equal thrusts pitch it, which is what
    /// `flat_thrust_column_pitches_this_airframe` is for. The default
    /// plant is symmetric, so these are safe as they stand; if the
    /// default ever moves to `deadcat_7in`, they need a symmetric frame
    /// pinned here or they will all fail for that one unrelated reason.
    fn hover_params() -> Airframe {
        RACER_5IN
    }

    /// Hover must still be an exact equilibrium. Drag is zero at zero
    /// airspeed, so adding it must not disturb the trim every other test
    /// and every sweep baseline depends on.
    #[test]
    fn hover_is_still_an_exact_equilibrium() {
        let p = hover_params();
        let mut sim = QuadSim::new_hovering(p, 5.0);
        let hover = p.hover_throttle();
        for _ in 0..8000 {
            sim.step(&MotorForces { motors: [hover; 4] }, 1.0 / 8000.0);
        }
        assert!((-sim.state.z - 5.0).abs() < 1e-3, "alt drifted to {}", -sim.state.z);
        assert!(sim.state.vz.abs() < 1e-3, "vz drifted to {}", sim.state.vz);
    }

    /// The bug this rewrite fixes: step() ignored yaw, so a yawed aircraft
    /// accelerated in the wrong world direction while read_imu -- which DID
    /// use yaw -- reported something inconsistent with it.
    #[test]
    fn yaw_rotates_the_thrust_vector_into_the_world_frame() {
        let p = hover_params();
        let hover = p.hover_throttle();

        let mut level = QuadSim::new(p, QuadState::hovering(20.0));
        level.set_attitude_deg(0.0, -15.0, 0.0);
        let mut yawed = QuadSim::new(p, QuadState::hovering(20.0));
        yawed.set_attitude_deg(0.0, -15.0, 90.0);

        for _ in 0..400 {
            level.step(&MotorForces { motors: [hover; 4] }, 1.0 / 400.0);
            yawed.step(&MotorForces { motors: [hover; 4] }, 1.0 / 400.0);
        }
        // Nose-down pitch drives it along +X when facing north...
        assert!(level.state.vx > 1.0, "level vx {}", level.state.vx);
        assert!(level.state.vy.abs() < 0.2, "level vy {}", level.state.vy);
        // ...and along +Y when yawed 90 deg east. Same body-frame attitude,
        // different world direction. The old code gave the same answer for
        // both, which is the defect.
        assert!(yawed.state.vy > 1.0, "yawed vy {}", yawed.state.vy);
        assert!(yawed.state.vx.abs() < 0.2, "yawed vx {}", yawed.state.vx);
    }

    /// Drag must produce a finite terminal velocity. Without it the aircraft
    /// accelerates forever and any wind or dive test is fiction.
    #[test]
    fn free_fall_reaches_the_expected_terminal_velocity() {
        let p = hover_params();
        let mut sim = QuadSim::new(p, QuadState::hovering(10_000.0));
        for _ in 0..200_000 {
            sim.step(&MotorForces { motors: [0.0; 4] }, 1.0 / 1000.0);
        }
        // mg = k v^2  =>  v = sqrt(mg/k)
        let want = ((p.mass * 9.81) / p.drag_k).sqrt();
        assert!(
            (sim.state.vz - want).abs() < want * 0.02,
            "terminal {} should be ~{}", sim.state.vz, want
        );
    }

    /// Wind reaches the aircraft only through drag, so a hovering quad in
    /// wind must be pushed downwind. Zero drag would make wind a no-op.
    #[test]
    fn wind_pushes_a_hovering_quad_downwind() {
        let p = hover_params();
        let hover = p.hover_throttle();
        let mut sim = QuadSim::new_hovering(p, 20.0);
        sim.wind_ned = [8.0, 0.0, 0.0];
        for _ in 0..2000 {
            sim.step(&MotorForces { motors: [hover; 4] }, 1.0 / 400.0);
        }
        assert!(sim.state.vx > 1.0, "should drift downwind, vx={}", sim.state.vx);
        assert!(sim.state.x > 1.0, "should have moved downwind, x={}", sim.state.x);
    }

    /// Body rates are not Euler rates. Rolled 90 deg, a pure body-YAW rate
    /// changes PITCH, not heading -- the coupling the old integration missed
    /// entirely, and the one that dominates any recovery manoeuvre.
    #[test]
    fn body_rates_are_transformed_into_euler_rates() {
        let p = hover_params();
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        sim.set_attitude_deg(90.0, 0.0, 0.0);
        sim.state.yaw_rate = 20.0; // deg/s about body z
        let before = (sim.state.pitch, sim.state.yaw);
        for _ in 0..100 {
            sim.step(&MotorForces { motors: [0.0; 4] }, 1.0 / 1000.0);
        }
        let d_pitch = (sim.state.pitch - before.0).abs();
        let d_yaw = (sim.state.yaw - before.1).abs();
        assert!(d_pitch > d_yaw, "at 90 deg roll, body yaw must feed PITCH: d_pitch {d_pitch} vs d_yaw {d_yaw}");
    }

    /// Euler's equation, not just I*omega_dot = tau. With two axes spinning,
    /// the omega x I*omega term produces torque on the third.
    #[test]
    fn gyroscopic_coupling_transfers_rate_between_axes() {
        let mut p = hover_params();
        p.inertia = [0.004, 0.006, 0.009]; // asymmetric, or the term vanishes
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        sim.state.roll_rate = 200.0;
        sim.state.pitch_rate = 200.0;
        let before = sim.state.yaw_rate;
        for _ in 0..100 {
            sim.step(&MotorForces { motors: [0.0; 4] }, 1.0 / 1000.0);
        }
        assert!(
            (sim.state.yaw_rate - before).abs() > 1.0,
            "yaw rate should be driven by roll*pitch coupling, moved {}",
            sim.state.yaw_rate - before
        );
    }

    // ---- What the quaternion state buys ----

    /// A full 360 deg roll must stay finite and come back to level. Under
    /// the old Euler integration this passed through the +/-90 deg pitch
    /// singularity guard and the attitude was meaningless on the way round.
    #[test]
    fn a_full_barrel_roll_stays_finite_and_returns_to_level() {
        let p = hover_params();
        let mut sim = QuadSim::new(p, QuadState::hovering(100.0));
        let hover = p.hover_throttle();
        // 360 deg/s for exactly one second.
        sim.state.roll_rate = 360.0;
        let dt = 1.0 / 8000.0;
        for _ in 0..8000 {
            sim.step(&MotorForces { motors: [hover; 4] }, dt);
            assert!(sim.state.q.iter().all(|c| c.is_finite()), "quaternion went non-finite");
        }
        // Back to level, give or take integration error.
        assert!(
            sim.state.roll.abs() < 2.0,
            "after a full roll, roll should be ~0, got {}",
            sim.state.roll
        );
    }

    /// Pitching straight through vertical. The quaternion must stay unit
    /// and finite even where the Euler VIEW is singular -- the old model
    /// clamped cos(pitch) here and produced nonsense.
    #[test]
    fn pitching_through_vertical_keeps_the_quaternion_unit() {
        let p = hover_params();
        let mut sim = QuadSim::new(p, QuadState::hovering(200.0));
        let hover = p.hover_throttle();
        sim.state.pitch_rate = 180.0; // straight up and over
        let dt = 1.0 / 8000.0;
        for _ in 0..8000 {
            sim.step(&MotorForces { motors: [hover; 4] }, dt);
            let n = sim.state.q.iter().map(|c| c * c).sum::<f32>().sqrt();
            assert!((n - 1.0).abs() < 1e-3, "quaternion norm drifted to {n}");
        }
    }

    /// Inverted flight: upside down, thrust points at the ground, so the
    /// aircraft must accelerate DOWNWARD faster than gravity alone. This is
    /// simply unrepresentable with a guarded Euler model.
    #[test]
    fn inverted_thrust_accelerates_downward_faster_than_gravity() {
        let p = hover_params();
        let hover = p.hover_throttle();

        let mut inverted = QuadSim::new(p, QuadState::hovering(500.0));
        inverted.set_attitude_deg(180.0, 0.0, 0.0);
        let mut free = QuadSim::new(p, QuadState::hovering(500.0));

        for _ in 0..200 {
            inverted.step(&MotorForces { motors: [hover; 4] }, 1.0 / 400.0);
            free.step(&MotorForces { motors: [0.0; 4] }, 1.0 / 400.0);
        }
        // vz is NED, positive down.
        assert!(
            inverted.state.vz > free.state.vz,
            "inverted thrust ({}) must add to gravity, beating free-fall ({})",
            inverted.state.vz, free.state.vz
        );
    }

    /// Setting attitude must actually rotate the aircraft now that the
    /// quaternion is authoritative -- a direct write to state.roll no
    /// longer does anything, and silently ignoring it would be the worst
    /// possible failure.
    #[test]
    fn set_attitude_deg_round_trips_through_the_quaternion() {
        let p = hover_params();
        let mut sim = QuadSim::new(p, QuadState::hovering(50.0));
        sim.set_attitude_deg(20.0, -35.0, 110.0);
        assert!((sim.state.roll - 20.0).abs() < 1e-3, "roll {}", sim.state.roll);
        assert!((sim.state.pitch + 35.0).abs() < 1e-3, "pitch {}", sim.state.pitch);
        assert!((sim.state.yaw - 110.0).abs() < 1e-3, "yaw {}", sim.state.yaw);
    }
}
