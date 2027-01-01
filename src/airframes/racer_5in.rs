//! Generic symmetric 5-inch racing quad, about 600 g. Not a real aircraft:
//! the plant the committed sim baselines are blessed against, so changing a
//! figure here requires re-blessing them. Effects added since
//! then (speed curve, rotor inertia, linear drag) are at neutral values.

use crate::airframe::{Airframe, Sources, SpeedCurve};

pub const AIRFRAME: Airframe = Airframe {
    name: "racer_5in",
    mass: 0.6,
    inertia: [0.004, 0.004, 0.008],
    motor_xy: Airframe::symmetric_arms(0.12),
    spin_ccw: Airframe::PROPS_IN,
    max_thrust: 20.0, // 3.4:1 thrust-to-weight
    yaw_torque_coeff: 0.015,
    motor_tau: [0.036; 4],
    motor_tau_up_down: 1.0,
    speed_curve: SpeedCurve::IDENTITY,
    max_speed: 3000.0,
    rotor_inertia: 0.0,
    drag_k: 0.0065, // about 30 m/s terminal velocity
    drag_lin: [0.0; 3],
    pole_pairs: 7,
    sources: Sources::ALL_ESTIMATED,
};
