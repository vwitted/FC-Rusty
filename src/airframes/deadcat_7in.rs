//! The 7-inch deadcat this firmware is being developed on.
//!
//! Measurements: `docs/motor_body_measurements.md` (2026-09-20) and
//! `logs/plant_capture/plant-fit_20260914-075800.log`.

use crate::airframe::{Airframe, Source, Sources, SpeedCurve};
use crate::control::attitude::TiltTuning;
use crate::control::indi::IndiTuning;
use crate::control::pid::{PidGains, PidLimits};
use crate::control::stack::{AttitudeKind, InnerKind, PidTuning, PositionKind, Stack, Tuning};
use crate::control::trajectory::FlatTuning;

pub const AIRFRAME: Airframe = Airframe {
    name: "deadcat_7in",
    // With a 6S1P pack; 600 g without. Predates the rangefinder.
    mass: 0.750,
    // The four motors as 55 g point masses plus a uniform slab for the
    // rest. A swing test would replace this.
    inertia: [0.0040, 0.0035, 0.0076],
    // Rear pair 200 mm apart, front pair 300 mm, sides 230 mm. The
    // separations are over-determined and agree: they predict a 336 mm
    // diagonal against 330 mm measured. They fix the lateral half-spans at
    // 100/150 mm and the longitudinal span at 224.5 mm.
    //
    // The centre of gravity is 30 mm aft of the motor centroid, from the
    // 100 mm rear / 160 mm front split along the centre line. Those two are
    // taken to the motors' outer edges: together they exceed the axis span
    // by one motor diameter, and the offset is half their difference, which
    // does not depend on the reference.
    motor_xy: [
        /* M1 RR */ [-0.08225, 0.100],
        /* M2 FR */ [0.14225, 0.150],
        /* M3 RL */ [-0.08225, -0.100],
        /* M4 FL */ [0.14225, -0.150],
    ],
    spin_ccw: Airframe::PROPS_IN,
    // 25 N per motor from the datasheet: one motor on a stiff supply. That
    // is 13.6:1 thrust-to-weight, where a 7-inch build is usually 4-6:1.
    // Rate-loop gain goes as the square root of this. A kitchen-scale test
    // settles it: hover at 27 % throttle means 100 N, 54 % means 25 N.
    max_thrust: 100.0,
    yaw_torque_coeff: 0.015,
    // 272 steps, props on. M2 and M4 are slower than M1 and M3.
    motor_tau: [0.0318, 0.0421, 0.0304, 0.0423],
    motor_tau_up_down: 1.23,
    // Fitted to settled speeds at 8, 12, 15, 20 and 25 % throttle, within
    // 18 rpm on every motor. Mean of the four:
    // rpm = 16476·δ + 5730·√δ - 255.
    speed_curve: SpeedCurve { linear: 0.75059, root: 0.26103, offset: -0.01162 },
    // The same fit extrapolated to full throttle, 21951 rpm. No sag.
    max_speed: 2298.7,
    // An 8 g, 178 mm prop as a rod, plus the motor bell.
    rotor_inertia: 2.5e-5,
    // Carried over from the 5-inch figure; not sized for this frame.
    drag_k: 0.0065,
    drag_lin: [0.0; 3],
    pole_pairs: 7,
    sources: Sources {
        mass: Source::Measured,
        inertia: Source::Estimated,
        geometry: Source::Measured,
        max_thrust: Source::Datasheet,
        yaw_torque_coeff: Source::Estimated,
        motor_tau: Source::Measured,
        speed_curve: Source::Measured,
        max_speed: Source::Estimated,
        rotor_inertia: Source::Estimated,
        drag_k: Source::Estimated,
        pole_pairs: Source::Estimated,
    },
};

/// Gains fitted to this plant by `ga_tune` on 2026-09-20 ("GA v2"), with
/// `rate_ki` and the D filter refined by hand against the sweep. Assumes
/// 100 N. Not flown. Record: docs/2026-09-12-sim-direction.md.
pub const TUNING_GA_V2: Tuning = Tuning {
    gyro_fc_hz: 100.89,
    pid: PidTuning {
        rate: PidGains { kp: 0.002339, ki: 0.01, kd: 0.000028 },
        yaw: PidGains { kp: 0.004283, ki: 0.000353, kd: 0.0 },
        limits: PidLimits { integral_max: 0.3, output_max: 0.5, d_lpf_tau_s: 0.004 },
        geometry_mixer: true,
    },
    ..Tuning::BASE
};

/// INDI on its starting values: nothing here is fitted, the gains follow
/// from the rotor loop's time constant.
pub const TUNING_INDI_BASE: Tuning = Tuning {
    stack: Stack { inner: InnerKind::Indi, ..Tuning::BASE.stack },
    rotor_tau_s: 0.015,
    ..Tuning::BASE
};

/// PID over the rotor-speed loop, fitted 2027-01-01 with GA_ROBUST=1.
/// Not flown. Record: docs/2027-01-01-inner-loop-comparison.md.
pub const TUNING_PID_ROTOR: Tuning = Tuning {
    gyro_fc_hz: 1851.5,
    rotor_tau_s: 0.0264,
    pid: PidTuning {
        rate: PidGains { kp: 0.000805, ki: 0.05, kd: 0.000047 },
        yaw: PidGains { kp: 0.003239, ki: 0.03156, kd: 0.0 },
        limits: PidLimits { integral_max: 0.3, output_max: 0.5, d_lpf_tau_s: 0.02735 },
        geometry_mixer: true,
    },
    ..Tuning::BASE
};

/// INDI under the attitude MPC. From a scan scored on the sweep and on `ga_tune`'s
/// GA_ROBUST=1 set: the survival envelope of the formula gains, with
/// settings either side of it that hold up too. Not flown yet.
pub const TUNING_INDI: Tuning = Tuning {
    gyro_fc_hz: 250.0,
    indi: IndiTuning {
        rate_gain: [45.0, 45.0, 20.0],
        integral: 4.0,
        sync_fc_hz: 40.0,
        ..IndiTuning::BASE
    },
    ..TUNING_INDI_BASE
};

/// `TUNING_INDI` under the tilt-prioritised attitude law. The rate limit
/// is set by the attitude estimator, whose error in hard reversals grows with
/// it (2.8 deg RMS at 200 deg/s, 1.8 at 120, `airmode_transitions`). The cost
/// is height lost in recovering from an upset.
pub const TUNING_INDI_TILT: Tuning = Tuning {
    stack: Stack { attitude: AttitudeKind::TiltPriority, ..TUNING_INDI.stack },
    tilt: TiltTuning { max_tilt_rate: 120.0 * core::f32::consts::PI / 180.0, ..TiltTuning::BASE },
    ..TUNING_INDI
};

/// `TUNING_INDI_TILT` under position control with feedforward.
pub const TUNING_INDI_FLAT: Tuning = Tuning {
    stack: Stack { position: PositionKind::Flatness, ..TUNING_INDI_TILT.stack },
    flat: FlatTuning::BASE,
    ..TUNING_INDI_TILT
};

/// `TUNING_INDI_FLAT` with an LQR gain on position, velocity and the
/// acceleration it already has. As flown. Equal to it on ordinary flights and
/// better at the tilt limit: docs/2027-01-01-inner-loop-comparison.md. Not
/// flown yet.
pub const TUNING_INDI_LQR: Tuning = Tuning {
    stack: Stack { position: PositionKind::Lqr, ..TUNING_INDI_FLAT.stack },
    ..TUNING_INDI_FLAT
};

/// The same problem planned a second ahead. To be compared, not flown.
pub const TUNING_INDI_MPC: Tuning = Tuning {
    stack: Stack { position: PositionKind::Mpc, ..TUNING_INDI_FLAT.stack },
    ..TUNING_INDI_FLAT
};

/// INDI as `ga_tune` fitted it with GA_ROBUST=1, before the integral term
/// existed. Rejects torque best and
/// tolerates gyro dropouts and a weak motor least. The search pinned the
/// yaw gain at its bound of 80, which rests on an estimated rotor inertia;
/// 34 is used instead.
pub const TUNING_INDI_STIFF: Tuning = Tuning {
    gyro_fc_hz: 1686.8,
    rotor_tau_s: 0.01546,
    indi: IndiTuning {
        rate_gain: [126.3, 126.3, 34.0],
        sync_fc_hz: 97.3,
        ..IndiTuning::BASE
    },
    ..TUNING_INDI_BASE
};

/// Selectable by name in the sim tools.
pub const TUNINGS: &[(&str, Tuning)] = &[
    ("ga_v2", TUNING_GA_V2),
    ("pid_rotor", TUNING_PID_ROTOR),
    ("indi_base", TUNING_INDI_BASE),
    ("indi", TUNING_INDI),
    ("indi_stiff", TUNING_INDI_STIFF),
    ("indi_tilt", TUNING_INDI_TILT),
    ("indi_flat", TUNING_INDI_FLAT),
    ("indi_lqr", TUNING_INDI_LQR),
    ("indi_mpc", TUNING_INDI_MPC),
];
