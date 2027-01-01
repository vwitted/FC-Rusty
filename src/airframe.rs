//! Airframe description: the physical facts about one aircraft.
//!
//! Nothing outside `airframes/` holds a number that belongs to a particular
//! frame. The controllers and the simulator both take an `&Airframe`, and
//! they take it separately: the one the simulator flies is the truth, the
//! one the controllers hold is their model of it. Changing one and not the
//! other is how a model error is simulated.
//!
//! Fields are what was measured or looked up. Anything that follows from
//! them (mixer, hover throttle) is a method, so it cannot disagree with
//! them. Gains are not here; see `control::stack::Tuning`.
//!
//! Frame: body FRD. Motor order, everywhere: M1 rear-right, M2 front-right,
//! M3 rear-left, M4 front-left.

#![allow(dead_code)]

use crate::control::mixer::{FrameGeometry, Mixer};

pub const GRAVITY: f32 = 9.81;

/// Where a figure came from, so that an assumption is not mistaken for a
/// measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "firmware", derive(defmt::Format))]
pub enum Source {
    /// Measured on this aircraft.
    Measured,
    /// Manufacturer figure.
    Datasheet,
    /// Computed from other figures, or assumed.
    Estimated,
}

/// The origin of each figure in an [`Airframe`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sources {
    pub mass: Source,
    pub inertia: Source,
    pub geometry: Source,
    pub max_thrust: Source,
    pub yaw_torque_coeff: Source,
    pub motor_tau: Source,
    pub drag_k: Source,
    pub pole_pairs: Source,
}

impl Sources {
    pub const ALL_ESTIMATED: Sources = Sources {
        mass: Source::Estimated,
        inertia: Source::Estimated,
        geometry: Source::Estimated,
        max_thrust: Source::Estimated,
        yaw_torque_coeff: Source::Estimated,
        motor_tau: Source::Estimated,
        drag_k: Source::Estimated,
        pole_pairs: Source::Estimated,
    };

    /// Every figure with its name, for reports.
    pub fn entries(&self) -> [(&'static str, Source); 8] {
        [
            ("mass", self.mass),
            ("inertia", self.inertia),
            ("geometry", self.geometry),
            ("max_thrust", self.max_thrust),
            ("yaw_torque_coeff", self.yaw_torque_coeff),
            ("motor_tau", self.motor_tau),
            ("drag_k", self.drag_k),
            ("pole_pairs", self.pole_pairs),
        ]
    }
}

/// Physical properties of one aircraft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Airframe {
    /// Matches the file name in `airframes/`.
    pub name: &'static str,
    /// All-up mass, kg.
    pub mass: f32,
    /// Moments of inertia [Ixx, Iyy, Izz], kg·m².
    pub inertia: [f32; 3],
    /// Per-motor position relative to the centre of gravity, metres:
    /// `[x forward, y right]`.
    pub motor_xy: [[f32; 2]; 4],
    /// Rotation sense per motor seen from above, `true` for CCW.
    pub spin_ccw: [bool; 4],
    /// Total thrust of the four motors at full throttle, N.
    pub max_thrust: f32,
    /// Motor reaction torque per unit thrust, m. Typically 0.01-0.02.
    pub yaw_torque_coeff: f32,
    /// First-order lag on rotor speed, seconds, covering ESC response and
    /// motor/prop inertia. One value for all motors and both directions.
    pub motor_tau: f32,
    /// Quadratic drag, kg/m: accel = -(drag_k/mass)·|v_rel|·v_rel. Lumps
    /// 0.5·rho·Cd·A into one isotropic number.
    pub drag_k: f32,
    /// Motor pole pairs: electrical over mechanical speed.
    pub pole_pairs: u8,
    pub sources: Sources,
}

impl Airframe {
    /// Motor positions for a symmetric X of half-span `l`: every motor `l`
    /// from the centre on both axes.
    pub const fn symmetric_arms(l: f32) -> [[f32; 2]; 4] {
        [[-l, l], [l, l], [-l, -l], [l, -l]]
    }

    /// Spin directions for "props-in": M1 and M4 CW, M2 and M3 CCW.
    pub const PROPS_IN: [bool; 4] = [false, true, true, false];

    pub const fn geometry(&self) -> FrameGeometry {
        FrameGeometry { motor_xy: self.motor_xy, spin_ccw: self.spin_ccw }
    }

    /// Mix matrix for this geometry. Exactly `mixer::QUAD_X` on a symmetric
    /// props-in X.
    pub fn mixer(&self) -> Mixer<4> {
        self.geometry().mixer()
    }

    /// Thrust as a fraction of a motor's maximum, for a normalised rotor
    /// speed. The single definition of the throttle-to-thrust curve.
    pub fn thrust_frac(&self, rotor_speed: f32) -> f32 {
        let s = rotor_speed.clamp(0.0, 1.0);
        s * s
    }

    /// Normalised rotor speed, i.e. the throttle command, that holds hover.
    ///
    /// The square root of weight over maximum thrust, because thrust goes
    /// as speed squared. Clamped: a plant that cannot lift itself would
    /// otherwise return a speed above 1.0.
    pub fn hover_throttle(&self) -> f32 {
        let frac = (self.mass * GRAVITY / self.max_thrust).clamp(0.0, 1.0);
        libm::sqrtf(frac)
    }

    pub fn thrust_to_weight(&self) -> f32 {
        self.max_thrust / (self.mass * GRAVITY)
    }

    /// Reject a description the controllers cannot fly: the mistakes a new
    /// airframe file is likely to contain. `Err` names the field.
    pub fn validate(&self) -> Result<(), &'static str> {
        let positive = |v: f32| v.is_finite() && v > 0.0;
        if !positive(self.mass) {
            return Err("mass must be positive");
        }
        if !self.inertia.iter().all(|&i| positive(i)) {
            return Err("inertia must be positive");
        }
        if !positive(self.motor_tau) {
            return Err("motor_tau must be positive");
        }
        if !positive(self.yaw_torque_coeff) {
            return Err("yaw_torque_coeff must be positive");
        }
        if !(self.drag_k.is_finite() && self.drag_k >= 0.0) {
            return Err("drag_k must not be negative");
        }
        if self.pole_pairs == 0 {
            return Err("pole_pairs must not be zero");
        }
        if !positive(self.max_thrust) || self.thrust_to_weight() <= 1.0 {
            return Err("max_thrust does not lift the aircraft");
        }
        // Motor order: rear, front, rear, front; right pair then left pair.
        let p = &self.motor_xy;
        let order_ok = p[0][0] < 0.0 && p[0][1] > 0.0
            && p[1][0] > 0.0 && p[1][1] > 0.0
            && p[2][0] < 0.0 && p[2][1] < 0.0
            && p[3][0] > 0.0 && p[3][1] < 0.0;
        if !order_ok {
            return Err("motor_xy must be ordered RR, FR, RL, FL about the centre of gravity");
        }
        // FrameGeometry::mixer solves only the pitch balance.
        let level = |a: f32, b: f32| libm::fabsf(a - b) < 1e-4;
        if !(level(p[0][0], p[2][0]) && level(p[1][0], p[3][0])
            && level(p[0][1], -p[2][1]) && level(p[1][1], -p[3][1]))
        {
            return Err("motor_xy must be left-right symmetric");
        }
        let s = &self.spin_ccw;
        if s[0] != s[3] || s[1] != s[2] || s[0] == s[1] {
            return Err("spin_ccw: diagonal motors must match and adjacent ones differ");
        }
        Ok(())
    }
}
