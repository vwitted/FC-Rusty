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
    pub speed_curve: Source,
    pub max_speed: Source,
    pub rotor_inertia: Source,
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
        speed_curve: Source::Estimated,
        max_speed: Source::Estimated,
        rotor_inertia: Source::Estimated,
        drag_k: Source::Estimated,
        pole_pairs: Source::Estimated,
    };

    /// Every figure with its name, for reports.
    pub fn entries(&self) -> [(&'static str, Source); 11] {
        [
            ("mass", self.mass),
            ("inertia", self.inertia),
            ("geometry", self.geometry),
            ("max_thrust", self.max_thrust),
            ("yaw_torque_coeff", self.yaw_torque_coeff),
            ("motor_tau", self.motor_tau),
            ("speed_curve", self.speed_curve),
            ("max_speed", self.max_speed),
            ("rotor_inertia", self.rotor_inertia),
            ("drag_k", self.drag_k),
            ("pole_pairs", self.pole_pairs),
        ]
    }
}

/// Steady-state rotor speed against throttle, both as fractions of full:
/// `speed = linear·δ + root·√δ + offset`. The form Blaha et al. fit to ESC
/// telemetry (arXiv 2406.11723, eq. 15). The coefficients sum to 1, so full
/// throttle is full speed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpeedCurve {
    pub linear: f32,
    pub root: f32,
    pub offset: f32,
}

impl SpeedCurve {
    /// Speed equal to throttle.
    pub const IDENTITY: SpeedCurve = SpeedCurve { linear: 1.0, root: 0.0, offset: 0.0 };

    pub fn speed(&self, throttle: f32) -> f32 {
        let d = throttle.clamp(0.0, 1.0);
        if d == 0.0 {
            return 0.0; // stopped, not `offset`
        }
        (self.linear * d + self.root * libm::sqrtf(d) + self.offset).clamp(0.0, 1.0)
    }

    /// Throttle that holds `speed`. Inverse of [`SpeedCurve::speed`].
    pub fn throttle(&self, speed: f32) -> f32 {
        let s = speed.clamp(0.0, 1.0);
        if *self == Self::IDENTITY || s == 0.0 {
            return s;
        }
        // Quadratic in √δ; the positive root.
        let c = self.offset - s;
        let disc = (self.root * self.root - 4.0 * self.linear * c).max(0.0);
        let r = ((-self.root + libm::sqrtf(disc)) / (2.0 * self.linear)).max(0.0);
        (r * r).min(1.0)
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
    /// First-order lag on rotor speed per motor, seconds, covering ESC
    /// response and motor/prop inertia. Mean of spin-up and spin-down.
    pub motor_tau: [f32; 4],
    /// Spin-up time constant over spin-down time constant.
    pub motor_tau_up_down: f32,
    pub speed_curve: SpeedCurve,
    /// Rotor speed at full throttle on a full battery, rad/s mechanical.
    pub max_speed: f32,
    /// Spinning inertia of one motor bell and prop, kg·m². Accelerating a
    /// rotor turns the frame the other way, which dominates fast yaw
    /// response. 0 leaves the effect out.
    pub rotor_inertia: f32,
    /// Quadratic drag, kg/m: accel = -(drag_k/mass)·|v_rel|·v_rel. Lumps
    /// 0.5·rho·Cd·A into one isotropic number.
    pub drag_k: f32,
    /// Linear rotor drag per body axis, 1/s: accel = -drag_lin·v_body. The
    /// dominant term at low speed (Faessler et al. 2018). 0 until fitted.
    pub drag_lin: [f32; 3],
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

    /// Mix matrix for this airframe. Exactly `mixer::QUAD_X` on a symmetric
    /// props-in X.
    ///
    /// `FrameGeometry::mixer` balances the collective in rotor speed. The
    /// mixer's output is throttle, so its thrust column is mapped through
    /// the speed curve, exactly at hover and approximately elsewhere.
    pub fn mixer(&self) -> Mixer<4> {
        let mut m = self.geometry().mixer();
        if self.speed_curve != SpeedCurve::IDENTITY {
            let hover = self.hover_speed();
            for row in m.mix.iter_mut() {
                row[0] = self.speed_curve.throttle(hover * row[0]) / self.hover_throttle();
            }
        }
        m
    }

    /// Thrust as a fraction of a motor's maximum, for a normalised rotor
    /// speed. The single definition of the throttle-to-thrust curve.
    pub fn thrust_frac(&self, rotor_speed: f32) -> f32 {
        let s = rotor_speed.clamp(0.0, 1.0);
        s * s
    }

    /// Normalised rotor speed that holds hover: the square root of weight
    /// over maximum thrust, because thrust goes as speed squared. Clamped:
    /// a plant that cannot lift itself would otherwise exceed 1.0.
    pub fn hover_speed(&self) -> f32 {
        let frac = (self.mass * GRAVITY / self.max_thrust).clamp(0.0, 1.0);
        libm::sqrtf(frac)
    }

    /// Normalised rotor speed of each motor in a balanced hover. Unequal
    /// when the centre of gravity is not at the motors' centre.
    pub fn hover_speeds(&self) -> [f32; 4] {
        let share = self.geometry().mixer().mix.map(|row| row[0]);
        let scale = libm::sqrtf(4.0 / share.iter().map(|c| c * c).sum::<f32>());
        share.map(|c| self.hover_speed() * c * scale)
    }

    /// Throttle command that holds hover.
    pub fn hover_throttle(&self) -> f32 {
        self.speed_curve.throttle(self.hover_speed())
    }

    /// Throttle command that gives `newtons` of total thrust, steady.
    pub fn throttle_for_thrust(&self, newtons: f32) -> f32 {
        let frac = (newtons / self.max_thrust).clamp(0.0, 1.0);
        self.speed_curve.throttle(libm::sqrtf(frac))
    }

    /// Spin-up and spin-down time constants of one motor, seconds.
    pub fn motor_tau_directions(&self, motor: usize) -> (f32, f32) {
        let r = self.motor_tau_up_down;
        let down = self.motor_tau[motor] * 2.0 / (1.0 + r);
        (down * r, down)
    }

    pub fn mean_motor_tau(&self) -> f32 {
        self.motor_tau.iter().sum::<f32>() / 4.0
    }

    /// Torque on the frame per unit of normalised thrust (speed squared)
    /// from one motor, N·m: [roll, pitch, yaw].
    pub fn motor_torque(&self, motor: usize) -> [f32; 3] {
        let t = self.max_thrust / 4.0;
        let [x, y] = self.motor_xy[motor];
        [-y * t, x * t, self.spin_sign(motor) * self.yaw_torque_coeff * t]
    }

    /// +1 for a CCW rotor, whose reaction on the frame is towards +yaw.
    pub fn spin_sign(&self, motor: usize) -> f32 {
        if self.spin_ccw[motor] { 1.0 } else { -1.0 }
    }

    /// Normalised rotor speed from an eRPM commutation period.
    pub fn speed_from_erpm_period_us(&self, period_us: f32) -> f32 {
        let electrical = 2.0e6 * core::f32::consts::PI / period_us;
        electrical / self.pole_pairs as f32 / self.max_speed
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
        if !self.motor_tau.iter().all(|&v| positive(v)) || !positive(self.motor_tau_up_down) {
            return Err("motor_tau must be positive");
        }
        if !positive(self.max_speed) {
            return Err("max_speed must be positive");
        }
        let c = &self.speed_curve;
        if !positive(c.linear)
            || c.root < 0.0
            || libm::fabsf(c.linear + c.root + c.offset - 1.0) > 1e-3
        {
            return Err("speed_curve must rise and its coefficients sum to 1");
        }
        if !(self.rotor_inertia.is_finite() && self.rotor_inertia >= 0.0) {
            return Err("rotor_inertia must not be negative");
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
