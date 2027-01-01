//! What pushes the aircraft besides its rotors, and how far their thrust is
//! from the figure it was told.
//!
//! An accelerometer measures every force except gravity. Thrust acts along
//! body z, so the readings along x and y are wind and drag alone, whatever
//! the thrust figure is worth. Along z, the reading over the thrust expected
//! at the present rotor speed is the ratio of true to assumed thrust per
//! mass. Drag along z counts into that ratio; in level flight it is small.
//!
//! Smeur et al. 2018 (arXiv 1701.07254) close the same loop by increments.
//! This form keeps the two causes apart, because they need different
//! corrections: a push is subtracted, a thrust error divides.
//!
//! Body FRD, world NED. Specific force: level and still reads [0, 0, -g].

#![allow(dead_code)]

use crate::airframe::{Airframe, GRAVITY};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ForceInput {
    /// Accelerometer, body, m/s².
    pub accel: [f32; 3],
    /// The reading is not to be trusted: a clipped or excluded window.
    pub invalid: bool,
    /// Attitude estimate, body to world, [w, x, y, z].
    pub attitude: [f32; 4],
    /// `InnerLoop::thrust_fraction`.
    pub thrust_fraction: f32,
    /// Above the arming point, m.
    pub altitude_up: f32,
    pub dt: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct ForceObserver {
    tau_s: f32,
    /// World acceleration from outside forces across the thrust axis, m/s².
    push: [f32; 3],
    /// Smoothed thrust per mass: measured and expected, m/s².
    lift: [f32; 2],
    airborne: bool,
}

impl ForceObserver {
    /// Bound on the push, m/s². Drag in a 22 m/s wind is 4.2 on the 7 inch.
    const PUSH_MAX: f32 = 6.0;
    /// The thrust ratio moves with mass, props and battery, all slowly.
    const RATIO_TAU_S: f32 = 0.5;
    const RATIO: [f32; 2] = [0.6, 1.4];
    /// Below this share of weight the rotors say little about themselves.
    const LIFT_MIN: f32 = 0.5 * GRAVITY;
    /// On the ground both readings are the ground's. Nothing is learned until
    /// the aircraft has once been this high, m, since arming.
    const AIRBORNE_M: f32 = 1.0;

    /// `tau_s`: smoothing of the push, s. 0 turns the observer off.
    pub const fn new(tau_s: f32) -> Self {
        Self { tau_s, push: [0.0; 3], lift: [GRAVITY; 2], airborne: false }
    }

    /// Disarmed.
    pub fn reset(&mut self) {
        *self = Self::new(self.tau_s);
    }

    pub fn push(&self) -> [f32; 3] {
        self.push
    }

    /// True thrust per mass over the airframe's figure.
    pub fn thrust_ratio(&self) -> f32 {
        (self.lift[0] / self.lift[1]).clamp(Self::RATIO[0], Self::RATIO[1])
    }

    pub fn update(&mut self, model: &Airframe, x: &ForceInput) {
        self.airborne |= x.altitude_up > Self::AIRBORNE_M;
        let finite = x.accel.iter().chain(&x.attitude).all(|v| v.is_finite()) && x.thrust_fraction.is_finite();
        if self.tau_s <= 0.0 || !self.airborne || x.invalid || !finite {
            return;
        }
        let [w, i, j, k] = x.attitude;
        let [ax, ay, az] = x.accel;
        // Body x and y axes in the world.
        let bx = [1.0 - 2.0 * (j * j + k * k), 2.0 * (i * j + w * k), 2.0 * (i * k - w * j)];
        let by = [2.0 * (i * j - w * k), 1.0 - 2.0 * (i * i + k * k), 2.0 * (j * k + w * i)];
        let blend = (x.dt / self.tau_s).min(1.0);
        for n in 0..3 {
            self.push[n] += (ax * bx[n] + ay * by[n] - self.push[n]) * blend;
        }
        let size = libm::sqrtf(self.push.iter().map(|v| v * v).sum());
        if size > Self::PUSH_MAX {
            self.push = self.push.map(|v| v * Self::PUSH_MAX / size);
        }

        let expected = x.thrust_fraction * model.max_thrust / model.mass;
        if expected > Self::LIFT_MIN {
            let blend = (x.dt / Self::RATIO_TAU_S).min(1.0);
            self.lift[0] += (-az - self.lift[0]) * blend;
            self.lift[1] += (expected - self.lift[1]) * blend;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::DEADCAT_7IN;
    use crate::control::attitude::quat_from_euler;

    const LEVEL: [f32; 4] = [1.0, 0.0, 0.0, 0.0];

    fn hover() -> ForceInput {
        let p = DEADCAT_7IN;
        ForceInput {
            accel: [0.0, 0.0, -GRAVITY],
            invalid: false,
            attitude: LEVEL,
            thrust_fraction: p.mass * GRAVITY / p.max_thrust,
            altitude_up: 5.0,
            dt: 0.01,
        }
    }

    fn settle(x: ForceInput) -> ForceObserver {
        let mut o = ForceObserver::new(0.2);
        for _ in 0..400 {
            o.update(&DEADCAT_7IN, &x);
        }
        o
    }

    #[test]
    fn hover_reads_nothing() {
        let o = settle(hover());
        assert!(o.push().iter().all(|v| v.abs() < 1e-4) && (o.thrust_ratio() - 1.0).abs() < 1e-3, "{o:?}");
    }

    /// Hovering against a push: the aircraft leans so that thrust cancels
    /// it. The push must come back in world axes at any heading.
    #[test]
    fn a_push_is_recovered_in_world_axes() {
        for yaw in [0.0, 1.0, -2.5] {
            // 2 m/s² to the north, held by leaning south.
            let (lean, lift) = (libm::atanf(2.0 / GRAVITY), libm::hypotf(GRAVITY, 2.0));
            let (sy, cy) = libm::sincosf(yaw);
            let roll = libm::asinf(sy * libm::sinf(lean));
            let pitch = libm::atan2f(cy * libm::sinf(lean), libm::cosf(lean));
            let q = quat_from_euler([roll, pitch, yaw]);
            // Specific force in the world is push + thrust = [0, 0, -g].
            let r = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]));
            let f = r.inverse() * nalgebra::Vector3::new(0.0, 0.0, -GRAVITY);
            let p = DEADCAT_7IN;
            let o = settle(ForceInput {
                accel: [f.x, f.y, f.z],
                attitude: q,
                thrust_fraction: p.mass * lift / p.max_thrust,
                ..hover()
            });
            // The part along the thrust axis is not seen: 2·sin²(lean).
            let d = o.push();
            assert!((d[0] - 2.0).abs() < 0.1 && d[1].abs() < 0.02, "yaw {yaw}: {d:?}");
        }
    }

    #[test]
    fn a_wrong_thrust_figure_is_found_and_is_not_a_push() {
        for ratio in [0.7, 1.2] {
            let h = hover();
            let o = settle(ForceInput { thrust_fraction: h.thrust_fraction / ratio, ..h });
            assert!((o.thrust_ratio() - ratio).abs() < 0.01, "{ratio}: {o:?}");
            assert!(o.push().iter().all(|v| v.abs() < 1e-4), "{o:?}");
        }
    }

    #[test]
    fn learns_nothing_from_the_ground_or_from_bad_samples() {
        let odd = ForceInput { accel: [3.0, 0.0, -GRAVITY], thrust_fraction: 0.04, ..hover() };
        for x in [
            ForceInput { altitude_up: 0.0, ..odd },
            ForceInput { invalid: true, ..odd },
            ForceInput { accel: [f32::NAN, 0.0, 0.0], ..odd },
        ] {
            let o = settle(x);
            assert!(o.push() == [0.0; 3] && o.thrust_ratio() == 1.0, "{o:?}");
        }
    }
}
