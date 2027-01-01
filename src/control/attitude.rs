//! Tilt-prioritised attitude law.
//!
//! Splits the attitude error into the tilt (where the thrust points) and
//! the heading, and corrects them separately. Tilt decides where the
//! aircraft goes and roll and pitch have the authority to fix it quickly;
//! yaw has about a tenth of that and matters less. A single rotation from
//! the present attitude to the target would mix them, and a large heading
//! error would swing the thrust away from where it is needed.
//!
//! Brescianini and D'Andrea (2018); Sun et al. 2022 (arXiv 2109.01365)
//! eq. 25-28, written here as a rate command for the inner loop.
//!
//! World NED, body FRD. Quaternions are body-to-world, [w, x, y, z].

#![allow(dead_code)]

const PI: f32 = core::f32::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TiltTuning {
    /// Tilt error to roll/pitch rate, 1/s.
    pub tilt_gain: f32,
    /// Heading error to yaw rate, 1/s.
    pub yaw_gain: f32,
    /// Bound on the combined roll/pitch rate, rad/s. Keeps the aircraft
    /// from turning faster than the attitude estimate can follow.
    pub max_tilt_rate: f32,
    /// Bound on the yaw rate, rad/s, feedforward included.
    pub max_yaw_rate: f32,
}

impl TiltTuning {
    /// Starting values: a quarter of `IndiTuning::BASE`'s rate gains.
    pub const BASE: TiltTuning = TiltTuning {
        tilt_gain: 8.0,
        yaw_gain: 3.0,
        max_tilt_rate: 200.0 * PI / 180.0,
        max_yaw_rate: 200.0 * PI / 180.0,
    };
}

/// What to hold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeTarget {
    pub q: [f32; 4],
    /// Rate at which the heading should be turning, rad/s about world down,
    /// positive clockwise from above.
    pub yaw_rate: f32,
    /// Rate at which the thrust direction should be turning: an angular
    /// velocity in world axes, rad/s.
    pub swing: [f32; 3],
}

impl AttitudeTarget {
    pub const LEVEL: AttitudeTarget = AttitudeTarget { q: [1.0, 0.0, 0.0, 0.0], yaw_rate: 0.0, swing: [0.0; 3] };

    /// From [roll, pitch, yaw], rad, in the 3-2-1 order of conventions.rs.
    pub fn from_euler(angles: [f32; 3], yaw_rate: f32) -> Self {
        Self { q: quat_from_euler(angles), yaw_rate, swing: [0.0; 3] }
    }
}

pub fn quat_from_euler([roll, pitch, yaw]: [f32; 3]) -> [f32; 4] {
    let (sr, cr) = libm::sincosf(0.5 * roll);
    let (sp, cp) = libm::sincosf(0.5 * pitch);
    let (sy, cy) = libm::sincosf(0.5 * yaw);
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

/// Conjugate of `a` times `b`: the rotation from `a` to `b`, in `a`'s frame.
fn between(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw + ax * bx + ay * by + az * bz,
        aw * bx - ax * bw - ay * bz + az * by,
        aw * by + ax * bz - ay * bw - az * bx,
        aw * bz - ax * by + ay * bx - az * bw,
    ]
}

/// A world vector in body axes.
fn into_body([w, x, y, z]: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    [
        (1.0 - 2.0 * (y * y + z * z)) * v[0] + 2.0 * (x * y + w * z) * v[1] + 2.0 * (x * z - w * y) * v[2],
        2.0 * (x * y - w * z) * v[0] + (1.0 - 2.0 * (x * x + z * z)) * v[1] + 2.0 * (y * z + w * x) * v[2],
        2.0 * (x * z + w * y) * v[0] + 2.0 * (y * z - w * x) * v[1] + (1.0 - 2.0 * (x * x + y * y)) * v[2],
    ]
}

impl TiltTuning {
    /// Body rates [roll, pitch, yaw], rad/s, that take attitude `q` to
    /// `target`.
    pub fn rates(&self, target: &AttitudeTarget, q: [f32; 4]) -> [f32; 3] {
        let [w, x, y, z] = between(q, target.q);

        // Where the target's z axis lies, in body axes. Turning ours onto it
        // is the tilt error: about (-d_y, d_x, 0), through the angle between.
        let d = [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)];
        let sin = libm::sqrtf(d[0] * d[0] + d[1] * d[1]);
        let angle = libm::atan2f(sin, d[2]);
        let (ax, ay) = if sin > 1e-6 {
            (-d[1] / sin, d[0] / sin)
        } else {
            // Aligned, or exactly upside down, where every axis is as good:
            // roll.
            (1.0, 0.0)
        };
        let speed = (self.tilt_gain * angle).min(self.max_tilt_rate);

        // What is left once the tilt is removed is a turn about z. Close to
        // upside down it is not defined, so it fades out with cos²(tilt/2).
        let c2 = w * w + z * z;
        let heading = if c2 > 1e-6 { wrap_pi(2.0 * libm::atan2f(z, w)) * c2 } else { 0.0 };

        // A steady turn about world down is a mix of body rates when banked.
        let [sn, se, sd] = target.swing;
        let feed = into_body(q, [sn, se, sd + target.yaw_rate]);
        let yaw = (self.yaw_gain * heading + feed[2]).clamp(-self.max_yaw_rate, self.max_yaw_rate);
        [speed * ax + feed[0], speed * ay + feed[1], yaw]
    }
}

fn wrap_pi(a: f32) -> f32 {
    if a > PI {
        a - 2.0 * PI
    } else if a < -PI {
        a + 2.0 * PI
    } else {
        a
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Quaternion, UnitQuaternion, Vector3};

    const D2R: f32 = PI / 180.0;
    const T: TiltTuning = TiltTuning { max_tilt_rate: 100.0, max_yaw_rate: 100.0, ..TiltTuning::BASE };

    fn unit(q: [f32; 4]) -> UnitQuaternion<f32> {
        UnitQuaternion::from_quaternion(Quaternion::new(q[0], q[1], q[2], q[3]))
    }

    fn arr(q: UnitQuaternion<f32>) -> [f32; 4] {
        [q.w, q.i, q.j, q.k]
    }

    fn deg(r: f32, p: f32, y: f32) -> [f32; 4] {
        quat_from_euler([r * D2R, p * D2R, y * D2R])
    }

    fn rates(target: [f32; 4], q: [f32; 4]) -> [f32; 3] {
        T.rates(&AttitudeTarget { q: target, ..AttitudeTarget::LEVEL }, q)
    }

    #[test]
    fn euler_order_matches_the_rest_of_the_code() {
        let want = UnitQuaternion::from_euler_angles(0.3, -0.5, 2.0);
        assert!(unit(quat_from_euler([0.3, -0.5, 2.0])).angle_to(&want) < 1e-3);
    }

    /// Each axis alone: the error comes back as that axis, in proportion,
    /// whatever the heading.
    #[test]
    fn small_errors_act_on_their_own_axis() {
        for yaw in [0.0, 90.0, -170.0] {
            let q = deg(0.0, 0.0, yaw);
            let e = 5.0;
            let g = [T.tilt_gain, T.tilt_gain, T.yaw_gain];
            for (axis, target) in
                [deg(e, 0.0, yaw), deg(0.0, e, yaw), deg(0.0, 0.0, yaw + e)].into_iter().enumerate()
            {
                let r = rates(target, q);
                for i in 0..3 {
                    let want = if i == axis { g[i] * e * D2R } else { 0.0 };
                    assert!((r[i] - want).abs() < 2e-3, "yaw {yaw} axis {axis}: {r:?}");
                }
            }
        }
    }

    /// The point of the split: a large heading error leaves the tilt
    /// correction alone.
    #[test]
    fn heading_error_does_not_disturb_the_tilt() {
        let q = deg(20.0, -10.0, 0.0);
        for turn in [0.0, 60.0, 150.0, -120.0] {
            // The same thrust direction, turned about it.
            let about = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn * D2R);
            let r = rates(arr(unit(deg(0.0, 0.0, 0.0)) * about), q);
            let plain = rates(deg(0.0, 0.0, 0.0), q);
            assert!((r[0] - plain[0]).abs() < 1e-3 && (r[1] - plain[1]).abs() < 1e-3, "{turn}: {r:?}");
        }
    }

    #[test]
    fn heading_takes_the_short_way_round() {
        assert!(rates(deg(0.0, 0.0, -170.0), deg(0.0, 0.0, 170.0))[2] > 0.0);
        assert!(rates(deg(0.0, 0.0, 170.0), deg(0.0, 0.0, -170.0))[2] < 0.0);
        // q and -q are the same attitude.
        let (t, q) = (deg(10.0, 5.0, 30.0), deg(0.0, 0.0, 0.0));
        let (a, b) = (rates(t, q), rates(t.map(|v| -v), q));
        assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-4), "{a:?} {b:?}");
    }

    #[test]
    fn upside_down_is_finite_and_rolls_out() {
        for q in [[0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], deg(180.0, 0.0, 40.0), deg(179.9, 0.1, 0.0)] {
            let r = TiltTuning::BASE.rates(&AttitudeTarget::LEVEL, q);
            assert!(r.iter().all(|v| v.is_finite()), "{q:?}: {r:?}");
            let tilt = libm::sqrtf(r[0] * r[0] + r[1] * r[1]);
            assert!((tilt - TiltTuning::BASE.max_tilt_rate).abs() < 1e-3, "{q:?}: {r:?}");
        }
    }

    /// Integrating the commanded rates from any attitude reaches the target,
    /// and the tilt error never grows on the way.
    #[test]
    fn converges_from_anywhere_without_tilting_further() {
        let target = AttitudeTarget::from_euler([15.0 * D2R, -20.0 * D2R, 100.0 * D2R], 0.0);
        let down = |q: UnitQuaternion<f32>| q * Vector3::z();
        for start in [deg(0.0, 0.0, 0.0), deg(120.0, 0.0, -60.0), deg(-90.0, 60.0, 200.0), deg(178.0, 3.0, 0.0)] {
            let mut q = unit(start);
            let mut last = PI;
            for _ in 0..8000 {
                let r = TiltTuning::BASE.rates(&target, arr(q));
                q *= UnitQuaternion::from_scaled_axis(Vector3::from(r) * 0.0005);
                let tilt = down(q).angle(&down(unit(target.q)));
                assert!(tilt < last + 1e-3, "{start:?}: {last} -> {tilt}");
                last = tilt;
            }
            assert!(q.angle_to(&unit(target.q)) < 0.01, "{start:?}");
        }
    }

    /// Yawing while banked must turn the heading and keep the bank. Commanding
    /// body yaw alone would roll the aircraft out of it.
    #[test]
    fn a_banked_turn_keeps_its_bank() {
        let dt = 0.0005;
        let (mut yaw, mut q) = (0.0f32, unit(deg(30.0, 0.0, 0.0)));
        for _ in 0..4000 {
            let t = AttitudeTarget::from_euler([30.0 * D2R, 0.0, yaw], 1.0);
            q *= UnitQuaternion::from_scaled_axis(Vector3::from(T.rates(&t, arr(q))) * dt);
            yaw += dt;
        }
        let (r, p, y) = q.euler_angles();
        assert!((r / D2R - 30.0).abs() < 0.1 && p.abs() < 0.002 && (y - 2.0).abs() < 0.01, "{r} {p} {y}");
    }

    #[test]
    fn world_vectors_rotate_into_the_body() {
        for q in [deg(30.0, 0.0, 0.0), deg(10.0, -40.0, 120.0), deg(170.0, 20.0, -60.0)] {
            let want = unit(q).inverse() * Vector3::new(1.0, -2.0, 0.5);
            let got = into_body(q, [1.0, -2.0, 0.5]);
            assert!((Vector3::from(got) - want).norm() < 1e-4, "{q:?}");
        }
    }

    /// With the swing fed forward, a target that keeps turning is followed
    /// without lag.
    #[test]
    fn swing_removes_the_lag_behind_a_turning_target() {
        let dt = 0.0005;
        for feed in [false, true] {
            let mut q = unit(deg(0.0, 0.0, 0.0));
            let mut angle = 0.0f32;
            for _ in 0..1600 {
                let mut t = AttitudeTarget::from_euler([0.0, angle, 0.0], 0.0);
                if feed {
                    t.swing = [0.0, 0.6, 0.0];
                }
                q *= UnitQuaternion::from_scaled_axis(Vector3::from(T.rates(&t, arr(q))) * dt);
                angle += 0.6 * dt;
            }
            let lag = (angle - q.euler_angles().1) / D2R;
            assert!(if feed { lag.abs() < 0.1 } else { lag > 3.0 }, "feed {feed}: lag {lag}");
        }
    }
}
