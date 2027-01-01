//! The known airframes, one file each.
//!
//! To add a frame: copy a file, fill in the figures, add it to `ALL`. To fly
//! it, point `FLIGHT_AIRFRAME` and `FLIGHT_TUNING` in `main.rs` at it. The
//! simulator selects by name (`PLANT=<name>`, or `airframe = "<name>"` in a
//! sim-eval scenario).

#![allow(dead_code)]

use crate::airframe::Airframe;
use crate::control::stack::Tuning;

pub mod deadcat_7in;
pub mod racer_5in;

pub const DEADCAT_7IN: Airframe = deadcat_7in::AIRFRAME;
pub const RACER_5IN: Airframe = racer_5in::AIRFRAME;

pub const ALL: &[Airframe] = &[RACER_5IN, DEADCAT_7IN];

/// Look an airframe up by name or unambiguous prefix. "default" is the one
/// the sim baselines are blessed against.
pub fn find(name: &str) -> Option<Airframe> {
    if name == "default" {
        return Some(RACER_5IN);
    }
    if let Some(a) = ALL.iter().find(|a| a.name == name) {
        return Some(*a);
    }
    let mut matches = ALL.iter().filter(|a| !name.is_empty() && a.name.starts_with(name));
    match (matches.next(), matches.next()) {
        (Some(a), None) => Some(*a),
        _ => None,
    }
}

/// Tunings fitted to an airframe, by name. "base" is always there.
pub fn tuning(airframe: &Airframe, name: &str) -> Option<Tuning> {
    let fitted: &[(&str, Tuning)] = match airframe.name {
        "deadcat_7in" => deadcat_7in::TUNINGS,
        _ => &[],
    };
    fitted
        .iter()
        .find(|(n, _)| *n == name)
        .map(|(_, t)| *t)
        .or((name == "base").then_some(Tuning::BASE))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::mixer::QUAD_X;

    #[test]
    fn every_airframe_is_valid_and_uniquely_named() {
        for (i, a) in ALL.iter().enumerate() {
            assert_eq!(a.validate(), Ok(()), "{}", a.name);
            assert!(ALL[i + 1..].iter().all(|b| b.name != a.name), "duplicate {}", a.name);
            assert_eq!(find(a.name).unwrap().name, a.name);
        }
    }

    #[test]
    fn find_accepts_prefixes_and_rejects_unknowns() {
        assert_eq!(find("deadcat").unwrap().name, "deadcat_7in");
        assert_eq!(find("default").unwrap().name, "racer_5in");
        assert!(find("").is_none());
        assert!(find("hexacopter").is_none());
    }

    /// Bit-exact, because the committed baselines depend on it.
    #[test]
    fn symmetric_airframe_mixer_is_exactly_quad_x() {
        assert_eq!(RACER_5IN.mixer().mix, QUAD_X.mix);
    }

    #[test]
    fn hover_throttle_balances_weight() {
        for a in ALL {
            let lift = a.thrust_frac(a.speed_curve.speed(a.hover_throttle())) * a.max_thrust;
            let weight = a.mass * crate::airframe::GRAVITY;
            assert!((lift / weight - 1.0).abs() < 1e-5, "{}: {lift} vs {weight}", a.name);
        }
    }

    #[test]
    fn speed_curve_inverts() {
        for a in ALL {
            for k in 1..=100 {
                let d = k as f32 / 100.0;
                let back = a.speed_curve.throttle(a.speed_curve.speed(d));
                assert!((back - d).abs() < 1e-4, "{} at {d}: {back}", a.name);
            }
        }
    }

    #[test]
    fn validate_names_the_likely_mistakes() {
        let base = DEADCAT_7IN;
        let cases: [(Airframe, &str); 5] = [
            (Airframe { mass: 0.0, ..base }, "mass"),
            (Airframe { max_thrust: 5.0, ..base }, "max_thrust"),
            (Airframe { pole_pairs: 0, ..base }, "pole_pairs"),
            (Airframe { spin_ccw: [true; 4], ..base }, "spin_ccw"),
            (
                // Betaflight-style order with front-right first.
                Airframe {
                    motor_xy: [base.motor_xy[1], base.motor_xy[0], base.motor_xy[3], base.motor_xy[2]],
                    ..base
                },
                "motor_xy",
            ),
        ];
        for (a, field) in cases {
            let e = a.validate().expect_err(field);
            assert!(e.starts_with(field), "expected {field}, got {e}");
        }
    }
}
