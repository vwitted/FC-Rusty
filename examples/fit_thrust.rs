// fit_thrust: thrust per rotor speed from a scale.
//
//   cargo run --release --example fit_thrust --no-default-features \
//        --target <host triple> -- thrust.log 2410,2275,2120,...
//
// `thrust.log` is defmt-print's output from the thrust capture
// (scripts/thrust-capture.sh). Then the scale's reading in grams for each
// hold, in order, the stopped ones at both ends included. They may fall with
// thrust (aircraft upright) or rise (upside down).

use fc_rusty::airframe::GRAVITY;
use fc_rusty::airframes;
use fc_rusty::plant_capture::{fit_thrust, parse_thrust_line, ThrustHold};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(path), Some(grams)) = (args.first(), args.get(1)) else {
        eprintln!("usage: fit_thrust <dump> <grams,grams,...>");
        std::process::exit(2);
    };
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("cannot read {path}: {e}"));
    let holds: Vec<ThrustHold> =
        String::from_utf8_lossy(&bytes).lines().filter_map(parse_thrust_line).collect();
    let grams: Vec<f32> = grams
        .split(',')
        .map(|g| g.trim().parse().unwrap_or_else(|_| panic!("'{g}' is not a number of grams")))
        .collect();
    if holds.is_empty() {
        eprintln!("no THRUST lines in {path}");
        std::process::exit(1);
    }
    if holds.iter().enumerate().any(|(i, h)| h.index != i) {
        eprintln!("the log holds more than one run, or has lines missing");
        std::process::exit(1);
    }
    if grams.len() != holds.len() {
        eprintln!("{} holds in the log, {} readings given", holds.len(), grams.len());
        std::process::exit(2);
    }
    let plant = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    let model = airframes::find(&plant).unwrap_or_else(|| panic!("no airframe '{plant}'"));

    // The empty reading may drift, so it is taken on a line between the
    // stopped holds on either side.
    let stopped: Vec<usize> = (0..holds.len()).filter(|&i| holds[i].pct == 0).collect();
    let (Some(&a), Some(&b)) = (stopped.first(), stopped.last()) else {
        eprintln!("no stopped hold to weigh against");
        std::process::exit(1);
    };
    let empty = |i: usize| {
        if a == b { grams[a] } else {
            grams[a] + (grams[b] - grams[a]) * (i as f32 - a as f32) / (b - a) as f32
        }
    };
    let change: f32 = (0..holds.len()).map(|i| grams[i] - empty(i)).sum();
    let sign = change.signum();
    println!(
        "{}: the scale {} with thrust. Empty {:.0} g before, {:.0} g after.",
        model.name, if sign < 0.0 { "falls" } else { "rises" }, grams[a], grams[b]
    );

    let mech = |h: &ThrustHold| h.speed.map(|w| w / model.pole_pairs as f32);
    let rows: Vec<(f32, f32)> = holds
        .iter()
        .enumerate()
        .map(|(i, h)| {
            let sum: f32 = mech(h).iter().map(|w| w * w).sum();
            (sum, sign * (grams[i] - empty(i)) * 1e-3 * GRAVITY)
        })
        .collect();
    let Some(fit) = fit_thrust(&rows) else {
        eprintln!("not enough holds with thrust at different speeds");
        std::process::exit(1);
    };
    println!("\n  throttle   rpm M1    M2    M3    M4    thrust N   fit N");
    for (h, (x, y)) in holds.iter().zip(&rows).filter(|(h, _)| h.pct > 0) {
        let rpm = mech(h).map(|w| w * 60.0 / (2.0 * std::f32::consts::PI));
        println!(
            "  {:>5} %   {:6.0} {:5.0} {:5.0} {:5.0}   {y:8.2} {:8.2}",
            h.pct, rpm[0], rpm[1], rpm[2], rpm[3], fit.k * x
        );
    }
    let max = 4.0 * fit.k * model.max_speed * model.max_speed;
    let largest = rows.iter().map(|r| r.1).fold(0.0, f32::max);
    println!("\nthrust = {:.3e} N per (rad/s)² per motor; RMS error {:.2} N ({:.1} % of the largest)", fit.k, fit.residual, 100.0 * fit.residual / largest);
    println!("max_thrust: {max:.1}   ({} has {:.1}; {:.2} times)", model.name, model.max_thrust, max / model.max_thrust);
    let measured = fc_rusty::airframe::Airframe { max_thrust: max, ..model };
    println!(
        "hover throttle with it: {:.3}   (now {:.3}), at {} kg",
        measured.hover_throttle(), model.hover_throttle(), model.mass
    );
    if (fit.exponent - 2.0).abs() > 0.25 {
        println!(
            "\nWARNING: thrust went as speed to the power {:.2}, not 2. Something else pressed on the\n\
             scale: the wash on its platform, a strap, or the frame touching. Do not use this result.",
            fit.exponent
        );
    }
    if fit.residual > 0.05 * largest {
        println!("\nWARNING: the readings scatter. Check their order, and repeat.");
    }
    println!(
        "\nmax_thrust is for the file's max_speed ({:.0} rpm), which the aircraft never reaches on\n\
         this bench. The controllers use the two together, so it need not.",
        model.max_speed * 60.0 / (2.0 * std::f32::consts::PI)
    );
}
