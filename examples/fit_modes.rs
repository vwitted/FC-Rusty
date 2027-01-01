// fit_modes: frame resonances from taps.
//
//   cargo run --release --example fit_modes --no-default-features \
//        --target <host triple> -- tap.log [point ...]
//
// `tap.log` is defmt-print's output from the imu-capture build in tap mode
// (scripts/imu-capture.sh tap). Points name the places tapped, in order, one
// per capture; give a count to repeat one: `M1:5 M2:5 centre:5`.
//
// Prints the strongest tones of each tap as the gyro saw them, then the
// frequencies that recur, which are the frame's.

use fc_rusty::airframes;
use fc_rusty::imu_capture::{mode_peaks, parse_line, Counts, Line, Peak, GYRO_LSB_PER_DPS, TAP_LEN};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(path) = args.first() else {
        eprintln!("usage: fit_modes <dump> [point[:count] ...]");
        std::process::exit(2);
    };
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("cannot read {path}: {e}"));
    let mut names: Vec<String> = Vec::new();
    for a in &args[1..] {
        let (name, count) = a.split_once(':').map_or((a.as_str(), 1), |(n, c)| {
            (n, c.parse().unwrap_or_else(|_| panic!("'{a}': expected point:count")))
        });
        names.extend(std::iter::repeat_n(name.to_string(), count));
    }

    let mut taps: Vec<(u32, f32, Vec<Counts>)> = Vec::new();
    for line in String::from_utf8_lossy(&bytes).lines() {
        match parse_line(line) {
            Some(Line::Run { swing: true, .. }) => {
                eprintln!("this is a swing capture: use fit_inertia");
                std::process::exit(1);
            }
            Some(Line::Run { number, fs_hz, .. }) => taps.push((number, fs_hz, Vec::new())),
            Some(Line::Samples { first, samples }) => {
                if let Some((_, _, x)) = taps.last_mut().filter(|t| t.2.len() == first as usize) {
                    x.extend(samples);
                }
            }
            None => {}
        }
    }
    if taps.is_empty() {
        eprintln!("no captures in {path}");
        std::process::exit(1);
    }
    if !names.is_empty() && names.len() != taps.len() {
        eprintln!("{} captures but {} points named", taps.len(), names.len());
        std::process::exit(2);
    }

    println!("gyro, all axes: frequency Hz (size deg/s RMS, Q; a Q near f/3 or more is at the limit of the capture)");
    let mut all: Vec<(usize, Peak)> = Vec::new();
    for (k, (number, fs, x)) in taps.iter().enumerate() {
        let name = names.get(k).map_or("", |s| s.as_str());
        if x.len() != TAP_LEN {
            println!("  tap {number:<3} {name:<10} incomplete ({} of {TAP_LEN} samples), skipped", x.len());
            continue;
        }
        let axis: [Vec<f32>; 3] =
            core::array::from_fn(|a| x.iter().map(|s| s[a] as f32 / GYRO_LSB_PER_DPS).collect());
        let peaks = mode_peaks(&[&axis[0], &axis[1], &axis[2]], *fs);
        let text: Vec<String> = peaks
            .iter()
            .filter(|p| p.size > 0.0)
            .map(|p| format!("{:5.0} ({:.1}, {:.0})", p.hz, p.size, p.q))
            .collect();
        let clipped = x.iter().flatten().filter(|v| v.unsigned_abs() >= 32_700).count();
        let note = if clipped > 0 { "  CLIPPED: tap more gently" } else { "" };
        println!("  tap {number:<3} {name:<10} {}{note}", text.join("  "));
        all.extend(peaks.iter().filter(|p| p.size > 0.0).map(|p| (k, *p)));
    }

    // Peaks within 5 % of each other, in different taps, are one mode.
    all.sort_by(|a, b| a.1.hz.total_cmp(&b.1.hz));
    let mut groups: Vec<Vec<(usize, Peak)>> = Vec::new();
    for p in all {
        match groups.last_mut().filter(|g| p.1.hz < 1.05 * g[0].1.hz) {
            Some(g) => g.push(p),
            None => groups.push(vec![p]),
        }
    }
    let used = taps.iter().filter(|t| t.2.len() == TAP_LEN).count();
    let mut modes: Vec<(usize, f32, f32, f32)> = groups
        .iter()
        .map(|g| {
            let mut seen: Vec<usize> = g.iter().map(|p| p.0).collect();
            seen.dedup();
            seen.sort_unstable();
            seen.dedup();
            let weight: f32 = g.iter().map(|p| p.1.size).sum();
            let mean = |f: fn(&Peak) -> f32| g.iter().map(|p| f(&p.1) * p.1.size).sum::<f32>() / weight;
            (seen.len(), mean(|p| p.hz), mean(|p| p.q), g.iter().map(|p| p.1.size).fold(0.0, f32::max))
        })
        .filter(|m| m.0 * 4 >= used.max(4))
        .collect();
    modes.sort_by(|a, b| b.3.total_cmp(&a.3));
    println!("\nin a quarter of the taps or more, strongest first:");
    if modes.is_empty() {
        println!("  none: tap harder, or check that the frame hangs free");
    }
    for (n, hz, q, size) in &modes {
        println!("  {hz:5.0} Hz   Q {q:4.1}   up to {size:5.1} deg/s   in {n} of {used} taps");
    }

    // Where a rotor excites them.
    let plant = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    if let Some(p) = airframes::find(&plant) {
        let turns = |throttle: f32| p.speed_curve.speed(throttle) * p.max_speed / (2.0 * std::f32::consts::PI);
        println!(
            "\n{}: one turn of a rotor is {:.0} Hz in hover, {:.0} at 50 % throttle, {:.0} at full.",
            p.name, turns(p.hover_throttle()), turns(0.5), turns(1.0)
        );
        println!("A mode there is excited in flight. For the sim: RotorVibration.mode = (Hz, Q).");
    }
}
