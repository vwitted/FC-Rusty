// fit_inertia: moments of inertia from swings on two strings.
//
//   cargo run --release --example fit_inertia --no-default-features \
//        --target <host triple> -- swing.log --mass 0.812 \
//        --length 1.20 --separation 0.30
//
// `swing.log` is defmt-print's output from the imu-capture build in swing
// mode (scripts/imu-capture.sh swing). Mass in kg as hung, string length and
// separation in metres. Give a length or separation per capture, separated
// by commas, if it changed between them.

use fc_rusty::airframes;
use fc_rusty::imu_capture::{
    inertia_from_swing, parse_line, swing_period, Line, GYRO_LSB_PER_DPS, SWING_LEN,
};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let value = |name: &str| -> Option<Vec<f32>> {
        let i = args.iter().position(|a| a == name)?;
        let text = args.get(i + 1)?;
        let v: Option<Vec<f32>> = text.split(',').map(|x| x.trim().parse().ok()).collect();
        Some(v.filter(|v| v.iter().all(|x| *x > 0.0)).unwrap_or_else(|| panic!("{name}: '{text}'")))
    };
    let (Some(path), Some(mass), Some(length), Some(gap)) = (
        args.first().filter(|a| !a.starts_with("--")),
        value("--mass"),
        value("--length"),
        value("--separation"),
    ) else {
        eprintln!("usage: fit_inertia <dump> --mass <kg> --length <m> --separation <m>");
        std::process::exit(2);
    };
    // The commonest slips are centimetres and grams.
    if mass[0] > 20.0 || length.iter().any(|&l| !(0.2..=5.0).contains(&l)) || gap.iter().any(|&d| !(0.03..=1.0).contains(&d)) {
        eprintln!("mass in kg, length and separation in metres, please");
        std::process::exit(2);
    }
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("cannot read {path}: {e}"));
    let mut runs: Vec<(u32, f32, Vec<[f32; 3]>)> = Vec::new();
    for line in String::from_utf8_lossy(&bytes).lines() {
        match parse_line(line) {
            Some(Line::Run { swing: false, .. }) => {
                eprintln!("this is a tap capture: use fit_modes");
                std::process::exit(1);
            }
            Some(Line::Run { number, fs_hz, .. }) => runs.push((number, fs_hz, Vec::new())),
            Some(Line::Samples { first, samples }) => {
                if let Some((_, _, x)) = runs.last_mut().filter(|r| r.2.len() == first as usize) {
                    x.extend(samples.map(|s| [0, 1, 2].map(|a| s[a] as f32 / GYRO_LSB_PER_DPS)));
                }
            }
            None => {}
        }
    }
    if runs.is_empty() {
        eprintln!("no captures in {path}");
        std::process::exit(1);
    }
    for (name, v) in [("--length", &length), ("--separation", &gap)] {
        if v.len() != 1 && v.len() != runs.len() {
            eprintln!("{name}: {} values for {} captures", v.len(), runs.len());
            std::process::exit(2);
        }
    }

    let plant = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    let model = airframes::find(&plant).unwrap_or_else(|| panic!("no airframe '{plant}'"));
    let mut found: [Vec<f32>; 3] = [vec![], vec![], vec![]];
    let axes = ["roll", "pitch", "yaw"];
    for (k, (number, fs, x)) in runs.iter().enumerate() {
        let (l, d) = (length[k.min(length.len() - 1)], gap[k.min(gap.len() - 1)]);
        if x.len() < SWING_LEN / 2 {
            println!("swing {number}: incomplete ({} of {SWING_LEN} samples), skipped", x.len());
            continue;
        }
        let Some(s) = swing_period(x, *fs) else {
            println!("swing {number}: fewer than five swings, skipped");
            continue;
        };
        let i = inertia_from_swing(mass[0], d, l, s.period_s);
        println!(
            "swing {number}: {:<5} period {:.4} s (±{:.4}) over {} swings, {:.0} deg   I = {i:.5} kg·m²",
            axes[s.axis], s.period_s, s.error_s, s.swings, s.amplitude_deg
        );
        if s.amplitude_deg > 20.0 {
            println!("          twisted too far: the formula holds to about 20 deg. Repeat it");
        }
        if s.purity < 0.8 {
            println!("          it also turned about other axes ({:.0} % about this one): level it and repeat", 100.0 * s.purity);
        }
        if s.error_s > 0.01 * s.period_s {
            println!("          uneven period: it swayed or touched something. Repeat it");
        }
        found[s.axis].push(i);
    }
    println!();
    for a in 0..3 {
        let v = &found[a];
        if v.is_empty() {
            println!("{:<5} no result: hang the frame with that axis vertical", axes[a]);
            continue;
        }
        let mean = v.iter().sum::<f32>() / v.len() as f32;
        let (lo, hi) = v.iter().fold((f32::MAX, 0.0f32), |(l, h), &i| (l.min(i), h.max(i)));
        println!(
            "{:<5} {mean:.5} kg·m²  from {} swing(s), spread {:.1} %;  {} has {:.5}  ({:.2} times)",
            axes[a], v.len(), 100.0 * (hi - lo) / mean, model.name, model.inertia[a], mean / model.inertia[a]
        );
    }
    println!(
        "\nThe separation counts twice and its error doubles. The centre of gravity must hang\n\
         midway between the strings, or the frame would not hang level."
    );
}
