// inner_compare.rs — inner loops side by side on one airframe.
//
// The question is which inner loop to fly, so every candidate gets the same
// flights, and the flights include what the tuner never sees: an aircraft
// that differs from its description, in combinations.
//
//   cargo run --release --example inner_compare --no-default-features \
//        --target $(rustc -vV | sed -n 's/^host: //p') -- <tuning>...
//   PLANT=<airframe>   default deadcat_7in
//   ANGLE_KP=<1/s>     fly angle-P instead of each tuning's attitude option.
//                      The attitude MPC takes over a second to roll 20
//                      degrees, which hides how fast an inner loop is.
//
//   LIVE_ID=1          let INDI use control::online_id's estimates.
//
// Tunings are names from src/airframes/<frame>.rs. Two tables: named
// conditions, and a grid of model errors. These close the loop on true
// attitude; for the estimator in the loop, run
//   sim_eval --suite sim/scenarios --airframe <name> --tuning <name>

use fc_rusty::airframe::Airframe;
use fc_rusty::airframes;
use fc_rusty::control::stack::{AnglePTuning, AttitudeKind, Tuning};
use fc_rusty::sim::conditions::*;
use fc_rusty::sim::degrade::Degradation;
use fc_rusty::sim::harness::{run_case, AttitudeStep, HarnessCfg, TracePoint};

const SEEDS: u64 = 4;

#[derive(Default, Clone, Copy)]
struct Result {
    /// Largest attitude error after the event, deg.
    peak: f32,
    /// RMS attitude error, deg.
    rms: f32,
    /// Body roll-rate RMS in the last half second, deg/s: oscillation.
    residual: f32,
    /// Fraction of steps with a motor on a limit.
    rail: f32,
    /// Fast motor command activity, % of full throttle.
    chatter: f32,
    failed: u32,
}

fn fly(cfg: &HarnessCfg, tun: &Tuning, from_s: f32) -> Result {
    let mut r = Result::default();
    for seed in 1..=SEEDS {
        let (mut late, mut n, mut peak, mut sum, mut all) = (0.0f64, 0u32, 0.0f32, 0.0f64, 0u32);
        let end = cfg.total_s - 0.5;
        let mut see = |p: TracePoint| {
            if p.t > end {
                late += (p.roll_rate * p.roll_rate) as f64;
                n += 1;
            }
            if p.t > from_s {
                let want = if p.t >= cfg.cmd.at_s && p.t < cfg.cmd.return_at_s {
                    [cfg.cmd.roll_deg, cfg.cmd.pitch_deg]
                } else {
                    [0.0; 2]
                };
                let e = ((p.roll - want[0]).powi(2) + (p.pitch - want[1]).powi(2)).sqrt();
                peak = peak.max(e);
                sum += (e * e) as f64;
                all += 1;
            }
        };
        let m = run_case(cfg, tun, Degradation::none(), seed, Some(&mut see));
        if m.failed_at.is_some() {
            r.failed += 1;
            continue;
        }
        r.peak = r.peak.max(peak);
        r.rms += (sum / all.max(1) as f64).sqrt() as f32 / SEEDS as f32;
        r.residual = r.residual.max((late / n.max(1) as f64).sqrt() as f32);
        r.rail += m.air_frac / SEEDS as f32;
        r.chatter += 100.0 * m.chatter / SEEDS as f32;
    }
    r
}

fn show(r: &Result) -> String {
    if r.failed > 0 {
        format!("{:>33}", format!("{}/{SEEDS} lost", r.failed))
    } else {
        format!("{:>7.2} {:>6.2} {:>6.2} {:>5.1} {:>5.2}", r.peak, r.rms, r.residual, r.rail * 100.0, r.chatter)
    }
}

/// Time to 90 % of a 20 degree roll step, ms.
fn rise(cfg: &HarnessCfg, tun: &Tuning) -> f32 {
    let mut at = f32::NAN;
    run_case(cfg, tun, Degradation::none(), 1, Some(&mut |p: TracePoint| {
        if at.is_nan() && p.t > cfg.cmd.at_s && p.roll > 0.9 * cfg.cmd.roll_deg {
            at = (p.t - cfg.cmd.at_s) * 1e3;
        }
    }));
    at
}

fn main() {
    let name = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    let frame = airframes::find(&name).unwrap_or_else(|| panic!("PLANT={name}: unknown airframe"));
    let names: Vec<String> = std::env::args().skip(1).collect();
    assert!(!names.is_empty(), "name the tunings to compare");
    let tunings: Vec<Tuning> = names
        .iter()
        .map(|n| airframes::tuning(&frame, n).unwrap_or_else(|| panic!("{}: no tuning '{n}'", frame.name)))
        .map(|mut t| {
            t.live_id = std::env::var("LIVE_ID").is_ok();
            if let Some(kp) = std::env::var("ANGLE_KP").ok().and_then(|v| v.parse().ok()) {
                t.stack.attitude = AttitudeKind::AngleP;
                t.angle_p = AnglePTuning { kp, max_rate_dps: 300.0 };
            }
            t
        })
        .collect();

    let calm = HarnessCfg {
        total_s: 5.0,
        trace_every_step: true,
        disturb_ms: 20.0,
        ..HarnessCfg::firmware_rates(frame)
    };
    // DShot frame plus ESC update.
    const DELAY: usize = 3;
    let calm = HarnessCfg {
        conditions: Conditions { command_delay: DELAY, ..Conditions::CALM },
        ..calm
    };
    let with = |c: Conditions| HarnessCfg {
        conditions: Conditions { command_delay: DELAY, ..c },
        ..calm
    };
    let push = |axis: usize, rad_s2: f32| {
        let mut t = [0.0; 3];
        t[axis] = rad_s2 * frame.inertia[axis];
        Conditions { torque_step: (3.0, t), ..Conditions::CALM }
    };
    let step = AttitudeStep { at_s: 3.0, roll_deg: 20.0, pitch_deg: 0.0, return_at_s: 5.0 };
    let vib = RotorVibration { amp_dps: 3.0, second: 0.5, mode: (110.0, 5.0) };
    let prop = |s: f32| Conditions { prop_scale: [1.0, 1.0, s, 1.0], ..Conditions::CALM };
    let loss = |loss, dead| Conditions { telemetry: TelemetryFault { loss, dead }, ..Conditions::CALM };
    let low = Battery { open_circuit: 0.88, sag_at_full: 0.15 };

    println!("{}: columns are peak deg, rms deg, residual roll rate deg/s, % of time on a motor limit, chatter %", frame.name);
    print!("{:<30}", "");
    names.iter().for_each(|n| print!(" |{n:>33}"));
    println!();
    let row = |label: &str, cfg: &HarnessCfg| {
        // In parallel: each flight is independent.
        let cells: Vec<Result> = std::thread::scope(|s| {
            let hs: Vec<_> = tunings.iter().map(|t| s.spawn(move || fly(cfg, t, 2.9))).collect();
            hs.into_iter().map(|h| h.join().unwrap()).collect()
        });
        print!("{label:<30}");
        cells.iter().for_each(|c| print!(" |{}", show(c)));
        println!();
        cells
    };

    row("calm", &calm);
    row("20 deg roll step", &HarnessCfg { cmd: step, total_s: 7.0, ..calm });
    print!("{:<30}", "  90 % rise time, ms");
    for t in &tunings {
        print!(" |{:>33.0}", rise(&HarnessCfg { cmd: step, total_s: 7.0, ..calm }, t));
    }
    println!();
    row("torque step, roll 30 rad/s2", &with(push(0, 30.0)));
    row("torque step, pitch 30 rad/s2", &with(push(1, 30.0)));
    row("rotor vibration, 110 Hz mode", &with(Conditions { vibration: vib, ..Conditions::CALM }));
    row("prop at 75 % thrust", &with(prop(0.75)));
    row("battery at 20 %", &with(Conditions { battery: low, ..Conditions::CALM }));
    row("telemetry 10 % lost", &with(loss(0.1, None)));
    row("telemetry dead on M2", &with(loss(0.0, Some(1))));

    println!("\nModel errors: the real aircraft relative to what the controllers were told,");
    println!("with a 30 rad/s2 roll torque step. 54 combinations.");
    let mut worst = vec![(Result::default(), String::new()); tunings.len()];
    let mut lost = vec![0u32; tunings.len()];
    let mut ringing = vec![0u32; tunings.len()];
    let mut grid = Vec::new();
    for mass in [0.7, 1.0, 1.3] {
        for inertia in [0.7, 1.0, 1.3] {
            for thrust in [0.8, 1.0, 1.2] {
                for tau in [0.7, 1.4] {
                    grid.push((mass, inertia, thrust, tau));
                }
            }
        }
    }
    let loaded = with(push(0, 30.0));
    for (k, t) in tunings.iter().enumerate() {
        let results: Vec<Result> = std::thread::scope(|s| {
            let hs: Vec<_> = grid
                .chunks(grid.len().div_ceil(4))
                .map(|c| {
                    let loaded = &loaded;
                    s.spawn(move || {
                        c.iter()
                            .map(|&(mass, inertia, thrust, tau)| {
                                let plant = Airframe {
                                    mass: frame.mass * mass,
                                    inertia: frame.inertia.map(|i| i * inertia),
                                    max_thrust: frame.max_thrust * thrust,
                                    motor_tau: frame.motor_tau.map(|t| t * tau),
                                    ..frame
                                };
                                let c = HarnessCfg { plant, ..*loaded };
                                fly(&c, t, 2.9)
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            hs.into_iter().flat_map(|h| h.join().unwrap()).collect()
        });
        for (r, g) in results.iter().zip(&grid) {
            if r.failed > 0 {
                lost[k] += 1;
            } else {
                ringing[k] += (r.residual > 3.0) as u32;
                if r.peak > worst[k].0.peak {
                    worst[k] = (*r, format!("mass {} inertia {} thrust {} lag {}", g.0, g.1, g.2, g.3));
                }
            }
        }
    }
    for (k, n) in names.iter().enumerate() {
        println!(
            "{n:<12} lost {:>2}/{}  oscillating (> 3 deg/s) {:>2}  worst peak {:.2} deg at {}",
            lost[k], grid.len(), ringing[k], worst[k].0.peak, worst[k].1
        );
    }
}
