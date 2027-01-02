// mpc_sweep: settings of the trajectory MPC, and control architectures.
//
//   cargo run --release --example mpc_sweep --no-default-features \
//        --target <host triple> -- stages | final
//   TRUTH=1   close the loop on true state
//
// `stages` varies one setting at a time on seeds 1-8. `final` compares
// architectures on seeds 101-116, which no setting was chosen on. Results
// and the decision: sim/MPC_SWEEP.md.
//
// Path error, m: RMS over the seeds and largest peak. Lost flights after.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use fc_rusty::airframe::Airframe;
use fc_rusty::airframes::{self, deadcat_7in};
use fc_rusty::control::stack::{PositionKind, Stack, Tuning};
use fc_rusty::control::trajectory::Path;
use fc_rusty::sim::conditions::{Battery, Conditions, PropWash};
use fc_rusty::sim::degrade::ChannelFault;
use fc_rusty::sim::est_eval::{run, EstParams, EstScenario};
use fc_rusty::sim::mag_sim::MagSimParams;
use fc_rusty::sim::sensors::WindParams;

struct Case {
    name: &'static str,
    sc: EstScenario,
}

fn base(frame: &Airframe) -> EstScenario {
    let mut sc = EstScenario {
        total_s: 25.0,
        start_alt: 30.0,
        plant: *frame,
        model: Some(*frame),
        conditions: Conditions { command_delay: 3, ..Conditions::CALM },
        mag: MagSimParams::PLACEHOLDER,
        control_on_truth: std::env::var("TRUTH").is_ok(),
        ..EstScenario::nominal()
    };
    sc.deg.gyro = ChannelFault { sigma: 1.0, bias: [0.5, -0.3, 0.2], ..ChannelFault::none() };
    sc.deg.accel = ChannelFault { sigma: 0.5, ..ChannelFault::none() };
    sc
}

fn circle(speed: f32) -> Option<Path> {
    Some(Path::Circle { radius: 10.0, speed })
}

fn eight(speed: f32) -> Option<Path> {
    Some(Path::Figure8 { size: 15.0, speed })
}

fn cases(frame: &Airframe, all: bool) -> Vec<Case> {
    let b = || base(frame);
    let mut v = vec![
        Case { name: "figure 8, 9 m/s", sc: EstScenario { path: eight(9.0), ..b() } },
        Case { name: "figure 8, 14 m/s *", sc: EstScenario { path: eight(14.0), ..b() } },
        Case { name: "circle, 10 m/s *", sc: EstScenario { path: circle(10.0), ..b() } },
    ];
    if !all {
        return v;
    }
    let mut gusts = WindParams { turb_sigma: [2.0, 2.0, 1.0], turb_tau_s: 1.0, n_gusts: 2, ..WindParams::OFF };
    gusts.gusts[0] = (8.0, 3.0, [7.0, 0.0, 0.0]);
    gusts.gusts[1] = (18.0, 2.0, [0.0, -8.0, 2.0]);
    let heavy = Airframe { mass: frame.mass * 1.3, ..*frame };
    let weak = Conditions { prop_scale: [0.75, 1.0, 1.0, 1.0], ..b().conditions };
    let flat = Conditions { battery: Battery { open_circuit: 0.88, sag_at_full: 0.15 }, ..b().conditions };
    let wash = Conditions { prop_wash: PropWash { sigma_nm: 0.05 }, ..b().conditions };
    let mut down = EstScenario { conditions: wash, n_alt_steps: 1, ..b() };
    down.alt_steps[0] = (5.0, 12.0);
    let mut steps = EstScenario { n_alt_steps: 2, ..b() };
    steps.alt_steps[0] = (5.0, 35.0);
    steps.alt_steps[1] = (15.0, 30.0);
    v.extend([
        Case { name: "circle, 8 m/s", sc: EstScenario { path: circle(8.0), ..b() } },
        Case { name: "circle, 11 m/s *", sc: EstScenario { path: circle(11.0), ..b() } },
        Case { name: "hold, height steps", sc: steps },
        Case { name: "hold, gusts", sc: EstScenario { wind: gusts, wind_ned: [3.0, 1.0, 0.0], ..b() } },
        Case { name: "figure 8 9 m/s, gusts", sc: EstScenario { path: eight(9.0), wind: gusts, ..b() } },
        Case { name: "figure 8 9 m/s, +30% mass", sc: EstScenario { path: eight(9.0), plant: heavy, ..b() } },
        Case { name: "figure 8 9 m/s, weak motor", sc: EstScenario { path: eight(9.0), conditions: weak, ..b() } },
        Case { name: "figure 8 9 m/s, battery 20%", sc: EstScenario { path: eight(9.0), conditions: flat, ..b() } },
        Case { name: "descent in prop wash", sc: down },
    ]);
    v
}

/// RMS, peak and losses for every (case, tuning).
fn fly(cases: &[Case], tunings: &[Tuning], seeds: std::ops::RangeInclusive<u64>) -> Vec<Vec<(f64, f32, u32)>> {
    let seeds: Vec<u64> = seeds.collect();
    let total = cases.len() * tunings.len() * seeds.len();
    let next = AtomicUsize::new(0);
    let sums = Mutex::new(vec![vec![(0.0f64, 0u64, 0.0f32, 0u32); tunings.len()]; cases.len()]);
    let p = EstParams::firmware();
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= total {
                    break;
                }
                let (rest, seed) = (i / seeds.len(), seeds[i % seeds.len()]);
                let (c, t) = (rest / tunings.len(), rest % tunings.len());
                let r = run(&cases[c].sc, &p, &tunings[t], seed);
                let cell = &mut sums.lock().unwrap()[c][t];
                if r.failed.is_some() {
                    cell.3 += 1;
                } else {
                    cell.0 += r.track_sq;
                    cell.1 += r.samples;
                    cell.2 = cell.2.max(r.track_err_max_m);
                }
            });
        }
    });
    let sums = sums.into_inner().unwrap();
    sums.iter().map(|row| row.iter().map(|c| ((c.0 / c.1.max(1) as f64).sqrt(), c.2, c.3)).collect()).collect()
}

fn table(cases: &[Case], named: &[(String, Tuning)], seeds: std::ops::RangeInclusive<u64>) {
    let tunings: Vec<Tuning> = named.iter().map(|n| n.1).collect();
    let r = fly(cases, &tunings, seeds);
    print!("| |");
    named.iter().for_each(|n| print!(" {} |", n.0));
    print!("\n|---|");
    named.iter().for_each(|_| print!("---|"));
    println!();
    for (c, row) in cases.iter().zip(&r) {
        print!("| {} |", c.name);
        for (rms, peak, lost) in row {
            let lost = if *lost > 0 { format!(", {lost} lost") } else { String::new() };
            print!(" {rms:.2} / {peak:.1}{lost} |");
        }
        println!();
    }
    println!();
}

fn main() {
    let frame = airframes::DEADCAT_7IN;
    let lqr = deadcat_7in::TUNING_INDI_LQR;
    let mpc = deadcat_7in::TUNING_INDI_MPC;
    let with = |f: &dyn Fn(&mut Tuning)| {
        let mut t = mpc;
        f(&mut t);
        t
    };
    match std::env::args().nth(1).as_deref() {
        Some("stages") => {
            let c = cases(&frame, false);
            println!("Horizon, 50 ms steps\n");
            let v: Vec<_> = [4, 8, 12, 20, 30, 40]
                .map(|n| (format!("{:.1} s", n as f32 * 0.05), with(&|t| t.flat.mpc.steps = n)))
                .into();
            table(&c, &v, 1..=8);
            println!("Step, 1 s horizon (each solved once per step)\n");
            // Costs are per step, so their sizes against the input's stay.
            let v: Vec<_> = [(40, 0.03), (20, 0.05), (10, 0.1)]
                .map(|(n, h)| (format!("{:.0} ms x {n}", h * 1e3), with(&|t| {
                    t.flat.mpc.steps = n;
                    t.flat.mpc.dt_s = h;
                })))
                .into();
            table(&c, &v, 1..=8);
            println!("Iteration cap\n");
            let v: Vec<_> = [1, 2, 3, 5, 10, 25, 200]
                .map(|n| (format!("{n}"), with(&|t| t.flat.mpc.max_iter = n)))
                .into();
            table(&c, &v, 1..=8);
            println!("Lag assumed, times 0.125 s and 0.05 s\n");
            let mut v = Vec::new();
            for k in [0.5, 1.0, 1.5, 2.0, 3.0] {
                for (name, mut t) in [("LQR", lqr), ("MPC", mpc)] {
                    t.flat.mpc.lag_s = t.flat.mpc.lag_s.map(|l| l * k);
                    v.push((format!("{name} x{k}"), t));
                }
            }
            table(&c, &v, 1..=8);
        }
        Some("final") => {
            let pid = deadcat_7in::TUNING_PID_ROTOR;
            let mpc_pid = Tuning {
                stack: Stack { position: PositionKind::Mpc, attitude: lqr.stack.attitude, ..pid.stack },
                flat: mpc.flat,
                tilt: lqr.tilt,
                ..pid
            };
            let v: Vec<_> = [
                ("feedback + INDI", deadcat_7in::TUNING_INDI_FLAT),
                ("LQR + INDI", lqr),
                ("MPC + INDI", mpc),
                ("MPC + PID", mpc_pid),
                ("PD + attitude MPC + PID", pid),
            ]
            .map(|(n, t)| (n.to_string(), t))
            .into();
            table(&cases(&frame, true), &v, 101..=116);
        }
        _ => panic!("stages or final"),
    }
}
