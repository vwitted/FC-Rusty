// path_compare: how well named tunings hold a point and follow a path.
//
//   cargo run --release --example path_compare --no-default-features \
//        --target <host triple> -- <tuning>...
//   PLANT=<airframe>   default deadcat_7in
//   MPC_QP, MPC_QV, MPC_QPZ, MPC_QVZ, MPC_RHO, MPC_ITER, MPC_DT
//                      control::traj_mpc::MpcTuning, for indi_mpc and indi_lqr
//   LIVE_ID=1          let INDI use control::online_id's estimates
//   FLAT_KP, FLAT_KD   horizontal gains of the flatness option
//   FLAT_OBSERVER      smoothing of its force observer, s; 0 is off
//   FLAT_KPZ, FLAT_KDZ, FLAT_KIZ    vertical
//
// Runs est_eval: PosKF, MEKF and the firmware's GPS compensation in the
// loop, with a magnetometer. TRUTH=1 closes the loop on true state, which
// shows what the controller can do by itself.
//
// Columns: true distance from the path, RMS and peak, m; tilt-estimate
// error RMS, deg; PosKF horizontal error peak, m; flights lost.

use fc_rusty::airframe::Airframe;
use fc_rusty::airframes;
use fc_rusty::control::stack::Tuning;
use fc_rusty::control::trajectory::Path;
use fc_rusty::sim::conditions::Conditions;
use fc_rusty::sim::degrade::ChannelFault;
use fc_rusty::sim::est_eval::{run, EstParams, EstScenario};
use fc_rusty::sim::mag_sim::MagSimParams;

const SEEDS: u64 = 6;

fn env(name: &str) -> Option<f32> {
    std::env::var(name).ok().and_then(|v| v.parse().ok())
}

fn main() {
    let plant = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    let frame: Airframe = airframes::find(&plant).unwrap_or_else(|| panic!("no airframe '{plant}'"));
    let names: Vec<String> = std::env::args().skip(1).collect();
    assert!(!names.is_empty(), "name at least one tuning");
    let tunings: Vec<Tuning> = names
        .iter()
        .map(|n| airframes::tuning(&frame, n).unwrap_or_else(|| panic!("no tuning '{n}'")))
        .map(|mut t| {
            let m = &mut t.flat.mpc;
            m.q_pos = [env("MPC_QP").unwrap_or(m.q_pos[0]), env("MPC_QPZ").unwrap_or(m.q_pos[1])];
            m.q_vel = [env("MPC_QV").unwrap_or(m.q_vel[0]), env("MPC_QVZ").unwrap_or(m.q_vel[1])];
            m.rho = env("MPC_RHO").unwrap_or(m.rho);
            m.max_iter = env("MPC_ITER").map_or(m.max_iter, |v| v as usize);
            m.dt_s = env("MPC_DT").unwrap_or(m.dt_s);
            t.live_id = std::env::var("LIVE_ID").is_ok();
            let f = &mut t.flat;
            f.kp = [env("FLAT_KP").unwrap_or(f.kp[0]), env("FLAT_KPZ").unwrap_or(f.kp[1])];
            f.kd = [env("FLAT_KD").unwrap_or(f.kd[0]), env("FLAT_KDZ").unwrap_or(f.kd[1])];
            f.ki_z = env("FLAT_KIZ").unwrap_or(f.ki_z);
            f.observer_tau_s = env("FLAT_OBSERVER").unwrap_or(f.observer_tau_s);
            t
        })
        .collect();

    let circle = |radius, speed| Some(Path::Circle { radius, speed });
    let eight = |size, speed| Some(Path::Figure8 { size, speed });
    // Path, wind m/s, true thrust over the figure the controllers hold.
    let cases: [(&str, Option<Path>, f32, f32); 16] = [
        ("hold", None, 0.0, 1.0),
        ("hold, wind 5", None, 5.0, 1.0),
        ("hold, wind 10", None, 10.0, 1.0),
        ("hold, wind 15", None, 15.0, 1.0),
        ("hold, wind 22", None, 22.0, 1.0),
        ("hold, thrust x0.7", None, 0.0, 0.7),
        ("circle 10 m, 3 m/s", circle(10.0, 3.0), 0.0, 1.0),
        ("circle 10 m, 6 m/s", circle(10.0, 6.0), 0.0, 1.0),
        ("circle 10 m, 8 m/s", circle(10.0, 8.0), 0.0, 1.0),
        ("figure 8 15 m, 5 m/s", eight(15.0, 5.0), 0.0, 1.0),
        ("figure 8 15 m, 9 m/s", eight(15.0, 9.0), 0.0, 1.0),
        ("circle 10 m, 10 m/s", circle(10.0, 10.0), 0.0, 1.0),
        ("circle 10 m, 11 m/s", circle(10.0, 11.0), 0.0, 1.0),
        ("figure 8 15 m, 14 m/s", eight(15.0, 14.0), 0.0, 1.0),
        ("figure 8, 9 m/s, wind 8", eight(15.0, 9.0), 8.0, 1.0),
        ("circle 6 m/s, thrust x0.7", circle(10.0, 6.0), 0.0, 0.7),
    ];
    print!("{:<27}", "");
    for n in &names {
        print!("| {n:^32} ");
    }
    println!();
    let p = EstParams::firmware();
    for (label, path, wind, thrust) in cases {
        print!("{label:<27}");
        let mut sc = EstScenario {
            total_s: 30.0,
            start_alt: 30.0,
            plant: Airframe { max_thrust: frame.max_thrust * thrust, ..frame },
            model: Some(frame),
            path,
            wind_ned: [wind, 0.3 * wind, 0.0],
            conditions: Conditions { command_delay: 3, ..Conditions::CALM },
            mag: MagSimParams::PLACEHOLDER,
            control_on_truth: std::env::var("TRUTH").is_ok(),
            ..EstScenario::nominal()
        };
        sc.deg.gyro = ChannelFault { sigma: 1.0, bias: [0.5, -0.3, 0.2], ..ChannelFault::none() };
        sc.deg.accel = ChannelFault { sigma: 0.5, ..ChannelFault::none() };
        for t in &tunings {
            let (mut track, mut tilt, mut n) = (0.0f64, 0.0f64, 0u64);
            let (mut peak, mut kf, mut lost) = (0.0f32, 0.0f32, 0);
            for seed in 1..=SEEDS {
                let r = run(&sc, &p, t, seed);
                if r.failed.is_some() {
                    lost += 1;
                    continue;
                }
                track += r.track_sq;
                tilt += r.tilt_sq;
                n += r.samples;
                peak = peak.max(r.track_err_max_m);
                kf = kf.max(r.horiz_err_max_m);
            }
            let rms = |sq: f64| (sq / n.max(1) as f64).sqrt();
            print!("| {:6.2} {peak:6.2} {:6.2} {kf:6.2} {lost:>3} ", rms(track), rms(tilt));
        }
        println!();
    }
}
