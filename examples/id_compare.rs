// id_compare: does in-flight identification find the truth, and is the
// aircraft better or worse for using it?
//
//   cargo run --release --example id_compare --no-default-features \
//        --target <host triple> -- <tuning>
//   PLANT=<airframe>   default deadcat_7in
//   BRISK_DPS=<deg/s>  size of the rate commands it learns from, default 60
//
// Each flight is 30 s of brisk rate commands, to learn from, then the same
// commands for 5 s, scored, then a hover with a roll torque step. The
// controllers hold the airframe's figures and the aircraft differs from them.
// Flown twice: estimates logged only, and used (`Tuning::live_id`). The
// ordinary comparisons do not test this: they are too gentle to learn from.

use fc_rusty::airframe::Airframe;
use fc_rusty::airframes;
use fc_rusty::control::online_id::Identified;
use fc_rusty::control::stack::{InnerInput, InnerLoop, Setpoint, Tuning};
use fc_rusty::sim::conditions::{CommandDelay, EscTelemetry, TelemetryFault};
use fc_rusty::sim::sensors::Rng;
use fc_rusty::sim::{MotorForces, QuadSim};

const DT: f32 = 125e-6;
const LEARN_S: f32 = 30.0;
const SCORE_S: f32 = 5.0;
const HOVER_S: f32 = 4.0;

struct Outcome {
    /// RMS rate error while manoeuvring, and after the torque step, deg/s.
    track: f32,
    push: f32,
    /// RMS rate in the last second, where there is nothing left to do.
    rest: f32,
    chatter: f32,
    lost: bool,
    id: Identified,
}

fn brisk(t: f32, size: f32) -> [f32; 3] {
    let square = |hz: f32, phase: f32| (6.2832 * hz * t + phase).sin().signum();
    [size * square(1.3, 0.0), size * square(1.7, 1.0), 0.8 * size * square(0.9, 2.0)]
}

fn fly(model: &Airframe, truth: Airframe, prop: [f32; 4], tuning: &Tuning, size: f32) -> Outcome {
    let mut sim = QuadSim::new_hovering(truth, 2000.0);
    sim.prop_scale = prop;
    let mut esc = EscTelemetry::new(TelemetryFault { loss: 0.01, dead: None }, 3);
    let mut delay = CommandDelay::new(3, model.hover_speeds());
    let mut rng = Rng::new(7);
    let mut inner = InnerLoop::new(model, &Tuning { gyro_fc_hz: 0.0, ..*tuning }, 1.0 / DT);
    inner.start_airborne();
    let (mut track, mut push, mut rest, mut rough) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let mut slow = [0.0f32; 4];
    let total = LEARN_S + SCORE_S + HOVER_S;
    let mut lost = false;
    for k in 0..(total / DT) as usize {
        let t = k as f32 * DT;
        let hover = t >= LEARN_S + SCORE_S;
        let want = if hover { [0.0; 3] } else { brisk(t, size) };
        sim.external_torque[0] =
            if t >= LEARN_S + SCORE_S + 1.0 { 30.0 * truth.inertia[0] } else { 0.0 };
        let mut gyro = sim.read_imu().gyro;
        let e: f32 = (0..3).map(|i| (gyro[i] - want[i]).powi(2)).sum();
        for g in &mut gyro {
            *g += rng.normal();
        }
        let out = inner.step(&InnerInput {
            thrust: truth.hover_throttle(),
            setpoint: Setpoint::Rate(want),
            attitude: [1.0, 0.0, 0.0, 0.0],
            gyro_dps: gyro,
            erpm_period_us: esc.exchange(&truth, &sim.rotor_speed),
            specific_force: 9.81,
            dt: DT,
        });
        for m in 0..4 {
            slow[m] += (out.motors[m] - slow[m]) * DT / 0.05;
        }
        if t >= LEARN_S && !hover {
            track += e as f64;
        } else if t >= total - 1.0 {
            rest += e as f64;
            rough += (0..4).map(|m| (out.motors[m] - slow[m]).powi(2) as f64 / 4.0).sum::<f64>();
        } else if t >= LEARN_S + SCORE_S + 1.0 {
            push += e as f64;
        }
        if !e.is_finite() || e > 1.0e6 {
            lost = true;
            break;
        }
        sim.step(&MotorForces { motors: delay.push(out.motors) }, DT);
    }
    let rms = |sq: f64, s: f32| (sq / (s / DT) as f64).sqrt() as f32;
    Outcome {
        track: rms(track, SCORE_S),
        push: rms(push, HOVER_S - 2.0),
        rest: rms(rest, 1.0),
        chatter: 100.0 * rms(rough, 1.0),
        lost,
        id: inner.identified(),
    }
}

fn main() {
    let plant = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    let model = airframes::find(&plant).unwrap_or_else(|| panic!("no airframe '{plant}'"));
    let name = std::env::args().nth(1).expect("name a tuning");
    let base = airframes::tuning(&model, &name).unwrap_or_else(|| panic!("no tuning '{name}'"));
    let size = std::env::var("BRISK_DPS").ok().and_then(|v| v.parse().ok()).unwrap_or(60.0);
    let both = |truth: Airframe, prop: [f32; 4]| {
        [false, true].map(|live| fly(&model, truth, prop, &Tuning { live_id: live, ..base }, size))
    };

    println!("rate error RMS deg/s: manoeuvring | after the torque step | at rest | chatter %   (logged -> used)");
    let show = |label: &str, truth: Airframe, prop: [f32; 4]| {
        let [a, b] = both(truth, prop);
        println!(
            "{label:<30} {:6.2} -> {:6.2} | {:5.2} -> {:5.2} | {:5.2} -> {:5.2} | {:5.2} -> {:5.2} {}",
            a.track, b.track, a.push, b.push, a.rest, b.rest, a.chatter, b.chatter,
            if a.lost || b.lost { "LOST" } else { "" },
        );
        let d = a.id;
        println!(
            "    found: roll {:.2?} pitch {:.2?} yaw {:.2} spin {:.2} lag {:.2?}; evidence {:.1?} s",
            d.effect[0], d.effect[1], d.effect[2][0], d.rotor_inertia, d.lag, d.axis_s
        );
    };
    let one = [1.0; 4];
    show("as described", model, one);
    show("inertia x1.3", Airframe { inertia: model.inertia.map(|i| i * 1.3), ..model }, one);
    show("inertia x0.7", Airframe { inertia: model.inertia.map(|i| i * 0.7), ..model }, one);
    show("motors x1.4 slower", Airframe { motor_tau: model.motor_tau.map(|i| i * 1.4), ..model }, one);
    show("M3 prop at 75 %", model, [1.0, 1.0, 0.75, 1.0]);

    // Every combination of the errors inner_compare uses.
    let mut cases = Vec::new();
    for mass in [0.7, 1.0, 1.3] {
        for inertia in [0.7, 1.0, 1.3] {
            for thrust in [0.8, 1.0, 1.2] {
                for lag in [0.7, 1.4] {
                    cases.push((mass, inertia, thrust, lag));
                }
            }
        }
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(&(mass, inertia, thrust, lag)) = cases.get(i) else { break };
                let truth = Airframe {
                    mass: model.mass * mass,
                    inertia: model.inertia.map(|v| v * inertia),
                    max_thrust: model.max_thrust * thrust,
                    motor_tau: model.motor_tau.map(|v| v * lag),
                    ..model
                };
                let r = both(truth, one);
                done.lock().unwrap().push((cases[i], r));
            });
        }
    });
    let done = done.into_inner().unwrap();
    println!("\n{} model errors, logged -> used", done.len());
    let col = |f: fn(&Outcome) -> f32, k: usize| {
        let mut v: Vec<f32> = done.iter().map(|(_, r)| f(&r[k])).collect();
        v.sort_by(f32::total_cmp);
        (v[v.len() / 2], v[v.len() - 1])
    };
    for (what, f) in [
        ("manoeuvring", (|o: &Outcome| o.track) as fn(&Outcome) -> f32),
        ("after the torque step", |o| o.push),
        ("at rest", |o| o.rest),
        ("chatter %", |o| o.chatter),
    ] {
        let (a, b) = (col(f, 0), col(f, 1));
        println!("  {what:<22} median {:6.2} -> {:6.2}   worst {:6.2} -> {:6.2}", a.0, b.0, a.1, b.1);
    }
    let lost = |k: usize| done.iter().filter(|(_, r)| r[k].lost).count();
    let worse = done.iter().filter(|(_, r)| r[1].track > 1.05 * r[0].track).count();
    println!("  lost {} -> {}; manoeuvring over 5 % worse in {worse}", lost(0), lost(1));
}
