// flight_log: read a blackbox dump.
//
//   cargo run --release --example flight_log --no-default-features \
//        --target <host triple> -- flight.log
//   flight_log flight.log --csv > flight.csv    decoded records
//   flight_log --simulate > sim.log             a dump flown in the sim, to
//                                               try the tool without a flight
//   PLANT=<airframe>   the file the aircraft flew on, default deadcat_7in
//
// `flight.log` is defmt-print's output from the blackbox-dump build. Lines
// that are not records are skipped. The report gives the state of the log,
// then what the flight shows of each motor as multiples of the airframe
// file's figures (control::online_id).

use fc_rusty::airframe::Airframe;
use fc_rusty::airframes;
use fc_rusty::blackbox::DEFAULT_RATE_HZ;
use fc_rusty::control::online_id::Identified;
use fc_rusty::control::stack::{InnerInput, InnerLoop, Setpoint};
use fc_rusty::flight_log::{flag, parse_line, FlightSample, Recorder, RecorderInput, Replay, TAG};
use fc_rusty::sim::conditions::{EscTelemetry, TelemetryFault};
use fc_rusty::sim::sensors::Rng;
use fc_rusty::sim::{MotorForces, QuadSim};

fn main() {
    let plant = std::env::var("PLANT").unwrap_or_else(|_| "deadcat_7in".into());
    let model = airframes::find(&plant).unwrap_or_else(|| panic!("no airframe '{plant}'"));
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--simulate") {
        return simulate(&model);
    }
    let Some(path) = args.iter().find(|a| !a.starts_with("--")) else {
        eprintln!("usage: flight_log <dump> [--csv] | --simulate");
        std::process::exit(2);
    };
    // Lossy: a serial capture can hold stray bytes.
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("cannot read {path}: {e}"));
    let text = String::from_utf8_lossy(&bytes);
    let tagged = text.lines().filter(|l| l.contains(TAG)).count();
    let log: Vec<FlightSample> = text.lines().filter_map(parse_line).collect();
    if log.is_empty() {
        eprintln!("no flight records in {path} ({tagged} lines tagged {TAG})");
        if text.contains("PLANT,") {
            eprintln!("it holds records of the older or the bench format: use fit_plant");
        }
        std::process::exit(1);
    }
    if args.iter().any(|a| a == "--csv") {
        return csv(&log);
    }
    report(&log, tagged, &model);
}

fn csv(log: &[FlightSample]) {
    use std::io::Write;
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    let _ = writeln!(
        out,
        "t_s,thr1,thr2,thr3,thr4,speed1,speed2,speed3,speed4,thrust1,thrust2,thrust3,thrust4,\
         roll_rate,pitch_rate,yaw_rate,roll_sp,pitch_sp,yaw_sp,ax,ay,az,qw,qx,qy,qz,vn,ve,vd,alt,\
         shake,usable,contact,saturated,accel_bad,gps,heard1,heard2,heard3,heard4"
    );
    for s in log {
        let mut row = vec![format!("{:.3}", s.t_ms as f64 * 1e-3)];
        let groups: [(&[f32], usize); 10] = [
            (&s.throttle, 5), (&s.speed, 5), (&s.thrust, 5), (&s.rate, 2), (&s.rate_sp, 2),
            (&s.accel, 3), (&s.attitude, 5), (&s.velocity, 2), (&[s.altitude], 1), (&[s.shake], 2),
        ];
        for (values, digits) in groups {
            row.extend(values.iter().map(|v| format!("{v:.digits$}")));
        }
        for bit in [flag::USABLE, flag::CONTACT, flag::SATURATED, flag::ACCEL_BAD, flag::GPS] {
            row.push((s.has(bit) as u8).to_string());
        }
        row.extend((0..4).map(|m| (s.heard(m) as u8).to_string()));
        // A closed pipe (head) is the reader's business.
        if writeln!(out, "{}", row.join(",")).is_err() {
            return;
        }
    }
}

fn report(log: &[FlightSample], tagged: usize, model: &Airframe) {
    let interval_ms = 1000 / DEFAULT_RATE_HZ;
    let n = log.len();
    // A step back in time, or a long one forward, is another flight.
    let flights = 1 + log.windows(2).filter(|w| w[1].t_ms < w[0].t_ms || w[1].t_ms - w[0].t_ms > 1000).count();
    let holes = log
        .windows(2)
        .filter(|w| w[1].t_ms > w[0].t_ms && (interval_ms * 2..=1000).contains(&(w[1].t_ms - w[0].t_ms)))
        .count();
    let share = |f: &dyn Fn(&FlightSample) -> bool| 100.0 * log.iter().filter(|s| f(s)).count() as f32 / n as f32;
    println!("{n} records, {:.1} s, {flights} flight(s), {holes} hole(s), {} damaged line(s)", n as f32 / DEFAULT_RATE_HZ as f32, tagged - n);
    println!(
        "telemetry heard: M1 {:.1} %  M2 {:.1} %  M3 {:.1} %  M4 {:.1} %",
        share(&|s| s.heard(0)), share(&|s| s.heard(1)), share(&|s| s.heard(2)), share(&|s| s.heard(3)),
    );
    println!(
        "on the ground {:.1} %, saturated {:.1} %, accelerometer clipped or excluded {:.1} %, GPS fresh {:.1} %",
        share(&|s| s.has(flag::CONTACT)), share(&|s| s.has(flag::SATURATED)),
        share(&|s| s.has(flag::ACCEL_BAD)), share(&|s| s.has(flag::GPS)),
    );
    let mut shake: Vec<f32> = log.iter().map(|s| s.shake).collect();
    shake.sort_by(f32::total_cmp);
    println!("gyro vibration, deg/s RMS: median {:.1}, 95 % {:.1}, worst {:.1}", shake[n / 2], shake[n * 95 / 100], shake[n - 1]);

    let mut replay = Replay::new(model);
    for s in log {
        replay.push(s, 1.0 / DEFAULT_RATE_HZ as f32);
    }
    let id = replay.identified();
    println!("\nmultiples of {}'s figures (1.00 = as in its file):", model.name);
    let enough = |s: f32| if s >= Identified::ENOUGH_S { "" } else { "  <- too little to judge" };
    for (a, name) in ["roll ", "pitch"].iter().enumerate() {
        println!(
            "  {name} acceleration per thrust   M1 {:.2}  M2 {:.2}  M3 {:.2}  M4 {:.2}   from {:.1} s{}",
            id.effect[a][0], id.effect[a][1], id.effect[a][2], id.effect[a][3], id.axis_s[a], enough(id.axis_s[a]),
        );
    }
    println!("  yaw acceleration per thrust     {:.2}, per rotor acceleration {:.2}   from {:.1} s{}", id.effect[2][0], id.rotor_inertia, id.axis_s[2], enough(id.axis_s[2]));
    for m in 0..4 {
        println!(
            "  M{} lag {:.2}  ({:.1} ms)   from {:.1} s{}",
            m + 1, id.lag[m], 1e3 * id.lag[m] * model.motor_tau[m], id.motor_s[m], enough(id.motor_s[m]),
        );
    }
    if id.rejected {
        println!("  A fit gave impossible figures and was dropped: strong vibration, or a file that is far out.");
    }
    println!(
        "\nRoll, pitch and yaw figures are thrust times arm over inertia. If a scale test\n\
         confirms the thrust, an inertia is its file value divided by the axis' figure."
    );
}

/// Brisk flight of an aircraft with 1.3 times the file's inertia and motors
/// 1.2 times slower, printed as the dump build would.
fn simulate(model: &Airframe) {
    const DT: f32 = 125e-6;
    let truth = Airframe {
        inertia: model.inertia.map(|i| i * 1.3),
        motor_tau: model.motor_tau.map(|t| t * 1.2),
        ..*model
    };
    let tuning = airframes::tuning(model, "indi").expect("the airframe needs a tuning named indi");
    let mut sim = QuadSim::new_hovering(truth, 1000.0);
    let mut esc = EscTelemetry::new(TelemetryFault { loss: 0.01, dead: None }, 3);
    let mut rng = Rng::new(7);
    let mut inner = InnerLoop::new(model, &tuning, 1.0 / DT);
    inner.start_airborne();
    let mut recorder = Recorder::new(8000 / DEFAULT_RATE_HZ);
    println!("0.000 INFO  simulated: inertia x1.3, motor lag x1.2");
    for k in 0..160_000u32 {
        let t = k as f32 * DT;
        let square = |hz: f32, p: f32| 40.0 * (6.2832 * hz * t + p).sin().signum();
        let imu = sim.read_imu();
        let gyro = imu.gyro.map(|g| g + rng.normal());
        let out = inner.step(&InnerInput {
            thrust: truth.hover_throttle(),
            setpoint: Setpoint::Rate([square(1.3, 0.0), square(1.7, 1.0), square(0.9, 2.0)]),
            attitude: sim.state.q,
            gyro_dps: gyro,
            erpm_period_us: esc.exchange(&truth, &sim.rotor_speed),
            specific_force: 9.81,
            dt: DT,
        });
        let sample = recorder.push(&RecorderInput {
            t_ms: k / 8,
            inner: *inner.record(),
            throttle: out.motors,
            gyro_dps: gyro,
            accel: imu.accel,
            attitude: sim.state.q,
            velocity: [sim.state.vx, sim.state.vy, sim.state.vz],
            altitude: -sim.state.z,
            flags: flag::GPS,
        });
        if let Some(s) = sample {
            let hex: Vec<String> = s.encode().iter().map(|b| format!("{b:02x}")).collect();
            println!("{t:.3} INFO  {TAG}[{}]", hex.join(", "));
        }
        sim.step(&MotorForces { motors: out.motors }, DT);
    }
}
