// ga_tune.rs — fit controller gains against the degradation harness.
//
// Rationale: you tune in sim first and refine the sim from reality later.
// That works even with an uncalibrated plant, because a search only needs
// the sim to RANK two gain sets consistently -- it does not need absolute
// fidelity. What it does need is to be stopped from cheating, and most of
// the design here is about that.
//
// Three guards, because an unguarded GA reliably produces a number that
// looks wonderful and means nothing:
//
//   1. The search may only touch `Tuning` (gains, cutoff, D filter). The
//      plant, disturbances and degradation live in `HarnessCfg` and are
//      fixed. A search allowed to touch those tunes the exam, not the
//      controller.
//   2. Fitness is averaged over a SPREAD of degradation cases, not the
//      clean one. Optimising the nominal case alone reliably yields gains
//      that are excellent at hover and fall over on the first gust.
//   3. A HOLDOUT set -- vibration frequencies, amplitudes and seeds the
//      search never sees -- is scored separately every generation. If
//      holdout diverges from training, the result is overfitted and the
//      run should be discarded. That number is printed, not hidden.
//
// Altitude gains are deliberately NOT tuned. The characteristic failure
// here is a rate-loop limit cycle that airmode converts into a climb; a
// search allowed to retune the altitude loop could paper over that instead
// of fixing it, and would report success while the instability remained.
//
// Usage:
//   cargo run --release --example ga_tune --no-default-features \
//        --target $(rustc -vV | sed -n 's/^host: //p')
//   INNER=pid|pid-rotor|indi PLANT=deadcat GA_ROBUST=1
//   GA_POP=48 GA_GENS=40 GA_SEED=7 GA_THREADS=8 ... (all optional)

use fc_rusty::airframe::Airframe;
use fc_rusty::sim::conditions::{Battery, Conditions, RotorVibration, TelemetryFault};
use fc_rusty::sim::degrade::{ChannelFault, Degradation};
use fc_rusty::sim::dual_imu::DualImuConfig;
use fc_rusty::sim::harness::{
    run_case, AttitudeStep, HarnessCfg, Metrics,
};
use fc_rusty::sim::sensors::Rng;
use fc_rusty::airframes;
use fc_rusty::control::stack::{AttitudeKind, InnerKind, Tuning};
use core::derive;

/// Flights are shorter than the sweep's 10 s: both disturbances land by 5 s,
/// and 8 s leaves 3 s of settling to score. The GA runs thousands of these.
const FLIGHT_S: f32 = 8.0;

/// One gene, held in [0,1] and mapped onto its real range exponentially.
/// Gains span orders of magnitude, so a linear genome would spend nearly all
/// its resolution in the top decade and barely explore the bottom.
#[derive(Clone, Copy)]
struct Gene {
    name: &'static str,
    lo: f32,
    hi: f32,
    get: fn(&Tuning) -> f32,
    set: fn(&mut Tuning, f32),
}

impl Gene {
    fn decode(&self, x: f32) -> f32 {
        let x = x.clamp(0.0, 1.0);
        self.lo * (self.hi / self.lo).powf(x)
    }
    fn encode(&self, v: f32) -> f32 {
        ((v.max(self.lo) / self.lo).ln() / (self.hi / self.lo).ln()).clamp(0.0, 1.0)
    }
}

macro_rules! gene {
    ($name:literal, $lo:expr, $hi:expr, $($field:tt)+) => {
        Gene { name: $name, lo: $lo, hi: $hi, get: |t| t.$($field)+, set: |t, v| t.$($field)+ = v }
    };
}

type Genome = Vec<f32>;

/// What is being tuned: an inner loop, on its starting values.
struct Search {
    base: Tuning,
    genes: Vec<Gene>,
}

/// Bounds bracket the firmware's current values so the incumbent sits
/// inside and the search can go both up and down. kd's floor is
/// effectively "off".
///
/// The rate floors are TWO decades below the firmware, not one. On the
/// measured 7in plant the best gains found by hand were kp 0.001 and
/// kd 5e-5 — kp sat below the old 0.002 floor, so the search could not
/// represent its own answer and would have reported the floor as optimal.
/// A bound that clips the result is worse than no search: it returns a
/// confident number with no warning that it is pinned.
const PID_GENES: [Gene; 7] = [
    gene!("rate_kp", 0.0002, 0.2, pid.rate.kp),
    gene!("rate_ki", 2e-5, 0.05, pid.rate.ki),
    gene!("rate_kd", 1e-6, 0.01, pid.rate.kd),
    gene!("yaw_kp", 0.003, 0.3, pid.yaw.kp),
    gene!("yaw_ki", 0.0002, 0.05, pid.yaw.ki),
    gene!("gyro_fc", 40.0, 2000.0, gyro_fc_hz),
    gene!("d_tau", 0.0005, 0.05, pid.limits.d_lpf_tau_s),
];

const ROTOR_GENE: Gene = gene!("rotor_tau", 0.006, 0.05, rotor_tau_s);

const INDI_GENES: [Gene; 6] = [
    Gene {
        name: "gain",
        lo: 5.0,
        hi: 200.0,
        get: |t| t.indi.rate_gain[0],
        set: |t, v| (t.indi.rate_gain[0], t.indi.rate_gain[1]) = (v, v),
    },
    gene!("yaw_gain", 2.0, 80.0, indi.rate_gain[2]),
    gene!("integral", 0.5, 40.0, indi.integral),
    gene!("sync_fc", 6.0, 150.0, indi.sync_fc_hz),
    gene!("gyro_fc", 40.0, 2000.0, gyro_fc_hz),
    ROTOR_GENE,
];

impl Search {
    /// `INNER`: pid (the default), pid-rotor (PID over the rotor-speed
    /// loop), or indi. FLAT_MIXER=1 asks what the PID gains look like
    /// without the collective trim. ATTITUDE=tilt tunes under the
    /// tilt-prioritised law instead of the attitude MPC. Everything not in the gene list, the
    /// altitude gains included (see the header), stays at the baseline.
    fn from_env() -> Self {
        let mut base = Tuning::BASE;
        base.pid.geometry_mixer = std::env::var("FLAT_MIXER").is_err();
        let inner = std::env::var("INNER").unwrap_or_else(|_| "pid".into());
        let mut genes = PID_GENES.to_vec();
        match inner.as_str() {
            "pid" => {}
            "pid-rotor" => {
                base.rotor_tau_s = 0.02;
                genes.push(ROTOR_GENE);
            }
            "indi" => {
                base.stack.inner = InnerKind::Indi;
                base.rotor_tau_s = 0.015;
                genes = INDI_GENES.to_vec();
            }
            other => panic!("INNER={other}: expected pid, pid-rotor or indi"),
        }
        if std::env::var("ATTITUDE").is_ok_and(|v| v == "tilt") {
            base.stack.attitude = AttitudeKind::TiltPriority;
        }
        Self { base, genes }
    }

    fn decode(&self, g: &[f32]) -> Tuning {
        let mut t = self.base;
        for (gene, x) in self.genes.iter().zip(g) {
            (gene.set)(&mut t, gene.decode(*x));
        }
        t
    }

    /// Invert the mapping, so the starting values can be injected into the
    /// population. A search that cannot even represent the incumbent cannot
    /// be said to have beaten it.
    fn encode(&self, t: &Tuning) -> Genome {
        self.genes.iter().map(|g| g.encode((g.get)(t))).collect()
    }
}

// ---- Fitness ----------------------------------------------------------

/// One scored condition: a degradation and the seed to fly it with.
#[derive(Clone, Copy)]
struct Case {
    deg: Degradation,
    seed: u64,
    /// Commanded attitude step. Cases with a command measure TRACKING;
    /// cases without measure disturbance rejection. Both are needed: score
    /// only the second and the search filters as hard as it can, because
    /// lag costs nothing when nothing ever asks the aircraft to move.
    cmd: AttitudeStep,
    /// Initial roll, degrees, for recovery-from-upset cases. 0 starts
    /// level. Non-zero also needs `alt_m` raised, or the aircraft simply
    /// runs out of height before it can finish recovering.
    roll0_deg: f32,
    /// Target altitude, metres. 0 keeps the shared config's.
    alt_m: f32,
    conditions: Conditions,
    /// The real aircraft's inertia and thrust, relative to what the
    /// controllers were told.
    truth: (f32, f32),
}

fn case(deg: Degradation, seed: u64) -> Case {
    Case { deg, seed, cmd: AttitudeStep::NONE, roll0_deg: 0.0, alt_m: 0.0, conditions: Conditions::CALM, truth: (1.0, 1.0) }
}

/// Start rolled past level and require recovery, with height to do it in.
///
/// Added 2026-09-20 because the fitness was missing the cost that keeps
/// integral gain honest. Every case above starts level and stays near it,
/// so the integrator never saturates for long, and rate_ki simply drifted
/// to its ceiling with nothing to push back. The sweep disagreed sharply:
/// past ki 0.1 its upset and motor-failure rows collapse (744 of 768
/// failures at ki 0.25). A wound-up integrator is only expensive when the
/// error has been large for a while, and nothing here asked for that.
fn upset(roll0_deg: f32, deg: Degradation, seed: u64) -> Case {
    Case { roll0_deg, alt_m: 100.0, ..case(deg, seed) }
}

impl Case {
    /// What makes this case different, without commas.
    fn label(&self) -> String {
        let (g, c) = (&self.deg.gyro, &self.conditions);
        let mut l = Vec::new();
        if g.sigma > 0.0 {
            l.push(format!("gyro noise {}", g.sigma));
        }
        if g.vib_amplitude > 0.0 {
            l.push(format!("vibration {} dps at {} Hz", g.vib_amplitude, g.vib_hz));
        }
        if self.deg.motor_scale != [1.0; 4] {
            l.push(format!("weak motor {:?}", self.deg.motor_scale).replace(',', ""));
        }
        if self.roll0_deg != 0.0 {
            l.push(format!("upset {}", self.roll0_deg));
        }
        if self.cmd != AttitudeStep::NONE {
            l.push(format!("roll step {}", self.cmd.roll_deg));
        }
        if c.torque_step.0.is_finite() {
            let axis = (0..3).find(|&i| c.torque_step.1[i] != 0.0).unwrap_or(0);
            l.push(format!("torque step {}", ["roll", "pitch", "yaw"][axis]));
        }
        if c.vibration != RotorVibration::OFF {
            l.push("rotor vibration".into());
        }
        if c.telemetry != TelemetryFault::NONE {
            l.push(match c.telemetry.dead {
                Some(m) => format!("telemetry dead M{}", m + 1),
                None => format!("telemetry loss {}", c.telemetry.loss),
            });
        }
        if c.prop_scale != [1.0; 4] {
            l.push("damaged prop".into());
        }
        if c.battery != Battery::FULL {
            l.push("low battery".into());
        }
        if self.truth != (1.0, 1.0) {
            l.push(format!("inertia x{} thrust x{}", self.truth.0, self.truth.1));
        }
        if l.is_empty() { "clean".into() } else { l.join(" + ") }
    }

    /// This case's harness config: the shared one with the per-case
    /// command, upset and altitude applied.
    fn cfg(&self, h: &HarnessCfg) -> HarnessCfg {
        HarnessCfg {
            cmd: self.cmd,
            initial_attitude_deg: [self.roll0_deg, 0.0, 0.0],
            plant: Airframe {
                inertia: h.plant.inertia.map(|i| i * self.truth.0),
                max_thrust: h.plant.max_thrust * self.truth.1,
                ..h.plant
            },
            // The command delay is a property of the board, not the case.
            conditions: Conditions {
                command_delay: h.conditions.command_delay,
                ..self.conditions
            },
            target_alt: if self.alt_m > 0.0 { self.alt_m } else { h.target_alt },
            ..*h
        }
    }
}

/// Roll out at 5.5 s and back to level at 7.0 s, after both disturbances
/// have landed. The return edge is the part that charges an over-wound
/// integrator for its overshoot.
fn tracked(deg: Degradation, seed: u64, roll: f32) -> Case {
    Case {
        cmd: AttitudeStep {
            at_s: 5.5,
            roll_deg: roll,
            pitch_deg: 0.0,
            return_at_s: 7.0,
        },
        ..case(deg, seed)
    }
}

/// Conditions that separate the inner loops, added with GA_ROBUST=1: a
/// steady torque, rotor-borne vibration, lost telemetry, a damaged prop, a
/// low battery, and an aircraft unlike its description. Off by default so
/// that recorded results stay comparable.
fn robust(h: &HarnessCfg, seed: u64, holdout: bool) -> Vec<Case> {
    if !is_robust() {
        return Vec::new();
    }
    let plain = || case(Degradation::none(), seed);
    let with = |c: Conditions| Case { conditions: c, ..plain() };
    let truth = |inertia: f32, thrust: f32| Case { truth: (inertia, thrust), ..plain() };
    // Torque by the angular acceleration it causes, so it suits any frame.
    let push = |rad_s2: f32, axis: usize| {
        let mut t = [0.0; 3];
        t[axis] = rad_s2 * h.plant.inertia[axis];
        with(Conditions { torque_step: (4.0, t), ..Conditions::CALM })
    };
    let vibration = |amp_dps: f32, mode: (f32, f32)| {
        let v = RotorVibration { amp_dps, second: 0.5, mode };
        with(Conditions { vibration: v, ..Conditions::CALM })
    };
    let lost = |loss: f32, dead| {
        with(Conditions { telemetry: TelemetryFault { loss, dead }, ..Conditions::CALM })
    };
    let prop = |m: usize, s: f32| {
        let mut p = [1.0; 4];
        p[m] = s;
        with(Conditions { prop_scale: p, ..Conditions::CALM })
    };
    let battery = |open_circuit: f32, sag_at_full: f32| {
        with(Conditions { battery: Battery { open_circuit, sag_at_full }, ..Conditions::CALM })
    };
    if holdout {
        vec![
            push(40.0, 1), push(-20.0, 0), push(5.0, 2),
            vibration(3.0, (90.0, 4.0)), lost(0.10, None), lost(0.0, Some(0)),
            prop(0, 0.85), battery(0.90, 0.10),
            truth(1.25, 0.85), truth(0.75, 1.15), truth(1.25, 1.15),
        ]
    } else {
        vec![
            push(30.0, 0), push(-30.0, 1), push(8.0, 2),
            vibration(2.0, (120.0, 5.0)), lost(0.05, None), lost(0.0, Some(1)),
            prop(2, 0.8), battery(0.86, 0.15),
            truth(1.3, 0.8), truth(0.7, 1.2), truth(1.3, 1.0), truth(1.0, 0.8),
        ]
    }
}

fn gyro(f: ChannelFault) -> Degradation {
    Degradation { gyro: f, ..Degradation::none() }
}

fn noise(sigma: f32) -> ChannelFault {
    ChannelFault { sigma, ..ChannelFault::none() }
}

fn vib(amp: f32, hz: f32) -> ChannelFault {
    ChannelFault { vib_amplitude: amp, vib_hz: hz, ..ChannelFault::none() }
}

/// What the search is scored on. Spread deliberately: clean, noise,
/// vibration at two frequencies, a weak motor. Optimising only the clean
/// case yields gains that hover beautifully and fall over on a gust.
fn training_set(h: &HarnessCfg) -> Vec<Case> {
    let mut v = Vec::new();
    for seed in [1u64, 2] {
        v.push(case(Degradation::none(), seed));
        v.push(case(gyro(noise(1.0)), seed));
        v.push(case(gyro(noise(4.0)), seed));
        v.push(case(gyro(vib(5.0, 80.0)), seed));
        v.push(case(gyro(vib(5.0, 300.0)), seed));
        // LOW-frequency, high-amplitude vibration. Added 2026-09-20 to
        // close a measured gap: with only the 80 and 300 Hz cases above,
        // the search settled on a 58 Hz gyro cutoff across three
        // independent runs, which passes everything below it straight
        // through. That genome scored best on this fitness and yet lost
        // on the sweep -- 90 failures against 74 for a 300 Hz cutoff --
        // because the sweep spends 51 of its 96 rows on vibration, up to
        // 20 dps and down to 10 Hz, and this set asked for none of it.
        // A search cannot trade off a cost it is never shown.
        v.push(case(gyro(vib(15.0, 30.0)), seed));
        v.push(case(gyro(vib(10.0, 50.0)), seed));
        // Sustained large error, the cost that prices integral gain. A
        // 90 deg upset and a half-dead motor both hold the integrator
        // against its clamp for seconds at a time.
        v.push(upset(90.0, Degradation::none(), seed));
        v.push(case(
            Degradation { motor_scale: [1.0, 1.0, 0.5, 1.0], ..Degradation::none() },
            seed,
        ));
        v.push(case(
            Degradation { motor_scale: [1.0, 1.0, 0.8, 1.0], ..Degradation::none() },
            seed,
        ));
        // Tracking: these are what stop the search buying quiet with lag.
        v.push(tracked(Degradation::none(), seed, 20.0));
        v.push(tracked(gyro(noise(2.0)), seed, 30.0));
        v.extend(robust(h, seed, false));
    }
    v
}

/// Never seen by the search. Different frequencies, amplitudes and seeds.
/// If holdout tracks training the result generalises; if it does not, the
/// run is overfitted and the answer should be thrown away.
fn holdout_set(h: &HarnessCfg) -> Vec<Case> {
    let mut v = Vec::new();
    for seed in [101u64, 102] {
        v.push(case(gyro(noise(2.0)), seed));
        v.push(case(gyro(noise(8.0)), seed));
        v.push(case(gyro(vib(3.0, 45.0)), seed));
        v.push(case(gyro(vib(8.0, 160.0)), seed));
        v.push(case(gyro(vib(5.0, 600.0)), seed));
        // Low-frequency holdout, at amplitudes and frequencies the
        // training set does not use, so the widened spread above is
        // checked rather than merely memorised.
        v.push(case(gyro(vib(12.0, 20.0)), seed));
        v.push(case(gyro(vib(15.0, 70.0)), seed));
        v.push(upset(120.0, Degradation::none(), seed));
        v.push(case(
            Degradation { motor_scale: [0.6, 1.0, 1.0, 1.0], ..Degradation::none() },
            seed,
        ));
        v.push(case(
            Degradation { motor_scale: [0.85, 1.0, 1.0, 1.0], ..Degradation::none() },
            seed,
        ));
        v.push(tracked(Degradation::none(), seed, 15.0));
        v.push(tracked(gyro(vib(4.0, 120.0)), seed, 25.0));
        v.extend(robust(h, seed, true));
    }
    v
}

/// Cost for one flight. Lower is better.
///
/// The scale factors are a PREFERENCE, not a truth: they say a degree of
/// attitude RMS matters about as much as half a metre of altitude RMS. They
/// are chosen so an undegraded firmware-quality flight scores near 1, which
/// makes the printed numbers readable rather than because the ratio is
/// derived from anything.
fn cost(m: &Metrics, total_s: f32) -> f64 {
    match m.failed_at {
        // Failure dominates, and failing EARLY is worse than failing late --
        // otherwise every failing genome scores identically and the search
        // gets no gradient out of the dead region it starts in.
        Some((t, _)) => 1000.0 + 100.0 * (total_s - t) as f64,
        None => {
            let att = (m.att_rms / 0.05) as f64;
            let peak = (m.att_max / 0.30) as f64;
            let alt = (m.alt_rms / 0.50) as f64;
            let air = (m.air_frac / 0.20) as f64;
            att + peak + alt + air
        }
    }
}

/// GA_ROBUST=1 adds the conditions in `robust` and scores differently.
fn is_robust() -> bool {
    std::env::var("GA_ROBUST").is_ok()
}

fn evaluate(h: &HarnessCfg, tun: &Tuning, cases: &[Case]) -> f64 {
    cases.iter().map(|c| score(h, tun, c).0).sum::<f64>() / cases.len() as f64
}

/// One case's contribution to the fitness, and the flight behind it.
fn score(h: &HarnessCfg, tun: &Tuning, c: &Case) -> (f64, Metrics) {
    let m = run_case(&c.cfg(h), tun, c.deg, c.seed, None);
    let cost = cost(&m, h.total_s);
    let s = if !is_robust() {
        cost
    } else if m.failed_at.is_some() {
        20.0 + cost / 1000.0
    } else {
        // The logarithm gives every case a say. A plain mean is mostly
        // the upset recoveries, whose error is a hundred times larger
        // however well they go, and it bought them with a rotor loop
        // and gains no ESC would survive. Chatter is charged for the
        // same reason: 1 % of full throttle costs as much as a degree
        // of peak error. Yaw counts at a tenth of roll and pitch; left
        // out, the search sets the yaw gains to their floors.
        (1.0 + cost + (m.chatter / 0.003 + m.yaw_rms / 0.5) as f64).ln()
    };
    (s, m)
}

/// GA_DETAIL=1 with GA_EVAL: one CSV line per case.
fn print_detail(h: &HarnessCfg, tun: &Tuning, set: &str, cases: &[Case]) {
    for c in cases {
        let (s, m) = score(h, tun, c);
        println!(
            "CASE,{set},{},{},{s:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}",
            c.label(), c.seed, m.att_rms, m.att_max, m.alt_rms, m.air_frac, m.chatter, m.yaw_rms
        );
    }
}

/// How many of `cases` this genome actually completes. Reported alongside
/// cost because a mean can hide "survives 11 of 12".
fn survived(h: &HarnessCfg, tun: &Tuning, cases: &[Case]) -> usize {
    cases
        .iter()
        .filter(|c| {
            let hc = c.cfg(h);
            run_case(&hc, tun, c.deg, c.seed, None).failed_at.is_none()
        })
        .count()
}

// ---- The search -------------------------------------------------------

fn env_f32(k: &str, d: f32) -> f32 {
    std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d)
}
fn env_usize(k: &str, d: usize) -> usize {
    std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d)
}

fn tournament(pop: &[(Genome, f64)], rng: &mut Rng, k: usize) -> Genome {
    let mut best = (rng.uniform() * pop.len() as f32) as usize % pop.len();
    for _ in 1..k {
        let c = (rng.uniform() * pop.len() as f32) as usize % pop.len();
        if pop[c].1 < pop[best].1 {
            best = c;
        }
    }
    pop[best].0.clone()
}

/// Score one explicit candidate instead of searching.
///
/// The point of the tool is not only to produce gains but to grade them, and
/// a hand-built compromise (take the genes a search agrees on, keep the
/// firmware's where it does not) is exactly the sort of thing that must be
/// measured rather than assumed -- it is a set the GA itself never evaluated.
fn eval_mode(h: &HarnessCfg, search: &Search, train: &[Case], hold: &[Case]) {
    let mut t = search.base;
    for g in &search.genes {
        let v = env_f32(&format!("EVAL_{}", g.name.to_uppercase()), (g.get)(&t));
        (g.set)(&mut t, v);
    }

    print!("candidate:");
    for g in &search.genes {
        print!(" {} {:.6}", g.name, (g.get)(&t));
    }
    println!();
    println!("  train   {:8.2}  ({}/{} survive)",
             evaluate(h, &t, train), survived(h, &t, train), train.len());
    println!("  holdout {:8.2}  ({}/{} survive)",
             evaluate(h, &t, hold), survived(h, &t, hold), hold.len());
}

fn main() {
    let pop_size = env_usize("GA_POP", 32);
    let generations = env_usize("GA_GENS", 25);
    let threads = env_usize("GA_THREADS", std::thread::available_parallelism()
        .map(|n| n.get()).unwrap_or(4));
    let mut rng = Rng::new(env_usize("GA_SEED", 12345) as u64);
    let mut_sigma = env_f32("GA_MUT", 0.08);

    // PLANT=deadcat selects the measured 7in airframe; the default stays
    // the 5in figures the baseline is blessed against. PLANT_THRUST and
    // PLANT_INERTIA then override either, to check a candidate against a
    // plant wrong in the direction the real one might be. Loop gain goes
    // as the SQUARE ROOT of max_thrust at the hover point, so a 4x thrust
    // error is a 2x gain error — gains fitted at one thrust do partly
    // transfer to another, but not exactly, and that is the whole risk of
    // tuning in sim.
    let name = std::env::var("PLANT").unwrap_or_else(|_| "default".into());
    let mut plant = airframes::find(&name).unwrap_or_else(|| {
        panic!("PLANT={name}: expected one of {:?}", airframes::ALL.iter().map(|a| a.name).collect::<Vec<_>>())
    });
    if let Some(v) = std::env::var("PLANT_THRUST").ok().and_then(|v| v.parse().ok()) {
        plant.max_thrust = v;
    }
    if let Some(v) = std::env::var("PLANT_INERTIA").ok().and_then(|v| v.parse().ok()) {
        plant.inertia = [v, v, v * 2.0];
    }
    let mut h = HarnessCfg {
        total_s: FLIGHT_S,
        target_alt: 5.0,
        // A raised-cosine gust rather than a state poke: the search should
        // not be rewarded for handling an unphysical input.
        disturb_ms: 20.0,
        dual: false,
        dual_cfg: DualImuConfig::none(),
        cmd: AttitudeStep::NONE, // per-case; see evaluate()
        // Same reason as to_tuning: inherit the rest, so the scenario the
        // search optimises against does not quietly change shape whenever
        // the harness grows a knob.
        ..HarnessCfg::firmware_rates(plant)
    };

    if is_robust() {
        // A DShot frame takes 28 us to send and the ESC acts on its own
        // schedule after that.
        h.conditions.command_delay = 3;
    }

    let search = Search::from_env();
    let names: Vec<&str> = search.genes.iter().map(|g| g.name).collect();

    // GA_EVAL="v,v,..." scores one genome, in gene order, against train and
    // holdout and exits, so two rival answers can be compared on the SAME
    // fitness the search uses. The sweep asks a different question and
    // cannot settle whether a search under-performed or was merely asked the
    // wrong thing.
    if let Ok(spec) = std::env::var("GA_EVAL") {
        let vals: Vec<f32> = spec
            .split(',')
            .map(|t| t.trim().parse().expect("GA_EVAL: expected comma-separated numbers"))
            .collect();
        assert_eq!(vals.len(), names.len(), "GA_EVAL needs {}", names.join(","));
        let mut t = search.base;
        for (g, v) in search.genes.iter().zip(vals) {
            (g.set)(&mut t, v);
        }
        let (tr, ho) = (training_set(&h), holdout_set(&h));
        if std::env::var("GA_DETAIL").is_ok() {
            println!("CASE,set,case,seed,score,att_rms,att_max,alt_rms,rail,chatter,yaw_rms");
            print_detail(&h, &t, "train", &tr);
            print_detail(&h, &t, "holdout", &ho);
        }
        println!("GA_EVAL  train {:8.2} ({}/{})   holdout {:8.2} ({}/{})",
                 evaluate(&h, &t, &tr), survived(&h, &t, &tr), tr.len(),
                 evaluate(&h, &t, &ho), survived(&h, &t, &ho), ho.len());
        return;
    }

    let train = training_set(&h);
    let hold = holdout_set(&h);

    if std::env::args().any(|a| a == "--eval") {
        eval_mode(&h, &search, &train, &hold);
        return;
    }

    let base = search.base;
    let base_train = evaluate(&h, &base, &train);
    let base_hold = evaluate(&h, &base, &hold);

    println!("=== GA gain tuning ===");
    println!("pop {pop_size}, {generations} generations, {threads} threads, \
{} training / {} holdout cases, {FLIGHT_S} s flights",
             train.len(), hold.len());
    println!();
    println!("firmware baseline:  train {:8.2} ({}/{} survive)   holdout {:8.2} ({}/{})",
             base_train, survived(&h, &base, &train), train.len(),
             base_hold, survived(&h, &base, &hold), hold.len());
    println!();
    println!("{:>4} {:>10} {:>10} {:>9} {:>9}", "gen", "best train", "holdout", "surv_tr", "surv_ho");
    println!("{}", "-".repeat(48));

    // Seed the population with the incumbent plus random genomes. Including
    // the firmware's own values means "the GA beat it" is a real comparison
    // rather than an artefact of the incumbent being unrepresentable.
    let mut genomes: Vec<Genome> = Vec::with_capacity(pop_size);
    genomes.push(search.encode(&base));
    while genomes.len() < pop_size {
        let mut g = vec![0.0f32; names.len()];
        for x in g.iter_mut() {
            *x = rng.uniform();
        }
        genomes.push(g);
    }

    let mut best_overall = (search.encode(&base), base_train);
    // Generation at which the incumbent was last beaten by more than a
    // rounding error, for the stall warning at the end.
    let mut last_gain_gen: usize = 0;

    for generation in 0..generations {
        // Fitness in parallel: evaluations are independent and this is the
        // whole cost of the run.
        let scores: Vec<f64> = {
            let chunk = genomes.len().div_ceil(threads.max(1));
            let mut out = vec![0.0f64; genomes.len()];
            std::thread::scope(|s| {
                let mut handles = Vec::new();
                for (ci, gs) in genomes.chunks(chunk).enumerate() {
                    let (h, search) = (&h, &search);
                    let train = &train;
                    handles.push(s.spawn(move || {
                        let v: Vec<f64> = gs
                            .iter()
                            .map(|g| evaluate(h, &search.decode(g), train))
                            .collect();
                        (ci * chunk, v)
                    }));
                }
                for hd in handles {
                    let (off, v) = hd.join().unwrap();
                    out[off..off + v.len()].copy_from_slice(&v);
                }
            });
            out
        };

        let mut pop: Vec<(Genome, f64)> =
            genomes.iter().cloned().zip(scores.iter().copied()).collect();
        pop.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap());

        if pop[0].1 < best_overall.1 {
            // 0.1% counts as progress; anything smaller is drift and
            // should not keep resetting the stall counter.
            if pop[0].1 < best_overall.1 * 0.999 {
                last_gain_gen = generation;
            }
            best_overall = pop[0].clone();
        }

        let bt = search.decode(&pop[0].0);
        println!("{:>4} {:>10.2} {:>10.2} {:>7}/{:<2} {:>7}/{:<2}",
                 generation, pop[0].1, evaluate(&h, &bt, &hold),
                 survived(&h, &bt, &train), train.len(),
                 survived(&h, &bt, &hold), hold.len());

        // Next generation: elitism + tournament + uniform crossover +
        // gaussian mutation in genome space.
        let mut next: Vec<Genome> = Vec::with_capacity(pop_size);
        next.push(pop[0].0.clone());
        next.push(pop[1].0.clone());
        while next.len() < pop_size {
            let a = tournament(&pop, &mut rng, 3);
            let b = tournament(&pop, &mut rng, 3);
            let mut c = vec![0.0f32; names.len()];
            for i in 0..names.len() {
                c[i] = if rng.uniform() < 0.5 { a[i] } else { b[i] };
                c[i] = (c[i] + rng.normal() * mut_sigma).clamp(0.0, 1.0);
            }
            next.push(c);
        }
        genomes = next;
    }

    let best = search.decode(&best_overall.0);
    println!();
    println!("=== best genome ===");
    let start = search.encode(&base);
    for (i, g) in search.genes.iter().enumerate() {
        println!("  {:<9} {:>12.6}   (start {:>10.6})",
                 g.name, g.decode(best_overall.0[i]), g.decode(start[i]));
    }
    println!();
    println!("             train {:8.2} ({}/{})   holdout {:8.2} ({}/{})",
             best_overall.1, survived(&h, &best, &train), train.len(),
             evaluate(&h, &best, &hold), survived(&h, &best, &hold), hold.len());
    println!("  firmware:  train {:8.2} ({}/{})   holdout {:8.2} ({}/{})",
             base_train, survived(&h, &base, &train), train.len(),
             base_hold, survived(&h, &base, &hold), hold.len());

    // A gene resting on its bound is not an optimum, it is the search
    // pressing against a wall -- and usually it means the fitness function
    // is missing a cost, not that the bound is wrong. The first version of
    // this tool pinned gyro_fc, d_tau and ki because nothing in the score
    // penalised lag or windup. Say so rather than leaving it to be noticed.
    let pinned: Vec<&str> = names
        .iter()
        .enumerate()
        .filter(|(i, _)| best_overall.0[*i] < 0.01 || best_overall.0[*i] > 0.99)
        .map(|(_, n)| *n)
        .collect();
    println!();
    if pinned.is_empty() {
        println!("No gene is resting on its bound: this is an interior optimum.");
    } else {
        println!("WARNING: pinned at bounds: {}", pinned.join(", "));
        println!("  A pinned gene means the search wanted to go further. Ask what");
        println!("  cost is MISSING from the fitness function before widening the");
        println!("  bound -- widening it usually just moves the wall.");
    }
    // An early stall is worth reporting, but do NOT call it a local
    // optimum without checking, because the same symptom has a second and
    // more likely cause: a training set that does not ask for the thing
    // the genome is bad at.
    //
    // 2026-09-20 is the cautionary case. A 64x60 run settled by generation
    // 19 on gyro_fc 57.9 Hz / d_tau 0.77 ms. A hand scan found gyro_fc
    // 300 Hz with d_tau 8 ms strictly better ON THE SWEEP -- 74 failures
    // against 90, vibration failures halved -- which looked exactly like
    // premature convergence. It was not. Two further runs at 96x140 with
    // higher mutation and different seeds landed in the same place
    // (fitness 57.25, 57.31, 57.32), so the search was finding a robust
    // optimum OF THIS FITNESS FUNCTION.
    //
    // The gap was the training set. It carries two vibration cases per
    // seed, both at 5 dps and at 80 and 300 Hz, while the sweep devotes
    // 51 of its 96 rows to vibration, up to 20 dps and down to 10 Hz --
    // right where a 58 Hz cutoff passes everything straight through. The
    // search was answering a question about vibration that nobody asked
    // it. Widening the training spread is the fix; re-seeding is not.
    //
    // Use GA_EVAL to score a specific genome against train and holdout
    // before concluding anything about which of two answers is better.
    let stalled = generations.saturating_sub(last_gain_gen);
    if generations >= 10 && stalled * 2 >= generations {
        println!();
        println!("NOTE: no real improvement for the last {stalled} of {generations} generations.");
        println!("  That is usually convergence rather than a problem. Before");
        println!("  treating it as a LOCAL optimum, re-run with another GA_SEED");
        println!("  and a larger GA_MUT: if they agree, the search is fine and any");
        println!("  disagreement with the sweep is a TRAINING SET gap, not a search");
        println!("  failure. Score the rival genome with GA_EVAL to tell which.");
    }
    println!();
    println!("Read the HOLDOUT column. If it did not improve alongside train,");
    println!("the run overfitted and this genome is not a result.");
}
