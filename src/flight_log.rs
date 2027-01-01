//! Flight record: what the aircraft was told, what it did, and enough of its
//! motion to fit the airframe file to it.
//!
//! One record every 5 ms, 64 bytes, two H7 flash words. `plant_log` is the
//! separate 32-byte record of the motor bench.
//!
//! At 200 Hz anything faster than 100 Hz would fold back into the log and
//! pass for motion. So no raw gyro is kept. Rate and thrust are INDI's own
//! matched pair, already low-passed (`sync_filter`); the rest are means over
//! the interval. Vibration is kept as one size.
//!
//! Body FRD, world NED. Motors in M1..M4 order.
//!
//! Pure `no_std`, host-tested. `examples/flight_log.rs` reads a dump.

#![allow(dead_code)]

pub const RECORD_LEN: usize = 64;

/// Format number, in the record's last byte. Never 0xFF, so that a written
/// record is never blank. A log of the 32-byte format has 0 there, or 0xFF.
pub const VERSION: u8 = 2;

const THROTTLE: f32 = 50_000.0;
const SPEED: f32 = 50_000.0;
const RATE: f32 = 20.0; // ±1638 deg/s
const ACCEL: f32 = 200.0; // ±163 m/s², full scale is 157
const QUAT: f32 = 32_767.0;
const VELOCITY: f32 = 100.0; // cm/s
const ALTITUDE: f32 = 10.0; // 0.1 m
const SHAKE: f32 = 4.0; // up to 63 deg/s

/// Bits of `FlightSample::flags`.
pub mod flag {
    /// Flying, unsaturated, every motor heard: `online_id` may learn.
    pub const USABLE: u16 = 1 << 0;
    pub const CONTACT: u16 = 1 << 1;
    pub const SATURATED: u16 = 1 << 2;
    /// An accelerometer window was clipped or excluded.
    pub const ACCEL_BAD: u16 = 1 << 3;
    /// GPS position is fresh, so velocity is more than dead reckoning.
    pub const GPS: u16 = 1 << 4;
    /// Telemetry from M1; M2 to M4 follow.
    pub const HEARD: u16 = 1 << 8;
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FlightSample {
    pub t_ms: u32,
    /// Throttle sent to each motor, 0 to 1. Mean.
    pub throttle: [f32; 4],
    /// Rotor speed, fraction of `Airframe::max_speed`. At the instant.
    pub speed: [f32; 4],
    /// Filtered thrust fraction and body rate, deg/s: `sync_filter`.
    pub thrust: [f32; 4],
    pub rate: [f32; 3],
    /// Body rate asked of the inner loop, deg/s. Mean.
    pub rate_sp: [f32; 3],
    /// Accelerometer, m/s². Mean.
    pub accel: [f32; 3],
    /// Attitude estimate, body to world, [w, x, y, z].
    pub attitude: [f32; 4],
    /// Estimated velocity, m/s, and height above the arming point, m.
    pub velocity: [f32; 3],
    pub altitude: f32,
    /// RMS of the gyro about its mean over the interval, on the worst axis,
    /// deg/s. Mostly what lies above 100 Hz.
    pub shake: f32,
    pub flags: u16,
}

impl FlightSample {
    pub fn has(&self, bit: u16) -> bool {
        self.flags & bit != 0
    }

    pub fn heard(&self, motor: usize) -> bool {
        self.has(flag::HEARD << motor)
    }

    /// No CRC: a damaged record is one point among thousands.
    pub fn encode(&self) -> [u8; RECORD_LEN] {
        let mut b = [0u8; RECORD_LEN];
        let mut at = 0;
        let mut put = |v: [u8; 2]| {
            b[at..at + 2].copy_from_slice(&v);
            at += 2;
        };
        // `as` saturates, and takes NaN to 0.
        let u = |v: f32, k: f32| (libm::roundf(v * k) as u16).to_le_bytes();
        let i = |v: f32, k: f32| (libm::roundf(v * k) as i16).to_le_bytes();
        put((self.t_ms as u16).to_le_bytes());
        put(((self.t_ms >> 16) as u16).to_le_bytes());
        self.throttle.iter().for_each(|&v| put(u(v, THROTTLE)));
        self.speed.iter().for_each(|&v| put(u(v, SPEED)));
        self.thrust.iter().for_each(|&v| put(u(v, SPEED)));
        self.rate.iter().for_each(|&v| put(i(v, RATE)));
        self.rate_sp.iter().for_each(|&v| put(i(v, RATE)));
        self.accel.iter().for_each(|&v| put(i(v, ACCEL)));
        // w follows from the others once its sign is fixed.
        let sign = if self.attitude[0] < 0.0 { -1.0 } else { 1.0 };
        self.attitude[1..].iter().for_each(|&v| put(i(v * sign, QUAT)));
        self.velocity.iter().for_each(|&v| put(i(v, VELOCITY)));
        put(i(self.altitude, ALTITUDE));
        put(self.flags.to_le_bytes());
        put([libm::roundf(self.shake * SHAKE) as u8, VERSION]);
        b
    }

    /// `None` for a record of another format, or one cut short by power-off
    /// after its first flash word.
    pub fn decode(b: &[u8; RECORD_LEN]) -> Option<Self> {
        if b[RECORD_LEN - 1] != VERSION {
            return None;
        }
        let mut at = 0;
        let mut next = || {
            at += 2;
            [b[at - 2], b[at - 1]]
        };
        let low = u16::from_le_bytes(next()) as u32;
        let t_ms = low | (u16::from_le_bytes(next()) as u32) << 16;
        let mut u = |k: f32| u16::from_le_bytes(next()) as f32 / k;
        let throttle = core::array::from_fn(|_| u(THROTTLE));
        let speed = core::array::from_fn(|_| u(SPEED));
        let thrust = core::array::from_fn(|_| u(SPEED));
        let mut i = |k: f32| i16::from_le_bytes(next()) as f32 / k;
        let rate = core::array::from_fn(|_| i(RATE));
        let rate_sp = core::array::from_fn(|_| i(RATE));
        let accel = core::array::from_fn(|_| i(ACCEL));
        let [x, y, z]: [f32; 3] = core::array::from_fn(|_| i(QUAT));
        let w = libm::sqrtf((1.0 - x * x - y * y - z * z).max(0.0));
        let velocity = core::array::from_fn(|_| i(VELOCITY));
        let altitude = i(ALTITUDE);
        let flags = u16::from_le_bytes(next());
        let shake = next()[0] as f32 / SHAKE;
        Some(Self {
            t_ms,
            throttle,
            speed,
            thrust,
            rate,
            rate_sp,
            accel,
            attitude: [w, x, y, z],
            velocity,
            altitude,
            shake,
            flags,
        })
    }
}

/// The inner loop's part of a record. `InnerLoop::record`.
#[derive(Debug, Clone, Copy, Default)]
pub struct InnerRecord {
    pub speed: [f32; 4],
    pub thrust_sync: [f32; 4],
    /// deg/s.
    pub rate_sync: [f32; 3],
    pub rate_sp: [f32; 3],
    /// USABLE, CONTACT, SATURATED and HEARD bits.
    pub flags: u16,
}

/// One inner-loop step, as the recorder sees it.
#[derive(Debug, Clone, Copy)]
pub struct RecorderInput {
    pub t_ms: u32,
    pub inner: InnerRecord,
    pub throttle: [f32; 4],
    pub gyro_dps: [f32; 3],
    pub accel: [f32; 3],
    pub attitude: [f32; 4],
    pub velocity: [f32; 3],
    pub altitude: f32,
    /// ACCEL_BAD and GPS bits.
    pub flags: u16,
}

/// Turns inner-loop steps into records.
pub struct Recorder {
    every: u32,
    n: u32,
    throttle: [f32; 4],
    rate_sp: [f32; 3],
    accel: [f32; 3],
    gyro: [f32; 3],
    gyro_sq: [f32; 3],
    /// Conditions that hold only if they held throughout.
    all: u16,
    /// Conditions that hold if they held at all.
    any: u16,
}

impl Recorder {
    const ANY: u16 = flag::CONTACT | flag::SATURATED | flag::ACCEL_BAD;

    /// One record per `every` steps.
    pub const fn new(every: u32) -> Self {
        Self {
            every,
            n: 0,
            throttle: [0.0; 4],
            rate_sp: [0.0; 3],
            accel: [0.0; 3],
            gyro: [0.0; 3],
            gyro_sq: [0.0; 3],
            all: u16::MAX,
            any: 0,
        }
    }

    /// Drop an unfinished interval.
    pub fn restart(&mut self) {
        *self = Self::new(self.every);
    }

    pub fn push(&mut self, x: &RecorderInput) -> Option<FlightSample> {
        self.n += 1;
        for m in 0..4 {
            self.throttle[m] += x.throttle[m];
        }
        for a in 0..3 {
            self.rate_sp[a] += x.inner.rate_sp[a];
            self.accel[a] += x.accel[a];
            self.gyro[a] += x.gyro_dps[a];
            self.gyro_sq[a] += x.gyro_dps[a] * x.gyro_dps[a];
        }
        let flags = x.inner.flags | x.flags;
        self.all &= flags;
        self.any |= flags;
        if self.n < self.every {
            return None;
        }
        let k = 1.0 / self.n as f32;
        let shake = (0..3)
            .map(|a| (self.gyro_sq[a] * k - (self.gyro[a] * k) * (self.gyro[a] * k)).max(0.0))
            .fold(0.0, f32::max);
        let sample = FlightSample {
            t_ms: x.t_ms,
            throttle: self.throttle.map(|v| v * k),
            speed: x.inner.speed,
            thrust: x.inner.thrust_sync,
            rate: x.inner.rate_sync,
            rate_sp: self.rate_sp.map(|v| v * k),
            accel: self.accel.map(|v| v * k),
            attitude: x.attitude,
            velocity: x.velocity,
            altitude: x.altitude,
            shake: libm::sqrtf(shake),
            flags: (self.all & !Self::ANY) | (self.any & Self::ANY),
        };
        self.restart();
        Some(sample)
    }
}

// ---- Reading ----

/// Tag of a record in a text dump: `FLIGHT,[02, 5a, ...]`, 64 hex bytes.
pub const TAG: &str = "FLIGHT,";

/// Parse one line of a dump. Other lines, and damaged ones, give `None`.
pub fn parse_line(line: &str) -> Option<FlightSample> {
    let text = &line[line.find(TAG)? + TAG.len()..];
    FlightSample::decode(&parse_hex(text)?)
}

/// `N` bytes printed in hex, whatever stands between them.
pub fn parse_hex<const N: usize>(text: &str) -> Option<[u8; N]> {
    let mut b = [0u8; N];
    let mut words = text.split(|c: char| !c.is_ascii_alphanumeric()).filter(|w| !w.is_empty());
    for v in b.iter_mut() {
        *v = u8::from_str_radix(words.next()?.trim_start_matches("0x"), 16).ok()?;
    }
    Some(b)
}

/// Run `online_id` over a log, as it would have run in flight.
pub struct Replay {
    model: crate::airframe::Airframe,
    id: crate::control::online_id::OnlineId,
    rotors: crate::control::rotor::RotorState,
    last: Option<FlightSample>,
}

impl Replay {
    /// Steps between two records. The identification sums over time, and
    /// five-millisecond steps would shift its sums by half a step.
    const STEPS: usize = 8;
    /// Longest time between records, ms, that is not a hole in the log.
    const GAP_MS: u32 = 8;

    pub fn new(model: &crate::airframe::Airframe) -> Self {
        Self {
            model: *model,
            id: crate::control::online_id::OnlineId::new(model),
            rotors: crate::control::rotor::RotorState::new(),
            last: None,
        }
    }

    pub fn identified(&self) -> crate::control::online_id::Identified {
        self.id.estimate()
    }

    pub fn push(&mut self, s: &FlightSample, interval_s: f32) {
        const D2R: f32 = core::f32::consts::PI / 180.0;
        let last = self.last.replace(*s);
        let Some(a) = last.filter(|a| s.t_ms.wrapping_sub(a.t_ms) <= Self::GAP_MS) else {
            self.id.interrupt();
            return;
        };
        let dt = interval_s / Self::STEPS as f32;
        for k in 1..=Self::STEPS {
            let w = k as f32 / Self::STEPS as f32;
            let mix = |p: f32, q: f32| p + (q - p) * w;
            let speed: [f32; 4] = core::array::from_fn(|m| mix(a.speed[m], s.speed[m]));
            let period = core::array::from_fn(|m| {
                s.heard(m).then(|| {
                    2.0e6 * core::f32::consts::PI
                        / (speed[m].max(0.01) * self.model.max_speed * self.model.pole_pairs as f32)
                })
            });
            // The throttle is a mean over the whole interval.
            self.rotors.commanded(s.throttle.map(|t| self.model.speed_curve.speed(t)));
            self.rotors.update(&self.model, &period, dt);
            self.id.push(&crate::control::online_id::IdInput {
                rate: core::array::from_fn(|i| mix(a.rate[i], s.rate[i]) * D2R),
                thrust: core::array::from_fn(|m| mix(a.thrust[m], s.thrust[m])),
                speed,
                target: self.rotors.target(),
                usable: s.has(flag::USABLE),
                dt,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframe::Airframe;
    use crate::airframes::{deadcat_7in::TUNING_INDI, DEADCAT_7IN};
    use crate::control::online_id::Identified;
    use crate::control::stack::{InnerInput, InnerLoop, Setpoint};
    use crate::sim::conditions::{EscTelemetry, TelemetryFault};
    use crate::sim::sensors::Rng;
    use crate::sim::{MotorForces, QuadSim};

    fn example() -> FlightSample {
        FlightSample {
            t_ms: 1_234_567,
            throttle: [0.0, 0.2154, 0.5, 1.0],
            speed: [0.3, 0.27, 1.0, 0.0],
            thrust: [0.09, 0.073, 1.0, 0.0],
            rate: [-812.3, 0.05, 1600.0],
            rate_sp: [120.0, -120.0, 200.0],
            accel: [-3.2, 155.0, -9.81],
            attitude: [0.5, -0.5, 0.5, 0.5],
            velocity: [-12.34, 5.0, 0.01],
            altitude: -3.4,
            shake: 4.25,
            flags: flag::USABLE | flag::GPS | flag::HEARD << 3,
        }
    }

    #[test]
    fn records_round_trip() {
        let s = example();
        let d = FlightSample::decode(&s.encode()).unwrap();
        assert_eq!((d.t_ms, d.flags, d.shake), (s.t_ms, s.flags, s.shake));
        let near = |a: &[f32], b: &[f32], tol: f32| a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tol);
        assert!(near(&d.throttle, &s.throttle, 1.1e-5) && near(&d.speed, &s.speed, 1.1e-5), "{d:?}");
        assert!(near(&d.thrust, &s.thrust, 1.1e-5) && near(&d.rate, &s.rate, 0.026), "{d:?}");
        assert!(near(&d.rate_sp, &s.rate_sp, 0.026) && near(&d.accel, &s.accel, 0.003), "{d:?}");
        assert!(near(&d.attitude, &s.attitude, 1e-4) && near(&d.velocity, &s.velocity, 0.006), "{d:?}");
        assert!((d.altitude - s.altitude).abs() < 0.051);
        assert!(d.heard(3) && !d.heard(0));
    }

    /// q and -q are one attitude; only w ≥ 0 is stored.
    #[test]
    fn a_negative_quaternion_comes_back_as_its_opposite() {
        let s = FlightSample { attitude: [-0.5, 0.5, -0.5, -0.5], ..example() };
        let d = FlightSample::decode(&s.encode()).unwrap();
        assert!((0..4).all(|i| (d.attitude[i] + s.attitude[i]).abs() < 1e-4), "{d:?}");
    }

    #[test]
    fn values_out_of_range_saturate_and_never_look_blank() {
        let s = FlightSample {
            throttle: [9.0; 4],
            speed: [f32::NAN; 4],
            rate: [1e9, -1e9, f32::NAN],
            flags: u16::MAX,
            shake: 1e9,
            ..example()
        };
        let b = s.encode();
        assert!(!crate::blackbox::is_blank(&b));
        let d = FlightSample::decode(&b).unwrap();
        assert!(d.rate[0] > 1600.0 && d.rate[1] < -1600.0 && d.rate[2] == 0.0 && d.speed[0] == 0.0);
    }

    #[test]
    fn other_formats_and_torn_records_are_refused() {
        assert!(FlightSample::decode(&[0u8; RECORD_LEN]).is_none(), "32-byte format");
        let mut torn = example().encode();
        torn[32..].fill(0xFF);
        assert!(FlightSample::decode(&torn).is_none(), "power lost between words");
    }

    #[test]
    fn a_dump_line_is_read_back() {
        let s = example();
        let hex: Vec<String> = s.encode().iter().map(|b| format!("{b:02x}")).collect();
        let line = format!("12.345 INFO  FLIGHT,[{}]", hex.join(", "));
        assert_eq!(parse_line(&line), FlightSample::decode(&s.encode()));
        assert!(parse_line("INFO control loop 8000 Hz").is_none());
        assert!(parse_line("FLIGHT,[01, 02]").is_none(), "cut short");
    }

    /// Fly `truth` on brisk commands. Returns the log and what the firmware
    /// identified by itself.
    fn fly(truth: Airframe, shake: (f32, f32)) -> (Vec<FlightSample>, Identified) {
        const DT: f32 = 125e-6;
        let mut sim = QuadSim::new_hovering(truth, 1000.0);
        let mut esc = EscTelemetry::new(TelemetryFault { loss: 0.01, dead: None }, 3);
        let mut rng = Rng::new(7);
        let mut inner = InnerLoop::new(&DEADCAT_7IN, &TUNING_INDI, 1.0 / DT);
        inner.start_airborne();
        let mut recorder = Recorder::new(40);
        let mut log = Vec::new();
        for k in 0..160_000u32 {
            let t = k as f32 * DT;
            let square = |hz: f32, p: f32| libm::sinf(6.2832 * hz * t + p).signum();
            let want = [40.0 * square(1.3, 0.0), 40.0 * square(1.7, 1.0), 40.0 * square(0.9, 2.0)];
            let mut gyro = sim.read_imu().gyro;
            for g in &mut gyro {
                *g += rng.normal() + shake.0 * libm::sinf(6.2832 * shake.1 * t);
            }
            let out = inner.step(&InnerInput {
                thrust: truth.hover_throttle(),
                setpoint: Setpoint::Rate(want),
                attitude: sim.state.q,
                gyro_dps: gyro,
                erpm_period_us: esc.exchange(&truth, &sim.rotor_speed),
                specific_force: 9.81,
                dt: DT,
            });
            log.extend(recorder.push(&RecorderInput {
                t_ms: k / 8,
                inner: *inner.record(),
                throttle: out.motors,
                gyro_dps: gyro,
                accel: sim.read_imu().accel,
                attitude: sim.state.q,
                velocity: [sim.state.vx, sim.state.vy, sim.state.vz],
                altitude: -sim.state.z,
                flags: flag::GPS,
            }));
            sim.step(&MotorForces { motors: out.motors }, DT);
        }
        (log, inner.identified())
    }

    /// The point of the format: from the log alone, the airframe file's
    /// errors are found as they were in flight.
    #[test]
    fn a_log_identifies_the_aircraft_as_flight_did() {
        let p = DEADCAT_7IN;
        let truth = Airframe {
            inertia: p.inertia.map(|i| i * 1.3),
            motor_tau: p.motor_tau.map(|t| t * 1.2),
            ..p
        };
        // With vibration that would fold to 20 Hz in a raw 200 Hz log.
        for shake in [(0.0, 1.0), (5.0, 180.0)] {
            let (log, flown) = fly(truth, shake);
            assert_eq!(log.len(), 4000);
            let mut r = Replay::new(&p);
            for s in &log {
                r.push(&FlightSample::decode(&s.encode()).unwrap(), 0.005);
            }
            let found = r.identified();
            assert!(found.axis_s.iter().all(|&s| s > Identified::ENOUGH_S), "{found:?}");
            for a in 0..3 {
                for m in 0..4 {
                    let (x, y) = (found.effect[a][m], flown.effect[a][m]);
                    assert!((x - y).abs() < 0.06, "{shake:?} axis {a} M{}: log {x}, flight {y}", m + 1);
                    assert!((x * 1.3 - 1.0).abs() < 0.15, "{shake:?} axis {a} M{}: {x}", m + 1);
                }
            }
            assert!(found.lag.iter().all(|l| (l / 1.2 - 1.0).abs() < 0.15), "{shake:?}: {found:?}");
        }
    }

    #[test]
    fn vibration_is_recorded_as_a_size() {
        let level = |shake| {
            let (log, _) = fly(DEADCAT_7IN, shake);
            log.iter().map(|s| s.shake).sum::<f32>() / log.len() as f32
        };
        let (quiet, loud) = (level((0.0, 1.0)), level((8.0, 200.0)));
        assert!(quiet < 2.0 && (4.5..8.0).contains(&loud), "quiet {quiet}, loud {loud}");
    }

    /// Lost records must not be taken for a slow motion.
    #[test]
    fn a_hole_in_the_log_is_skipped() {
        let (log, _) = fly(DEADCAT_7IN, (0.0, 1.0));
        let mut r = Replay::new(&DEADCAT_7IN);
        for (k, s) in log.iter().enumerate() {
            if k % 200 > 30 {
                r.push(s, 0.005);
            }
        }
        let id = r.identified();
        assert!(id.effect.iter().flatten().all(|e| (e - 1.0).abs() < 0.12), "{id:?}");
    }

    #[test]
    fn an_interval_is_usable_only_if_all_of_it_was() {
        let mut r = Recorder::new(4);
        let x = |flags| RecorderInput {
            t_ms: 0,
            inner: InnerRecord { flags, ..InnerRecord::default() },
            throttle: [0.0; 4],
            gyro_dps: [0.0; 3],
            accel: [0.0; 3],
            attitude: [1.0, 0.0, 0.0, 0.0],
            velocity: [0.0; 3],
            altitude: 0.0,
            flags: 0,
        };
        let steps = [flag::USABLE, flag::USABLE, flag::SATURATED, flag::USABLE];
        let out: Vec<_> = steps.iter().filter_map(|&f| r.push(&x(f))).collect();
        assert_eq!(out.len(), 1);
        assert!(!out[0].has(flag::USABLE) && out[0].has(flag::SATURATED));
    }
}
