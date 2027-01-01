//! Raw IMU capture on the bench, for two measurements.
//!
//! **Tap**: knock the frame and record how it rings. The frequencies are where
//! the frame passes rotor vibration on to the gyro.
//!
//! **Swing**: hang the frame on two strings, twist it, and record it turning
//! back and forth. The period gives the moment of inertia about the vertical.
//!
//! The build (`imu-capture`) reads both IMUs at 8 kHz, unfiltered, and drives
//! no motors. `examples/fit_modes.rs` and `examples/fit_inertia.rs` read the
//! dump.
//!
//! Body FRD. Counts are the fused IMU's: `GYRO_LSB_PER_DPS`, `ACCEL_LSB_PER_G`.

#![allow(dead_code)]

const PI: f32 = core::f32::consts::PI;

pub const FS_HZ: f32 = 8000.0;
/// As drivers::icm42688, which a host build does not have.
pub const GYRO_LSB_PER_DPS: f32 = 16.384;
pub const ACCEL_LSB_PER_G: f32 = 2048.0;

/// Samples of a tap: 0.51 s, which separates tones 4 Hz apart.
pub const TAP_LEN: usize = 4096;
/// Of these, kept from before the tap.
pub const TAP_BEFORE: usize = 128;
/// Change of acceleration that counts as a tap, g, against a mean over
/// `TAP_MEAN` samples.
pub const TAP_G: f32 = 0.5;
pub const TAP_MEAN: f32 = 800.0;

/// A swing is 60 s of means of 40 samples: 200 Hz.
pub const SWING_EVERY: usize = 40;
pub const SWING_LEN: usize = 12_000;

/// One reading: gyro, then accelerometer, counts.
pub type Counts = [i16; 6];

/// A buffer that keeps what came just before a trigger.
pub struct ImuCapture<const N: usize> {
    buf: [Counts; N],
    /// Where the next sample goes, and how many are held.
    head: usize,
    len: usize,
    /// Samples still to take after the trigger.
    left: Option<usize>,
    /// Part of the buffer not used by this capture. Counted this way so that
    /// a new one is all zeros, and a static one takes no flash.
    spare: usize,
}

impl<const N: usize> ImuCapture<N> {
    pub const fn new() -> Self {
        Self { buf: [[0; 6]; N], head: 0, len: 0, left: None, spare: 0 }
    }

    fn length(&self) -> usize {
        N - self.spare
    }

    /// Empty it, for a capture of `length` samples, in place: the buffer is
    /// too large to build on a task's stack.
    pub fn restart(&mut self, length: usize) {
        self.head = 0;
        self.len = 0;
        self.left = None;
        self.spare = N - length.clamp(1, N);
    }

    /// The event is now: keep up to `before` samples already held, and take
    /// the rest of the length after it.
    pub fn trigger(&mut self, before: usize) {
        if self.left.is_none() {
            self.len = self.len.min(before).min(self.length());
            self.left = Some(self.length() - self.len);
        }
    }

    /// Returns true once the capture is complete. Further samples are
    /// ignored.
    pub fn push(&mut self, s: Counts) -> bool {
        match self.left.as_mut() {
            Some(0) => return true,
            Some(n) => *n -= 1,
            None => {}
        }
        self.buf[self.head] = s;
        self.head = (self.head + 1) % self.length();
        self.len = (self.len + 1).min(self.length());
        self.left == Some(0)
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Oldest first.
    pub fn get(&self, i: usize) -> Counts {
        self.buf[(self.head + self.length() - self.len + i) % self.length()]
    }
}

/// Finds a tap: acceleration suddenly away from its recent mean.
pub struct TapDetector {
    mean: Option<[f32; 3]>,
    /// Samples to let the mean settle before listening.
    wait: u32,
}

impl TapDetector {
    pub const fn new() -> Self {
        Self { mean: None, wait: 4000 }
    }

    pub fn push(&mut self, s: &Counts) -> bool {
        let a = [3, 4, 5].map(|i| s[i] as f32 / ACCEL_LSB_PER_G);
        let mean = self.mean.get_or_insert(a);
        let mut off = 0.0;
        for i in 0..3 {
            let d = a[i] - mean[i];
            off += d * d;
            mean[i] += d / TAP_MEAN;
        }
        if self.wait > 0 {
            self.wait -= 1;
            return false;
        }
        off > TAP_G * TAP_G
    }
}

// ---- Dump format ----

/// Samples per line of a dump.
pub const PER_LINE: usize = 4;
pub const LINE_LEN: usize = PER_LINE * 12;

pub fn encode(samples: [Counts; PER_LINE]) -> [u8; LINE_LEN] {
    let mut b = [0u8; LINE_LEN];
    for (i, v) in samples.iter().flatten().enumerate() {
        b[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
    }
    b
}

/// What one line of a dump says. Everything else is `None`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Line {
    /// A capture begins: its number, whether it is a swing, and its
    /// sample rate as measured, Hz.
    Run { number: u32, swing: bool, fs_hz: f32 },
    /// Samples, of which the first is number `first`.
    Samples { first: u32, samples: [Counts; PER_LINE] },
}

/// `IMUCAP_RUN,<number>,<tap|swing>,<Hz>` or `IMUCAP,<first>,[hex bytes]`.
pub fn parse_line(line: &str) -> Option<Line> {
    if let Some(i) = line.find("IMUCAP_RUN,") {
        let mut f = line[i..].split(',').skip(1).map(str::trim);
        let number = f.next()?.parse().ok()?;
        let swing = match f.next()? {
            "swing" => true,
            "tap" => false,
            _ => return None,
        };
        return Some(Line::Run { number, swing, fs_hz: f.next()?.parse().ok()? });
    }
    let text = &line[line.find("IMUCAP,")? + 7..];
    let (first, hex) = text.split_once(',')?;
    let b: [u8; LINE_LEN] = crate::flight_log::parse_hex(hex)?;
    let samples = core::array::from_fn(|s| {
        core::array::from_fn(|i| i16::from_le_bytes([b[12 * s + 2 * i], b[12 * s + 2 * i + 1]]))
    });
    Some(Line::Samples { first: first.trim().parse().ok()?, samples })
}

// ---- Tap: resonances ----

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Peak {
    pub hz: f32,
    /// RMS of the steady tone that would give this peak, in the units of the
    /// samples. A ring that dies away starts larger. 0 marks an unused entry.
    pub size: f32,
    /// Frequency over half-power width. The capture's length limits it to
    /// about hz/3: a higher one reads as that.
    pub q: f32,
}

/// Range searched, Hz. Below it the frame swings on its support.
pub const MODES_FROM: usize = 20;
pub const MODES_TO: usize = 1000;

/// Weight of sample `i` of `n`: full at the tap, where the ringing is
/// strongest, and falling smoothly to the end. It rises over the samples
/// from before the tap.
fn window(i: usize, n: usize) -> f32 {
    let rise = (n * TAP_BEFORE / TAP_LEN).max(1);
    let x = if i < rise {
        1.0 - i as f32 / rise as f32
    } else {
        (i - rise) as f32 / (n - rise) as f32
    };
    0.5 + 0.5 * libm::cosf(PI * x)
}

/// Strongest resonances in a tap, strongest first. `channels` are summed by
/// power, so that one mode seen on two axes is one peak.
pub fn mode_peaks(channels: &[&[f32]], fs_hz: f32) -> [Peak; 5] {
    const BINS: usize = MODES_TO - MODES_FROM + 1;
    let mut power = [0.0f32; BINS];
    for x in channels {
        let n = x.len();
        if n < 16 {
            continue;
        }
        let mean = x.iter().sum::<f32>() / n as f32;
        let total: f32 = (0..n).map(|i| window(i, n)).sum();
        for (bin, p) in power.iter_mut().enumerate() {
            // Goertzel. Scaled so that a steady tone gives its mean square.
            let w = 2.0 * PI * (bin + MODES_FROM) as f32 / fs_hz;
            let c = 2.0 * libm::cosf(w);
            let (mut s1, mut s2) = (0.0f32, 0.0f32);
            for (i, v) in x.iter().enumerate() {
                let s0 = (v - mean) * window(i, n) + c * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            *p += (s1 * s1 + s2 * s2 - c * s1 * s2) * 2.0 / (total * total);
        }
    }
    let mut floor = power;
    floor.sort_unstable_by(f32::total_cmp);
    let floor = floor[BINS / 2];

    let mut out = [Peak::default(); 5];
    let mut free = [true; BINS];
    let mut found = 0;
    while found < out.len() {
        let Some(top) = (1..BINS - 1)
            .filter(|&i| free[i] && power[i] >= power[i - 1] && power[i] > power[i + 1])
            .max_by(|&a, &b| power[a].total_cmp(&power[b]))
        else {
            break;
        };
        // Ten times the middle of the spectrum and a tenth of the strongest
        // tone, or it is only their ripple.
        let least = (10.0 * floor).max(0.01 * out[0].size * out[0].size);
        if power[top] < least || power[top] <= 0.0 {
            break;
        }
        let (a, b, c) = (power[top - 1], power[top], power[top + 1]);
        let bend = a - 2.0 * b + c;
        let shift = if bend < 0.0 { 0.5 * (a - c) / bend } else { 0.0 };
        let edge = |step: isize| {
            let mut i = top;
            loop {
                let next = i as isize + step;
                if next < 0 || next >= BINS as isize {
                    return i as f32;
                }
                let next = next as usize;
                if power[next] <= 0.5 * b {
                    let t = (power[i] - 0.5 * b) / (power[i] - power[next]);
                    return i as f32 + step as f32 * t;
                }
                i = next;
            }
        };
        let width = (edge(1) - edge(-1)).max(0.1);
        let hz = (top + MODES_FROM) as f32 + shift;
        // Broader than that it is a ripple on the slope of a real one.
        if hz / width >= 3.0 {
            out[found] = Peak { hz, size: libm::sqrtf(b), q: hz / width };
            found += 1;
        }
        // Its slopes are not further modes.
        let mut i = top;
        while i > 0 && power[i - 1] <= power[i] {
            i -= 1;
        }
        let from = i;
        i = top;
        while i + 1 < BINS && power[i + 1] <= power[i] {
            i += 1;
        }
        free[from..=i].fill(false);
        free[top.saturating_sub(5)..(top + 6).min(BINS)].fill(false);
    }
    out
}

// ---- Swing: inertia ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Swing {
    /// 0 roll, 1 pitch, 2 yaw: the body axis that hung vertically.
    pub axis: usize,
    pub period_s: f32,
    /// Standard error of the period, s.
    pub error_s: f32,
    /// Whole swings used.
    pub swings: u32,
    /// Largest twist, deg.
    pub amplitude_deg: f32,
    /// Share of the turning that was about `axis`.
    pub purity: f32,
}

/// Period of a swing from body rates, deg/s. `None` without at least five
/// swings.
pub fn swing_period(rates: &[[f32; 3]], fs_hz: f32) -> Option<Swing> {
    let n = rates.len();
    if n < 10 {
        return None;
    }
    let mean: [f32; 3] =
        core::array::from_fn(|a| rates.iter().map(|r| r[a]).sum::<f32>() / n as f32);
    let power: [f32; 3] = core::array::from_fn(|a| {
        rates.iter().map(|r| (r[a] - mean[a]) * (r[a] - mean[a])).sum::<f32>() / n as f32
    });
    let axis = (0..3).max_by(|&a, &b| power[a].total_cmp(&power[b]))?;
    let size = libm::sqrtf(power[axis]);
    if !(size > 0.5) {
        return None; // it did not turn
    }
    // Times of upward crossings, after the signal has been clearly negative:
    // ripple near zero must not count twice. It decays, so the threshold is
    // against its recent size.
    let (mut recent, mut low) = (size, false);
    let (mut k, mut st, mut skt, mut stt) = (0u32, 0.0f64, 0.0f64, 0.0f64);
    let (mut first, mut peak) = (None, 0.0f32);
    let mut last = 0.0f32;
    for (i, r) in rates.iter().enumerate() {
        let v = r[axis] - mean[axis];
        peak = peak.max(libm::fabsf(v));
        recent = libm::fabsf(v).max(recent * (1.0 - 0.2 / fs_hz));
        if v < -0.3 * recent {
            low = true;
        }
        if low && v >= 0.0 && i > 0 {
            low = false;
            let t = (i as f32 - v / (v - last)) as f64 / fs_hz as f64;
            let t = t - *first.get_or_insert(t);
            st += t;
            skt += k as f64 * t;
            stt += t * t;
            k += 1;
        }
        last = v;
    }
    if k < 6 {
        return None;
    }
    // Straight line through crossing time against its number.
    let m = k as f64;
    let (sk, skk) = (m * (m - 1.0) / 2.0, (m - 1.0) * m * (2.0 * m - 1.0) / 6.0);
    let den = m * skk - sk * sk;
    let period = (m * skt - sk * st) / den;
    let start = (st - period * sk) / m;
    let miss = stt - start * st - period * skt;
    let error = libm::sqrt((miss.max(0.0) / (m - 2.0)) * m / den);
    let period_s = period as f32;
    Some(Swing {
        axis,
        period_s,
        error_s: error as f32,
        swings: k - 1,
        amplitude_deg: peak * period_s / (2.0 * PI),
        purity: power[axis] / power.iter().sum::<f32>(),
    })
}

/// Moment of inertia, kg·m², about the vertical axis of a body hung on two
/// equal vertical strings `length_m` long and `separation_m` apart, its
/// centre of gravity midway between them.
pub fn inertia_from_swing(mass_kg: f32, separation_m: f32, length_m: f32, period_s: f32) -> f32 {
    mass_kg * crate::airframe::GRAVITY * separation_m * separation_m * period_s * period_s
        / (16.0 * PI * PI * length_m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::sensors::Rng;

    fn sample(n: i16) -> Counts {
        [n, 0, 0, 0, 0, -2048]
    }

    #[test]
    fn what_came_before_the_trigger_is_kept() {
        let mut c: ImuCapture<64> = ImuCapture::new();
        c.restart(40);
        for n in 0..1000 {
            assert!(!c.push(sample(n)));
        }
        c.trigger(10);
        let mut n = 1000;
        while !c.push(sample(n)) {
            n += 1;
        }
        assert_eq!(c.len(), 40);
        let got: Vec<i16> = (0..40).map(|i| c.get(i)[0]).collect();
        assert_eq!(got, (990..1030).collect::<Vec<i16>>());
        // Complete: later samples change nothing.
        assert!(c.push(sample(7)) && c.get(39)[0] == 1029);
    }

    #[test]
    fn an_early_trigger_gives_a_full_length_capture() {
        let mut c: ImuCapture<64> = ImuCapture::new();
        c.restart(40);
        for n in 0..3 {
            c.push(sample(n));
        }
        c.trigger(10);
        let more = (3..).take_while(|&n| !c.push(sample(n))).count() + 1;
        assert_eq!((more, c.len(), c.get(0)[0], c.get(39)[0]), (37, 40, 0, 39));
    }

    #[test]
    fn a_tap_is_heard_and_handling_is_not() {
        let mut d = TapDetector::new();
        let at = |g: f32| [0, 0, 0, 0, 0, (-g * ACCEL_LSB_PER_G) as i16];
        // Noise, and the frame swinging slowly through a quarter g.
        for k in 0..40_000 {
            let t = k as f32 / FS_HZ;
            let g = 1.0 + 0.25 * libm::sinf(2.0 * PI * 0.7 * t) + 0.05 * libm::sinf(900.0 * t);
            assert!(!d.push(&at(g)), "at {t} s");
        }
        assert!(d.push(&at(1.9)));
    }

    #[test]
    fn a_dump_is_read_back() {
        let s: [Counts; PER_LINE] = core::array::from_fn(|k| [k as i16, -1, 32767, -32768, 5, -2048]);
        let hex: Vec<String> = encode(s).iter().map(|b| format!("{b:02x}")).collect();
        let line = format!("3.2 INFO  IMUCAP,128,[{}]", hex.join(", "));
        assert_eq!(parse_line(&line), Some(Line::Samples { first: 128, samples: s }));
        assert_eq!(
            parse_line("INFO IMUCAP_RUN,3,swing,200.1"),
            Some(Line::Run { number: 3, swing: true, fs_hz: 200.1 })
        );
        for other in ["IMUCAP_END,3", "IMUCAP,0,[01]", "IMUCAP_RUN,3,jump,200", "tap 1: hold still"] {
            assert_eq!(parse_line(other), None, "{other}");
        }
    }

    /// Two decaying tones in noise, as a tapped arm gives.
    #[test]
    fn mode_peaks_finds_two_tones() {
        let mut rng = Rng::new(5);
        let ring = |t: f32, hz: f32, decay: f32| {
            if t < 0.0 { 0.0 } else { libm::expf(-t / decay) * libm::sinf(2.0 * PI * hz * t) }
        };
        let x: Vec<f32> = (0..TAP_LEN)
            .map(|i| {
                let t = (i as f32 - TAP_BEFORE as f32) / FS_HZ;
                30.0 * ring(t, 95.0, 0.1) + 15.0 * ring(t, 210.0, 0.06) + rng.normal()
            })
            .collect();
        let p = mode_peaks(&[&x], FS_HZ);
        assert!((p[0].hz - 95.0).abs() < 2.0 && (p[1].hz - 210.0).abs() < 2.0, "{p:?}");
        assert!(p[0].size > p[1].size && p[1].size > 3.0 * p[2].size, "{p:?}");
    }

    #[test]
    fn mode_peaks_measures_a_steady_tone_and_ignores_noise() {
        let x: Vec<f32> =
            (0..TAP_LEN).map(|i| 4.0 + 10.0 * libm::sinf(2.0 * PI * 150.4 * i as f32 / FS_HZ)).collect();
        let p = mode_peaks(&[&x], FS_HZ);
        assert!((p[0].hz - 150.4).abs() < 0.3 && (p[0].size - 7.07).abs() < 0.4, "{p:?}");
        let mut rng = Rng::new(9);
        let noise: Vec<f32> = (0..TAP_LEN).map(|_| rng.normal()).collect();
        assert!(mode_peaks(&[&noise], FS_HZ).iter().all(|p| p.size < 0.15), "noise alone");
        assert_eq!(mode_peaks(&[], FS_HZ), [Peak::default(); 5]);
    }

    /// I → period by the small-angle equation of motion, integrated, and
    /// back. Checks the formula and not only its inverse.
    #[test]
    fn swing_formula_inverts_the_motion() {
        let (inertia, mass, d, l) = (0.0062f32, 0.75f32, 0.25f32, 1.1f32);
        let fs = 200.0;
        // Restoring torque of two strings: m·g·(d/2)²/L per radian.
        let k = (mass * crate::airframe::GRAVITY * 0.25 * d * d / l) as f64;
        let (mut angle, mut rate) = (0.17f64, 0.0f64);
        let mut rng = Rng::new(3);
        let mut rates = Vec::new();
        for i in 0..SWING_LEN * 50 {
            let dt = 1.0 / (fs as f64 * 50.0);
            rate += (-k / inertia as f64 * angle - 0.05 * rate) * dt;
            angle += rate * dt;
            if i % 50 == 0 {
                // With the frame also swaying, and a gyro offset.
                let t = i as f32 * dt as f32;
                let sway = 1.5 * libm::sinf(2.0 * PI * 0.47 * t);
                let r = (rate as f32).to_degrees();
                rates.push([0.5 + sway + 0.1 * rng.normal(), -0.3 + sway, 0.4 + r + 0.1 * rng.normal()]);
            }
        }
        let s = swing_period(&rates, fs).unwrap();
        assert_eq!(s.axis, 2);
        assert!(s.swings > 10 && s.purity > 0.8, "{s:?}");
        let back = inertia_from_swing(mass, d, l, s.period_s);
        assert!((back / inertia - 1.0).abs() < 0.005, "{back} from {s:?}");
        assert!((s.amplitude_deg - 9.7).abs() < 1.0, "{s:?}");
    }

    #[test]
    fn no_swing_gives_no_period() {
        let mut rng = Rng::new(3);
        let still: Vec<[f32; 3]> = (0..2000).map(|_| [0.05 * rng.normal(); 3]).collect();
        assert_eq!(swing_period(&still, 200.0), None);
        assert_eq!(swing_period(&[], 200.0), None);
    }
}
