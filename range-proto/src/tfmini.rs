//! Benewake TFmini Plus LiDAR (ToF, 850 nm, UART 115200 8N1, LVTTL 3.3 V).
//!
//! Source: TFmini Plus User Manual, REV 01/04/2024.
//!
//! Output frame (standard format, the default; section 5.3), 9 bytes:
//!   `59 59 DistL DistH StrL StrH TempL TempH CHK`
//!   - Little-endian u16 fields.
//!   - Dist is in centimetres. A command can switch the unit to mm; this
//!     parser assumes the default cm and the module never changes it.
//!   - CHK = low 8 bits of the sum of bytes 0..7.
//!   - Temperature in degC = Temp / 8 - 256.
//!   - When Strength < 100 or Strength == 65535 (overexposed) the sensor
//!     reports Dist = 0: no reliable return (section 5.4).
//!
//! Command frame (section 7.3): `5A LEN ID PAYLOAD.. CHK`, LEN counts every
//! byte including header and checksum, CHK = low 8 bits of the sum of all
//! preceding bytes. Settings persist only after `SAVE_SETTINGS` and about
//! 1 s of waiting (section 7.4, note 4).
//!
//! Performance (sections 2.3-2.5):
//!   - Range 0.1-12 m on a 90 % white target, 0.1-4 m on 10 % black.
//!     0-0.1 m is a blind zone with unreliable output.
//!   - Accuracy +/-5 cm for 0.1-5 m, +/-1 % for 5-12 m.
//!   - Repeatability (1 sigma) is a fitted function of strength and frame
//!     rate; see `repeat_sigma_m`.
//!   - Frame rate 1000/n Hz, default 100 Hz. FOV 3.6 deg: the spot is
//!     ~6 cm per metre of range, and a spot straddling an edge reports a
//!     distance between the two surfaces.
//!   - Mirrors, glass, water and wet tiles can give wrong distances, not
//!     just missing ones.
//!
//! Electrical: 5 V +/- 0.5 V, 110 mA average, 140 mA peak. No reverse
//! polarity or over-voltage protection.

use crate::RangeReading;

pub const HEADER: u8 = 0x59;
pub const FRAME_LEN: usize = 9;
pub const BAUD: u32 = 115_200;
/// Factory-default output rate.
pub const DEFAULT_RATE_HZ: f32 = 100.0;

/// Below this strength the sensor marks the distance unreliable.
pub const MIN_STRENGTH: u16 = 100;
/// Strength value meaning the receiver is overexposed.
pub const STRENGTH_SATURATED: u16 = 0xFFFF;
/// Blind zone: shorter readings are unreliable.
pub const MIN_RANGE_CM: u16 = 10;
/// Specified maximum range; the output field never exceeds it.
pub const MAX_RANGE_CM: u16 = 1200;
/// Range resolution, metres (one centimetre count).
pub const RESOLUTION_M: f32 = 0.01;

pub mod cmd {
    /// Command header.
    pub const HEADER: u8 = 0x5A;
    pub const GET_VERSION: u8 = 0x01;
    pub const SYSTEM_RESET: u8 = 0x02;
    pub const FRAME_RATE: u8 = 0x03;
    pub const TRIGGER: u8 = 0x04;
    pub const OUTPUT_FORMAT: u8 = 0x05;
    pub const BAUD_RATE: u8 = 0x06;
    pub const OUTPUT_ENABLE: u8 = 0x07;
    pub const SAVE_SETTINGS: u8 = 0x11;
}

fn sum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |a, &b| a.wrapping_add(b))
}

/// Encode a command frame into `out`; returns the frame length.
/// Panics if `out` is shorter than `payload.len() + 4`.
pub fn encode_command(id: u8, payload: &[u8], out: &mut [u8]) -> usize {
    let n = payload.len() + 4;
    out[0] = cmd::HEADER;
    out[1] = n as u8;
    out[2] = id;
    out[3..3 + payload.len()].copy_from_slice(payload);
    out[n - 1] = sum(&out[..n - 1]);
    n
}

/// One decoded output frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Frame {
    pub dist_cm: u16,
    pub strength: u16,
    pub temp_raw: u16,
}

impl Frame {
    pub fn temperature_c(&self) -> f32 {
        f32::from(self.temp_raw) / 8.0 - 256.0
    }

    /// Distance in cm if the sensor and this driver both consider it
    /// reliable: strength in range and distance inside 0.1-12 m.
    pub fn valid_dist_cm(&self) -> Option<u16> {
        let strength_ok = self.strength >= MIN_STRENGTH && self.strength != STRENGTH_SATURATED;
        let dist_ok = (MIN_RANGE_CM..=MAX_RANGE_CM).contains(&self.dist_cm);
        (strength_ok && dist_ok).then_some(self.dist_cm)
    }
}

/// Byte-at-a-time parser that resynchronises after garbage, dropped bytes
/// or bad checksums.
#[derive(Debug, Default)]
pub struct Parser {
    buf: [u8; FRAME_LEN],
    len: usize,
    pub checksum_errors: u32,
}

impl Parser {
    pub const fn new() -> Self {
        Self { buf: [0; FRAME_LEN], len: 0, checksum_errors: 0 }
    }

    pub fn reset(&mut self) {
        self.len = 0;
    }

    pub fn push(&mut self, b: u8) -> Option<Frame> {
        if !self.accept(b) || self.len < FRAME_LEN {
            return None;
        }
        self.len = 0;
        let f = self.buf;
        if sum(&f[..8]) == f[8] {
            let u = |i: usize| u16::from_le_bytes([f[i], f[i + 1]]);
            return Some(Frame { dist_cm: u(2), strength: u(4), temp_raw: u(6) });
        }
        self.checksum_errors = self.checksum_errors.wrapping_add(1);
        // A header may be hidden inside the bad frame (e.g. `59 59 59 ..`
        // where the real header starts at the second byte). Rescan the
        // tail; eight bytes cannot complete a frame, so nothing is lost.
        for &x in &f[1..] {
            self.accept(x);
        }
        None
    }

    /// Advance the header/length state machine. Returns false if `b` was rejected.
    fn accept(&mut self, b: u8) -> bool {
        if self.len < 2 && b != HEADER {
            self.len = 0;
            return false;
        }
        self.buf[self.len] = b;
        self.len += 1;
        true
    }
}

// ---- Uncertainty ----

/// Repeatability (1 sigma), metres, from the manual's fit (section 2.4):
///   sigma[cm] = p00 + p10 x + p01 y + p20 x^2 + p11 x y,
///   x = log10(strength), y = log10(frame rate in Hz).
/// The fit goes negative at very high strength; it is clamped at zero, and
/// `sigma_m` adds the accuracy term so the result never reaches zero.
pub fn repeat_sigma_m(strength: u16, rate_hz: f32) -> f32 {
    const P00: f32 = 0.9758;
    const P10: f32 = -0.6072;
    const P01: f32 = 1.175;
    const P20: f32 = 0.09501;
    const P11: f32 = -0.2904;
    let x = libm::log10f(f32::from(strength.max(1)));
    let y = libm::log10f(rate_hz.max(1.0));
    let cm = P00 + P10 * x + P01 * y + P20 * x * x + P11 * x * y;
    cm.max(0.0) * 0.01
}

/// Absolute accuracy bound, metres: +/-5 cm to 5 m, +/-1 % beyond.
pub fn accuracy_bound_m(range_m: f32) -> f32 {
    if range_m <= 5.0 { 0.05 } else { 0.01 * range_m }
}

/// 1-sigma uncertainty, metres, for one reading.
///
/// Combines the strength-dependent repeatability with the accuracy bound,
/// taken as 2 sigma (the manual does not state its confidence level; the
/// PTGC-12X bound is treated the same way). Added in quadrature: the
/// accuracy term is a slowly varying bias, the repeatability term is
/// per-frame noise, and the consumer sees their sum. The 1 cm
/// quantisation (sigma = res / sqrt(12)) is added the same way.
pub fn sigma_m(range_m: f32, strength: u16, rate_hz: f32) -> f32 {
    let rep = repeat_sigma_m(strength, rate_hz);
    let acc = accuracy_bound_m(range_m) / 2.0;
    let quant_var = RESOLUTION_M * RESOLUTION_M / 12.0;
    libm::sqrtf(rep * rep + acc * acc + quant_var)
}

/// The published reading for one frame, at output rate `rate_hz`.
pub fn reading(f: &Frame, rate_hz: f32) -> RangeReading {
    match f.valid_dist_cm() {
        Some(cm) => {
            let range_m = f32::from(cm) * 0.01;
            RangeReading::Valid { range_m, sigma_m: sigma_m(range_m, f.strength, rate_hz) }
        }
        None => RangeReading::NoReturn,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame_bytes(dist: u16, strength: u16, temp: u16) -> Vec<u8> {
        let mut f = vec![0x59, 0x59];
        f.extend_from_slice(&dist.to_le_bytes());
        f.extend_from_slice(&strength.to_le_bytes());
        f.extend_from_slice(&temp.to_le_bytes());
        f.push(sum(&f));
        f
    }

    fn feed(p: &mut Parser, bytes: &[u8]) -> Vec<Frame> {
        bytes.iter().filter_map(|&b| p.push(b)).collect()
    }

    #[test]
    fn decodes_little_endian_fields() {
        let mut p = Parser::new();
        let out = feed(&mut p, &frame_bytes(0x0123, 0x0456, 2248));
        assert_eq!(out, vec![Frame { dist_cm: 0x0123, strength: 0x0456, temp_raw: 2248 }]);
        // 2248 / 8 - 256 = 25 degC.
        assert!((out[0].temperature_c() - 25.0).abs() < 1e-6);
    }

    #[test]
    fn resyncs_after_garbage_and_bad_checksum() {
        let mut p = Parser::new();
        let mut bytes = vec![0x00, 0x59, 0x12, 0xFF];
        let mut bad = frame_bytes(100, 500, 2248);
        bad[8] ^= 0x01;
        bytes.extend_from_slice(&bad);
        bytes.extend_from_slice(&frame_bytes(250, 800, 2248));
        let out = feed(&mut p, &bytes);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].dist_cm, 250);
        assert_eq!(p.checksum_errors, 1);
    }

    #[test]
    fn header_inside_stream_is_found() {
        // An extra 0x59 before the real header must not lose the frame.
        let mut p = Parser::new();
        let mut bytes = vec![0x59];
        bytes.extend_from_slice(&frame_bytes(300, 900, 2248));
        let out = feed(&mut p, &bytes);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].dist_cm, 300);
    }

    #[test]
    fn validity_follows_the_manual() {
        let f = |dist_cm, strength| Frame { dist_cm, strength, temp_raw: 0 };
        assert_eq!(f(250, 500).valid_dist_cm(), Some(250));
        // Sensor-flagged: distance forced to 0.
        assert_eq!(f(0, 50).valid_dist_cm(), None);
        // Weak or saturated even if a distance is reported (e.g. the
        // "distance under threshold" setting was changed from 0).
        assert_eq!(f(1200, 99).valid_dist_cm(), None);
        assert_eq!(f(300, 0xFFFF).valid_dist_cm(), None);
        // Blind zone and beyond spec.
        assert_eq!(f(9, 5000).valid_dist_cm(), None);
        assert_eq!(f(10, 5000).valid_dist_cm(), Some(10));
        assert_eq!(f(1201, 5000).valid_dist_cm(), None);
        assert_eq!(reading(&f(0, 50), 100.0), RangeReading::NoReturn);
    }

    #[test]
    fn repeatability_matches_the_fit() {
        // Hand evaluation at strength 1000 (x = 3), 100 Hz (y = 2):
        // 0.9758 - 1.8216 + 2.35 + 0.85509 - 1.7424 = 0.61689 cm.
        let s = repeat_sigma_m(1000, 100.0);
        assert!((s - 0.0061689).abs() < 1e-6, "{s}");
        // Weaker return, noisier.
        assert!(repeat_sigma_m(150, 100.0) > s);
        // The fit goes negative near saturation; clamped.
        assert_eq!(repeat_sigma_m(65000, 100.0), 0.0);
    }

    #[test]
    fn sigma_includes_accuracy_floor() {
        // Strong return at 2 m: repeatability ~0, floor = 5 cm / 2 plus
        // 1 cm quantisation.
        let s = sigma_m(2.0, 65000, 100.0);
        let expect = libm::sqrtf(0.025 * 0.025 + 0.0001 / 12.0);
        assert!((s - expect).abs() < 1e-6, "{s}");
        // At 10 m the bound is 1 % = 10 cm, sigma >= 5 cm.
        assert!(sigma_m(10.0, 65000, 100.0) >= 0.05 - 1e-6);
        match reading(&Frame { dist_cm: 200, strength: 1000, temp_raw: 0 }, 100.0) {
            RangeReading::Valid { range_m, sigma_m } => {
                assert!((range_m - 2.0).abs() < 1e-6);
                assert!(sigma_m > 0.025 && sigma_m < 0.026, "{sigma_m}");
            }
            r => panic!("{r:?}"),
        }
    }

    #[test]
    fn command_encoding_matches_manual_examples() {
        let mut out = [0u8; 16];
        // Section 7.2: frame rate 1000 Hz -> 5A 06 03 E8 03 4E.
        let n = encode_command(cmd::FRAME_RATE, &1000u16.to_le_bytes(), &mut out);
        assert_eq!(&out[..n], &[0x5A, 0x06, 0x03, 0xE8, 0x03, 0x4E]);
        // Table 11: save settings 5A 04 11 6F; enable output 5A 05 07 01 67.
        let n = encode_command(cmd::SAVE_SETTINGS, &[], &mut out);
        assert_eq!(&out[..n], &[0x5A, 0x04, 0x11, 0x6F]);
        let n = encode_command(cmd::OUTPUT_ENABLE, &[1], &mut out);
        assert_eq!(&out[..n], &[0x5A, 0x05, 0x07, 0x01, 0x67]);
        // Not checked: the manual's strength-threshold example (section
        // 5.7, `5A 07 22 0A B0 04 00`) ends in 00 rather than the sum,
        // so the sensor apparently skips the check for some commands.
    }
}
