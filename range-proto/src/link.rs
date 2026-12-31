//! Range module -> flight controller link frame, version 2.
//!
//! Division of labour: the module knows its sensors, so it applies each
//! sensor's validity rules (signal strength, specified range window) and
//! attaches a 1-sigma that covers every known error source (accuracy,
//! repeatability, resolution). The FC is sensor-agnostic: it fuses every
//! range by its sigma and age, and each decision gates on the uncertainty
//! it needs. The source id is for logging; the FC must not branch on it.
//!
//! Two frame kinds, both 16 bytes, multi-byte fields little-endian, UART
//! 115200 8N1:
//!
//! Range frame: one per VALID reading. Readings are never combined or
//! repeated, so each one is an independent measurement for the FC's filter.
//!
//! | off | size | field    | meaning                                        |
//! |-----|------|----------|------------------------------------------------|
//! | 0   | 2    | sync     | `A5 5A`                                        |
//! | 2   | 1    | version  | `VERSION`; other values are dropped            |
//! | 3   | 1    | kind     | 1 = range                                      |
//! | 4   | 1    | source   | `RangeSource` id                               |
//! | 5   | 2    | seq      | per-source counter of range frames, wrapping   |
//! | 7   | 4    | range_mm | slant range, mm                                |
//! | 11  | 2    | sigma_mm | 1-sigma, mm, saturating, never 0               |
//! | 13  | 2    | age_ms   | measurement time -> transmit time, saturating  |
//! | 15  | 1    | crc      | CRC-8/DVB-S2 over bytes 2..15                  |
//!
//! Status frame: periodic (`STATUS_PERIOD_MS`), so the FC can tell "module
//! alive, nothing in range" from "link dead" without per-reading no-return
//! frames.
//!
//! | off | size | field    | meaning                                        |
//! |-----|------|----------|------------------------------------------------|
//! | 0-2 |      |          | as above                                       |
//! | 3   | 1    | kind     | 2 = status                                     |
//! | 4   | 1    | reserved | 0                                              |
//! | 5   | 2    | seq      | status-frame counter, wrapping                 |
//! | 7   | 8    | health   | byte 6 + id = `SensorHealth` of source `id`    |
//! | 15  | 1    | crc      | as above                                       |
//!
//! `age_ms` lets the FC place the measurement in time: t_meas = t_rx - age.
//! It includes the module's estimate of each sensor's internal latency,
//! which neither datasheet specifies; see range-module.
//!
//! Load: ~103 range frames/s (TFmini Plus 100 Hz + PTGC-12X ~3 Hz) when
//! both are in range, plus 5 status frames/s: ~1.7 kB/s of ~11.5 kB/s.

use crate::RangeSource;
use crate::crc8::crc8;

pub const SYNC: [u8; 2] = [0xA5, 0x5A];
pub const VERSION: u8 = 2;
pub const FRAME_LEN: usize = 16;
pub const BAUD: u32 = 115_200;
/// The module sends a status frame this often.
pub const STATUS_PERIOD_MS: u32 = 200;
/// Health slots in a status frame: source ids 1..=MAX_SOURCES.
pub const MAX_SOURCES: usize = 8;

const KIND_RANGE: u8 = 1;
const KIND_STATUS: u8 = 2;

/// One valid range reading.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RangeMeasurement {
    pub source: RangeSource,
    pub range_m: f32,
    pub sigma_m: f32,
    pub seq: u16,
    pub age_ms: u16,
}

/// A sensor's state as the module sees it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum SensorHealth {
    /// No frame received from the sensor since the module booted.
    #[default]
    Absent = 0,
    /// Frames arriving; the latest reading was not valid.
    NoTarget = 1,
    /// Frames arriving; the latest reading was valid and was sent.
    InRange = 2,
    /// Frames were arriving and stopped.
    Silent = 3,
}

impl SensorHealth {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Absent),
            1 => Some(Self::NoTarget),
            2 => Some(Self::InRange),
            3 => Some(Self::Silent),
            _ => None,
        }
    }
}

/// Module status: one health value per source id.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    pub seq: u16,
    /// Index = source id - 1.
    pub health: [SensorHealth; MAX_SOURCES],
}

impl Status {
    pub fn get(&self, source: RangeSource) -> SensorHealth {
        self.health[usize::from(source.id()) - 1]
    }

    pub fn set(&mut self, source: RangeSource, h: SensorHealth) {
        self.health[usize::from(source.id()) - 1] = h;
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Message {
    Range(RangeMeasurement),
    Status(Status),
}

/// Metres to millimetres, rounded, saturating at `max`.
fn to_mm(m: f32, max: u32) -> u32 {
    let mm = m * 1000.0 + 0.5;
    if mm <= 0.0 {
        0
    } else if mm >= max as f32 {
        max
    } else {
        mm as u32
    }
}

fn header(kind: u8) -> [u8; FRAME_LEN] {
    let mut f = [0u8; FRAME_LEN];
    f[0..2].copy_from_slice(&SYNC);
    f[2] = VERSION;
    f[3] = kind;
    f
}

fn seal(mut f: [u8; FRAME_LEN]) -> [u8; FRAME_LEN] {
    f[15] = crc8(&f[2..15]);
    f
}

pub fn encode_range(m: &RangeMeasurement) -> [u8; FRAME_LEN] {
    let mut f = header(KIND_RANGE);
    f[4] = m.source.id();
    f[5..7].copy_from_slice(&m.seq.to_le_bytes());
    f[7..11].copy_from_slice(&to_mm(m.range_m, u32::MAX).to_le_bytes());
    // A zero sigma would claim a perfect measurement; floor at 1 mm.
    let sigma = to_mm(m.sigma_m, u32::from(u16::MAX)).max(1) as u16;
    f[11..13].copy_from_slice(&sigma.to_le_bytes());
    f[13..15].copy_from_slice(&m.age_ms.to_le_bytes());
    seal(f)
}

pub fn encode_status(s: &Status) -> [u8; FRAME_LEN] {
    let mut f = header(KIND_STATUS);
    f[5..7].copy_from_slice(&s.seq.to_le_bytes());
    for (i, h) in s.health.iter().enumerate() {
        f[7 + i] = *h as u8;
    }
    seal(f)
}

/// Why a complete, CRC-valid frame was still rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reject {
    Version(u8),
    Kind(u8),
    Source(u8),
    Health(u8),
}

/// Byte-at-a-time decoder that resynchronises after garbage, dropped
/// bytes or CRC failures.
#[derive(Debug, Default)]
pub struct Decoder {
    buf: [u8; FRAME_LEN],
    len: usize,
    pub crc_errors: u32,
    pub rejected: u32,
    pub last_reject: Option<Reject>,
}

impl Decoder {
    pub const fn new() -> Self {
        Self { buf: [0; FRAME_LEN], len: 0, crc_errors: 0, rejected: 0, last_reject: None }
    }

    pub fn reset(&mut self) {
        self.len = 0;
    }

    pub fn push(&mut self, b: u8) -> Option<Message> {
        if !self.accept(b) || self.len < FRAME_LEN {
            return None;
        }
        self.len = 0;
        let f = self.buf;
        if crc8(&f[2..15]) != f[15] {
            self.crc_errors = self.crc_errors.wrapping_add(1);
            // Rescan the tail for a sync hidden inside the bad frame.
            // Fifteen bytes cannot complete a frame, so nothing is lost.
            for &x in &f[1..] {
                self.accept(x);
            }
            return None;
        }
        match decode_body(&f) {
            Ok(m) => Some(m),
            Err(r) => {
                self.rejected = self.rejected.wrapping_add(1);
                self.last_reject = Some(r);
                None
            }
        }
    }

    /// Advance the sync/length state machine. Returns false if `b` was rejected.
    fn accept(&mut self, b: u8) -> bool {
        match self.len {
            0 if b != SYNC[0] => return false,
            1 if b != SYNC[1] => {
                // `A5 A5 5A`: the second A5 may be the real sync.
                self.len = usize::from(b == SYNC[0]);
                return false;
            }
            _ => {}
        }
        self.buf[self.len] = b;
        self.len += 1;
        true
    }
}

fn decode_body(f: &[u8; FRAME_LEN]) -> Result<Message, Reject> {
    if f[2] != VERSION {
        return Err(Reject::Version(f[2]));
    }
    let u16_at = |i: usize| u16::from_le_bytes([f[i], f[i + 1]]);
    match f[3] {
        KIND_RANGE => {
            let source = RangeSource::from_id(f[4]).ok_or(Reject::Source(f[4]))?;
            let mm = u32::from_le_bytes([f[7], f[8], f[9], f[10]]);
            Ok(Message::Range(RangeMeasurement {
                source,
                range_m: mm as f32 * 0.001,
                sigma_m: f32::from(u16_at(11)) * 0.001,
                seq: u16_at(5),
                age_ms: u16_at(13),
            }))
        }
        KIND_STATUS => {
            let mut s = Status { seq: u16_at(5), ..Status::default() };
            for i in 0..MAX_SOURCES {
                s.health[i] = SensorHealth::from_u8(f[7 + i]).ok_or(Reject::Health(f[7 + i]))?;
            }
            Ok(Message::Status(s))
        }
        k => Err(Reject::Kind(k)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn range(source: RangeSource, range_m: f32, sigma_m: f32, seq: u16, age_ms: u16) -> RangeMeasurement {
        RangeMeasurement { source, range_m, sigma_m, seq, age_ms }
    }

    fn decode_all(d: &mut Decoder, bytes: &[u8]) -> Vec<Message> {
        bytes.iter().filter_map(|&b| d.push(b)).collect()
    }

    #[test]
    fn range_layout_is_as_documented() {
        let f = encode_range(&range(RangeSource::TfminiPlus, 1.234, 0.025, 0x0102, 7));
        assert_eq!(&f[0..5], &[0xA5, 0x5A, VERSION, KIND_RANGE, 2]);
        assert_eq!(&f[5..7], &[0x02, 0x01]);
        assert_eq!(u32::from_le_bytes([f[7], f[8], f[9], f[10]]), 1234);
        assert_eq!(u16::from_le_bytes([f[11], f[12]]), 25);
        assert_eq!(u16::from_le_bytes([f[13], f[14]]), 7);
        assert_eq!(f[15], crc8(&f[2..15]));
    }

    #[test]
    fn status_layout_is_as_documented() {
        let mut s = Status { seq: 0x0304, ..Status::default() };
        s.set(RangeSource::Ptgc12x, SensorHealth::Silent);
        s.set(RangeSource::TfminiPlus, SensorHealth::InRange);
        let f = encode_status(&s);
        assert_eq!(&f[0..5], &[0xA5, 0x5A, VERSION, KIND_STATUS, 0]);
        assert_eq!(&f[5..7], &[0x04, 0x03]);
        // byte 6 + id
        assert_eq!(f[7], SensorHealth::Silent as u8);
        assert_eq!(f[8], SensorHealth::InRange as u8);
        assert!(f[9..15].iter().all(|&b| b == 0));
    }

    #[test]
    fn round_trips_ranges_and_status() {
        let mut st = Status { seq: 9, ..Status::default() };
        st.set(RangeSource::TfminiPlus, SensorHealth::NoTarget);
        let msgs = [
            Message::Range(range(RangeSource::TfminiPlus, 0.10, 0.025, 0, 6)),
            Message::Status(st),
            Message::Range(range(RangeSource::Ptgc12x, 1199.9, 2.75, 65535, 250)),
        ];
        let bytes: Vec<u8> = msgs
            .iter()
            .flat_map(|m| match m {
                Message::Range(r) => encode_range(r),
                Message::Status(s) => encode_status(s),
            })
            .collect();
        let mut d = Decoder::new();
        let out = decode_all(&mut d, &bytes);
        assert_eq!(out.len(), 3);
        assert_eq!(out[1], msgs[1]);
        for (a, b) in [(&msgs[0], &out[0]), (&msgs[2], &out[2])] {
            let (Message::Range(a), Message::Range(b)) = (a, b) else { panic!("{b:?}") };
            assert_eq!((a.source, a.seq, a.age_ms), (b.source, b.seq, b.age_ms));
            // 1 mm quantisation; f32 at 1200 m resolves ~0.1 mm.
            assert!((a.range_m - b.range_m).abs() <= 0.0006, "{a:?} {b:?}");
            assert!((a.sigma_m - b.sigma_m).abs() <= 0.0006, "{a:?} {b:?}");
        }
    }

    #[test]
    fn saturates_and_floors() {
        let mm = |f: [u8; FRAME_LEN]| (u32::from_le_bytes([f[7], f[8], f[9], f[10]]), u16::from_le_bytes([f[11], f[12]]));
        assert_eq!(mm(encode_range(&range(RangeSource::Ptgc12x, 5.0, 100.0, 0, 0))).1, u16::MAX);
        assert_eq!(mm(encode_range(&range(RangeSource::Ptgc12x, 5.0, 0.0, 0, 0))).1, 1);
        assert_eq!(mm(encode_range(&range(RangeSource::Ptgc12x, -1.0, 0.1, 0, 0))).0, 0);
    }

    #[test]
    fn resyncs_after_garbage_and_corruption() {
        let good = encode_range(&range(RangeSource::TfminiPlus, 2.0, 0.03, 5, 6));
        let mut bad = encode_range(&range(RangeSource::TfminiPlus, 3.0, 0.03, 4, 6));
        bad[9] ^= 0x10;
        let mut bytes = vec![0x00, 0xA5, 0xA5];
        bytes.extend_from_slice(&bad);
        bytes.extend_from_slice(&good[..7]); // truncated frame
        bytes.extend_from_slice(&good);
        let mut d = Decoder::new();
        let out = decode_all(&mut d, &bytes);
        assert_eq!(out.len(), 1);
        assert!(matches!(out[0], Message::Range(RangeMeasurement { seq: 5, .. })));
        assert!(d.crc_errors >= 1);
    }

    #[test]
    fn every_single_bit_flip_is_caught() {
        let frames = [
            encode_range(&range(RangeSource::TfminiPlus, 2.0, 0.03, 5, 6)),
            encode_status(&Status::default()),
        ];
        for good in frames {
            for byte in 2..FRAME_LEN {
                for bit in 0..8 {
                    let mut f = good;
                    f[byte] ^= 1 << bit;
                    let mut d = Decoder::new();
                    assert!(decode_all(&mut d, &f).is_empty(), "byte {byte} bit {bit}");
                }
            }
        }
    }

    #[test]
    fn unknown_fields_are_rejected() {
        let r = encode_range(&range(RangeSource::TfminiPlus, 2.0, 0.03, 5, 6));
        let s = encode_status(&Status::default());
        for (base, idx, val, why) in [
            (r, 2, 1, Reject::Version(1)),
            (r, 3, 7, Reject::Kind(7)),
            (r, 4, 9, Reject::Source(9)),
            (s, 8, 4, Reject::Health(4)),
        ] {
            let mut f = base;
            f[idx] = val;
            f[15] = crc8(&f[2..15]);
            let mut d = Decoder::new();
            assert!(decode_all(&mut d, &f).is_empty());
            assert_eq!(d.last_reject, Some(why));
        }
    }

    #[test]
    fn foreign_protocols_never_decode() {
        // PTGC-12X and TFmini Plus frames on the same wire must not produce
        // link messages, so a receiver can tell which peer is attached.
        let mut bytes = crate::ptgc12x::encode_simple(crate::ptgc12x::cmd::CONTINUOUS).to_vec();
        bytes.extend_from_slice(&[0x55, 0xAA, 0x89, 0x01, 0x00, 0x00, 0x64, 0xED]);
        bytes.extend_from_slice(&[0x59, 0x59, 0xC8, 0x00, 0xE8, 0x03, 0xC8, 0x08, 0x00]);
        let mut d = Decoder::new();
        assert!(decode_all(&mut d, &bytes.repeat(50)).is_empty());
    }
}
