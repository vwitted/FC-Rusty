//! Range module -> flight controller link frame.
//!
//! One frame per sensor reading, valid or not, so the FC can tell "no
//! return" (sensor alive) from "nothing arriving" (link or sensor dead).
//! UART 115200 8N1. At ~103 frames/s (TFmini Plus 100 Hz + PTGC-12X ~3 Hz)
//! the link uses ~1.6 kB/s of ~11.5 kB/s.
//!
//! Layout, 16 bytes, multi-byte fields little-endian:
//!
//! | off | size | field    | meaning                                          |
//! |-----|------|----------|--------------------------------------------------|
//! | 0   | 2    | sync     | `A5 5A`                                          |
//! | 2   | 1    | version  | `VERSION`; frames with another value are dropped |
//! | 3   | 1    | source   | `RangeSource` id                                 |
//! | 4   | 1    | status   | 0 = valid range, 1 = no return                   |
//! | 5   | 2    | seq      | per-source counter, wrapping                     |
//! | 7   | 4    | range_mm | slant range, mm (0 when no return)               |
//! | 11  | 2    | sigma_mm | 1-sigma, mm, saturating (0 when no return)       |
//! | 13  | 2    | age_ms   | measurement time -> transmit time, saturating    |
//! | 15  | 1    | crc      | CRC-8/DVB-S2 over bytes 2..15                    |
//!
//! `age_ms` lets the FC place the measurement in time: t_meas = t_rx - age.
//! It includes the module's estimate of the sensor's own internal latency,
//! which neither sensor's datasheet specifies; see range-module.

use crate::crc8::crc8;
use crate::{RangeReading, RangeSource};

pub const SYNC: [u8; 2] = [0xA5, 0x5A];
pub const VERSION: u8 = 1;
pub const FRAME_LEN: usize = 16;
pub const BAUD: u32 = 115_200;

const STATUS_VALID: u8 = 0;
const STATUS_NO_RETURN: u8 = 1;

/// One reading as carried on the link.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Measurement {
    pub source: RangeSource,
    pub reading: RangeReading,
    pub seq: u16,
    pub age_ms: u16,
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

pub fn encode(m: &Measurement) -> [u8; FRAME_LEN] {
    let (status, range_mm, sigma_mm) = match m.reading {
        RangeReading::Valid { range_m, sigma_m } => {
            // A zero sigma would claim a perfect measurement; floor at 1 mm.
            let sigma = to_mm(sigma_m, u32::from(u16::MAX)).max(1) as u16;
            (STATUS_VALID, to_mm(range_m, u32::MAX), sigma)
        }
        RangeReading::NoReturn => (STATUS_NO_RETURN, 0, 0),
    };
    let mut f = [0u8; FRAME_LEN];
    f[0..2].copy_from_slice(&SYNC);
    f[2] = VERSION;
    f[3] = m.source.id();
    f[4] = status;
    f[5..7].copy_from_slice(&m.seq.to_le_bytes());
    f[7..11].copy_from_slice(&range_mm.to_le_bytes());
    f[11..13].copy_from_slice(&sigma_mm.to_le_bytes());
    f[13..15].copy_from_slice(&m.age_ms.to_le_bytes());
    f[15] = crc8(&f[2..15]);
    f
}

/// Why a complete, CRC-valid frame was still rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reject {
    Version(u8),
    Source(u8),
    Status(u8),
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

    pub fn push(&mut self, b: u8) -> Option<Measurement> {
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

fn decode_body(f: &[u8; FRAME_LEN]) -> Result<Measurement, Reject> {
    if f[2] != VERSION {
        return Err(Reject::Version(f[2]));
    }
    let source = RangeSource::from_id(f[3]).ok_or(Reject::Source(f[3]))?;
    let u16_at = |i: usize| u16::from_le_bytes([f[i], f[i + 1]]);
    let reading = match f[4] {
        STATUS_VALID => {
            let mm = u32::from_le_bytes([f[7], f[8], f[9], f[10]]);
            RangeReading::Valid {
                range_m: mm as f32 * 0.001,
                sigma_m: f32::from(u16_at(11)) * 0.001,
            }
        }
        STATUS_NO_RETURN => RangeReading::NoReturn,
        s => return Err(Reject::Status(s)),
    };
    Ok(Measurement { source, reading, seq: u16_at(5), age_ms: u16_at(13) })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid(source: RangeSource, range_m: f32, sigma_m: f32, seq: u16, age_ms: u16) -> Measurement {
        Measurement { source, reading: RangeReading::Valid { range_m, sigma_m }, seq, age_ms }
    }

    fn decode_all(d: &mut Decoder, bytes: &[u8]) -> Vec<Measurement> {
        bytes.iter().filter_map(|&b| d.push(b)).collect()
    }

    #[test]
    fn layout_is_as_documented() {
        let f = encode(&valid(RangeSource::TfminiPlus, 1.234, 0.025, 0x0102, 7));
        assert_eq!(&f[0..5], &[0xA5, 0x5A, VERSION, 2, 0]);
        assert_eq!(&f[5..7], &[0x02, 0x01]);
        assert_eq!(u32::from_le_bytes([f[7], f[8], f[9], f[10]]), 1234);
        assert_eq!(u16::from_le_bytes([f[11], f[12]]), 25);
        assert_eq!(u16::from_le_bytes([f[13], f[14]]), 7);
        assert_eq!(f[15], crc8(&f[2..15]));
    }

    #[test]
    fn round_trips_both_sources_and_no_return() {
        let ms = [
            valid(RangeSource::TfminiPlus, 0.10, 0.025, 0, 6),
            valid(RangeSource::Ptgc12x, 1199.9, 2.75, 65535, 250),
            Measurement { source: RangeSource::Ptgc12x, reading: RangeReading::NoReturn, seq: 9, age_ms: 0 },
        ];
        let mut d = Decoder::new();
        let bytes: Vec<u8> = ms.iter().flat_map(encode).collect();
        let out = decode_all(&mut d, &bytes);
        assert_eq!(out.len(), 3);
        for (a, b) in ms.iter().zip(&out) {
            assert_eq!((a.source, a.seq, a.age_ms), (b.source, b.seq, b.age_ms));
            match (a.reading, b.reading) {
                (RangeReading::Valid { range_m: r0, sigma_m: s0 }, RangeReading::Valid { range_m: r1, sigma_m: s1 }) => {
                    // 1 mm quantisation; f32 at 1200 m resolves ~0.1 mm.
                    assert!((r0 - r1).abs() <= 0.0006, "{r0} {r1}");
                    assert!((s0 - s1).abs() <= 0.0006, "{s0} {s1}");
                }
                (x, y) => assert_eq!(x, y),
            }
        }
    }

    #[test]
    fn saturates_and_floors() {
        let f = encode(&valid(RangeSource::Ptgc12x, 5.0, 100.0, 0, 0));
        assert_eq!(u16::from_le_bytes([f[11], f[12]]), u16::MAX);
        let f = encode(&valid(RangeSource::Ptgc12x, 5.0, 0.0, 0, 0));
        assert_eq!(u16::from_le_bytes([f[11], f[12]]), 1);
        let f = encode(&valid(RangeSource::Ptgc12x, -1.0, 0.1, 0, 0));
        assert_eq!(u32::from_le_bytes([f[7], f[8], f[9], f[10]]), 0);
    }

    #[test]
    fn resyncs_after_garbage_and_corruption() {
        let good = encode(&valid(RangeSource::TfminiPlus, 2.0, 0.03, 5, 6));
        let mut bad = encode(&valid(RangeSource::TfminiPlus, 3.0, 0.03, 4, 6));
        bad[9] ^= 0x10;
        let mut bytes = vec![0x00, 0xA5, 0xA5];
        bytes.extend_from_slice(&bad);
        bytes.extend_from_slice(&good[..7]); // truncated frame
        bytes.extend_from_slice(&good);
        let mut d = Decoder::new();
        let out = decode_all(&mut d, &bytes);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].seq, 5);
        assert!(d.crc_errors >= 1);
    }

    #[test]
    fn every_single_bit_flip_is_caught() {
        let good = encode(&valid(RangeSource::TfminiPlus, 2.0, 0.03, 5, 6));
        for byte in 2..FRAME_LEN {
            for bit in 0..8 {
                let mut f = good;
                f[byte] ^= 1 << bit;
                let mut d = Decoder::new();
                assert!(decode_all(&mut d, &f).is_empty(), "byte {byte} bit {bit}");
            }
        }
    }

    #[test]
    fn unknown_version_source_and_status_are_rejected() {
        let base = encode(&valid(RangeSource::TfminiPlus, 2.0, 0.03, 5, 6));
        for (idx, val, why) in [(2, 2, Reject::Version(2)), (3, 9, Reject::Source(9)), (4, 7, Reject::Status(7))] {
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
        // link measurements, so a receiver can tell which peer is attached.
        let mut bytes = crate::ptgc12x::encode_simple(crate::ptgc12x::cmd::CONTINUOUS).to_vec();
        bytes.extend_from_slice(&[0x59, 0x59, 0xC8, 0x00, 0xE8, 0x03, 0xC8, 0x08, 0x00]);
        let mut d = Decoder::new();
        assert!(decode_all(&mut d, &bytes.repeat(50)).is_empty());
    }
}
