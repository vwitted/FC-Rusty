//! Rangefinder protocols shared by the flight controller and the range module.
//!
//! - `ptgc12x`: PTGC-12X laser rangefinder (5-1200 m) wire protocol.
//! - `tfmini`:  Benewake TFmini Plus LiDAR (0.1-12 m) wire protocol.
//! - `link`:    the frame the range module sends to the flight controller.
//! - `crc8`:    CRC-8 used by `link`.
//!
//! Everything here is pure: no I/O, no clocks, no allocation. Timestamps are
//! the caller's business.
//!
//! Conventions, for every reading in this crate:
//!   - `range_m` is SLANT range along the sensor boresight, metres. Mounting
//!     orientation and vehicle attitude are applied by the consumer.
//!   - `sigma_m` is the 1-sigma uncertainty of that reading, metres.

#![cfg_attr(not(test), no_std)]

pub mod crc8;
pub mod link;
pub mod ptgc12x;
pub mod tfmini;

/// Which physical sensor produced a reading.
///
/// The discriminant is the source id carried on the link (`link` module).
/// Ids are permanent: never renumber, only append.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum RangeSource {
    Ptgc12x = 1,
    TfminiPlus = 2,
}

impl RangeSource {
    pub const fn id(self) -> u8 {
        self as u8
    }

    pub const fn from_id(id: u8) -> Option<Self> {
        match id {
            1 => Some(Self::Ptgc12x),
            2 => Some(Self::TfminiPlus),
            _ => None,
        }
    }
}

/// Outcome of one measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RangeReading {
    /// A valid range with its 1-sigma uncertainty.
    Valid { range_m: f32, sigma_m: f32 },
    /// The sensor answered but had no usable return (no target, out of
    /// range, too weak or saturated). Proves the sensor is alive.
    NoReturn,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn source_ids_round_trip() {
        for s in [RangeSource::Ptgc12x, RangeSource::TfminiPlus] {
            assert_eq!(RangeSource::from_id(s.id()), Some(s));
        }
        assert_eq!(RangeSource::from_id(0), None);
        assert_eq!(RangeSource::from_id(3), None);
    }
}
