// range.rs — Source-agnostic range measurement, as published to the estimator.
//
// Every rangefinder path (the direct-wired PTGC-12X today; a combined
// rangefinder module later) publishes this one type, so the consumer does
// not depend on how the sensor is attached.
//
// Conventions:
//   - `range_m` is SLANT range along the sensor boresight, metres. The
//     boresight direction in the body frame is flight-controller
//     configuration, not part of the sample; the consumer applies it and
//     the vehicle attitude.
//   - `sigma_m` is a 1-sigma standard deviation, metres, for that reading.
//   - Samples are published for every range reply, valid or not, so a
//     consumer can tell "no return" (link alive) from "nothing arriving"
//     (link dead: no samples at all).

// `RangeSource` and `RangeReading` are defined in the shared `range-proto`
// crate so the range module and the FC agree on them; source ids are the
// ones carried on the module link.
pub use range_proto::{RangeReading, RangeSource};

/// One range measurement.
#[cfg(feature = "firmware")]
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct RangeSample {
    pub source: RangeSource,
    pub reading: RangeReading,
    /// When the flight controller received the frame.
    pub t_rx: embassy_time::Instant,
    /// Milliseconds between measurement and transmission, if the sender
    /// reports it. `None` means unknown (the PTGC-12X does not report it).
    pub age_ms: Option<u16>,
    /// Per-source sample counter, wrapping. Consecutive samples differ by
    /// one; a larger step means samples were missed (dropped on the wire,
    /// or overwritten in the latest-value-wins signal before being read).
    pub seq: u16,
}

#[cfg(feature = "firmware")]
impl RangeSample {
    /// Best estimate of when the measurement was taken: receive time
    /// minus the reported age, or receive time if the age is unknown.
    pub fn t_meas(&self) -> embassy_time::Instant {
        let age = embassy_time::Duration::from_millis(u64::from(self.age_ms.unwrap_or(0)));
        self.t_rx.checked_sub(age).unwrap_or(self.t_rx)
    }
}
