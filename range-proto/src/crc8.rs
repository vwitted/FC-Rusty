//! CRC-8/DVB-S2: polynomial 0xD5, initial value 0, no reflection, no final
//! XOR. The same CRC as CRSF (src/drivers/crsf.rs), chosen for its Hamming
//! distance on short frames. Bitwise rather than table-driven: the link
//! carries about 100 frames per second, so speed does not matter.

pub const POLY: u8 = 0xD5;

pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ POLY } else { crc << 1 };
        }
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dvb_s2_check_value() {
        // Standard check value for CRC-8/DVB-S2 over ASCII "123456789".
        assert_eq!(crc8(b"123456789"), 0xBC);
    }

    #[test]
    fn empty_is_zero() {
        assert_eq!(crc8(&[]), 0);
    }
}
