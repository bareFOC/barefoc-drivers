//! # crc — CRC-8 Implementation for TMAG5273 I2C Data Integrity
//!
//! Implements CRC-8 calculation per TI TMAG5273 Datasheet Section 6.5.1.3.6
//! using polynomial $x^8 + x^2 + x + 1$ (`0x07`) with initial value `0xFF`.

/// Update a running CRC-8 state with additional bytes using polynomial `0x07`.
#[inline]
pub fn crc8_update(mut crc: u8, data: &[u8]) -> u8 {
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if (crc & 0x80) != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Calculate CRC-8 over a slice of bytes using polynomial `0x07` and initial value `0xFF`.
#[inline]
pub fn crc8(data: &[u8]) -> u8 {
    crc8_update(0xFF, data)
}

/// Verify 5-byte I2C read chunks (`[d0, d1, d2, d3, crc8]`) and unpack data bytes into `out`.
///
/// Per TI TMAG5273 Datasheet Section 6.5.1.3.6, when `CRC_EN = 1` the sensor appends
/// one CRC-8 byte after every 4 data bytes. Returns `Err((expected_wire_crc, computed_crc))`
/// on mismatch.
pub(crate) fn verify_and_unpack_chunks(wire: &[u8], out: &mut [u8]) -> Result<(), (u8, u8)> {
    let mut out_offset = 0;
    for chunk in wire.chunks_exact(5) {
        let computed = crc8(&chunk[..4]);
        let rx_crc = chunk[4];
        if rx_crc != computed {
            return Err((rx_crc, computed));
        }
        let copy_len = (out.len() - out_offset).min(4);
        out[out_offset..out_offset + copy_len].copy_from_slice(&chunk[..copy_len]);
        out_offset += copy_len;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test vectors directly taken from TI TMAG5273 Datasheet Section 6.5.1.3.6:
    /// - 00h -> F3h
    /// - FFh -> 00h
    /// - 80h -> 7Ah
    /// - 4Ch -> 10h
    /// - E0h -> 5Dh
    /// - 00000000h -> D1h
    /// - FFFFFFFFh -> 0Fh
    #[test]
    fn test_datasheet_crc_vectors() {
        assert_eq!(crc8(&[0x00]), 0xF3);
        assert_eq!(crc8(&[0xFF]), 0x00);
        assert_eq!(crc8(&[0x80]), 0x7A);
        assert_eq!(crc8(&[0x4C]), 0x10);
        assert_eq!(crc8(&[0xE0]), 0x5D);
        assert_eq!(crc8(&[0x00, 0x00, 0x00, 0x00]), 0xD1);
        assert_eq!(crc8(&[0xFF, 0xFF, 0xFF, 0xFF]), 0x0F);
    }
}
