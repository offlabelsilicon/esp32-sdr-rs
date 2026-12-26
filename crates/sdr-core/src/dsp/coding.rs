//! CRC-16 checksums and PN9 data whitening shared across packet protocols.

/// Bit-level MSB-first CRC-16-CCITT (`poly = 0x1021`, `init = 0xFFFF`).
///
/// Used by Nordic nRF24L01+ / Beken BK2425 Enhanced `ShockBurst`, whose 9-bit
/// Packet Control Field breaks byte alignment before the payload.
#[must_use]
pub fn crc16_ccitt_bits(bits: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in bits {
        let msb = (crc >> 15) & 1;
        crc <<= 1;
        if (msb ^ u16::from(b & 1)) != 0 {
            crc ^= 0x1021;
        }
    }
    crc
}

/// Byte-level MSB-first CRC-16-CCITT (`poly = 0x1021`, `init = 0xFFFF`, 16-entry nibble LUT).
#[must_use]
pub fn crc16_ccitt_bytes(data: &[u8]) -> u16 {
    const LUT: [u16; 16] = [
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7, 0x8108, 0x9129, 0xA14A,
        0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    ];
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        let hi = usize::from(((crc >> 12) as u8) ^ (byte >> 4));
        crc = (crc << 4) ^ LUT[hi];
        let lo = usize::from(((crc >> 12) as u8) ^ (byte & 0x0F));
        crc = (crc << 4) ^ LUT[lo];
    }
    crc
}

/// TI CC2510 hardware CRC-16 (`poly = 0x8005`, `init = 0xFFFF`, MSB-first).
#[must_use]
pub fn crc16_cc2510(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        let mut cur = byte;
        for _ in 0..8 {
            let msb = ((crc >> 15) ^ u16::from(cur >> 7)) & 1;
            crc <<= 1;
            if msb != 0 {
                crc ^= 0x8005;
            }
            cur <<= 1;
        }
    }
    crc
}

/// Applies TI CC2510 PN9 data whitening/de-whitening in place (`init = 0x01FF`, `x^9 + x^5 + 1`).
///
/// Data whitening XORs the packet with a pseudo-random bitstream so long runs of
/// `0` or `1` bytes do not starve the receiver's clock recovery or bias the FM
/// threshold. Each iteration outputs the low 8 LFSR bits and advances the 9-bit
/// Fibonacci LFSR by 8 steps in parallel (`lo4` computes the first 4 feedback
/// bits from `lfsr[3:0] ^ lfsr[8:5]`, and `hi4` computes the next 4 feedback
/// bits from `lfsr[7:4]` and `lo4`).
pub fn pn9_xor(data: &mut [u8]) {
    let mut lfsr: u16 = 0x01FF;
    for byte in data.iter_mut() {
        *byte ^= (lfsr & 0xFF) as u8;
        let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
        let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
        lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_known_vector() {
        assert_eq!(crc16_ccitt_bytes(b"123456789"), 0x29B1);
        let mut bits = [0u8; 72];
        for (i, &byte) in b"123456789".iter().enumerate() {
            for b in 0..8 {
                bits[i * 8 + b] = (byte >> (7 - b)) & 1;
            }
        }
        assert_eq!(crc16_ccitt_bits(&bits), 0x29B1);
    }
}
