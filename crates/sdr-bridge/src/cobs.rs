//! Zero-allocation COBS (Consistent Overhead Byte Stuffing) encoder/decoder
//! with trailing Little-Endian CRC-16-CCITT and streaming byte-by-byte framer.
//!
//! Wire framing: `[COBS(payload || crc16_le)][0x00]`. Every `0x00` byte on the
//! wire is strictly a frame boundary, enabling instant resynchronization after
//! UART/USB noise or partial host connects with zero heap allocation.

use sdr_core::dsp::crc16_ccitt_bytes;

/// Errors returned by COBS encoding, decoding, or CRC verification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CobsError {
    /// Destination buffer cannot fit the encoded or decoded output.
    BufferTooSmall,
    /// Input contained an unexpected `0x00` delimiter or truncated block.
    Malformed,
    /// Trailing CRC-16-CCITT did not match payload contents.
    BadCrc,
}

/// Worst-case COBS-encoded length for `raw_len` bytes (excluding trailing `0x00`).
#[must_use]
#[inline]
pub const fn max_encoded_len(raw_len: usize) -> usize {
    if raw_len == 0 {
        1
    } else {
        raw_len + raw_len.div_ceil(254)
    }
}

/// COBS-encodes `src` into `dst` (without the trailing `0x00` delimiter).
/// Returns the number of encoded bytes written into `dst`.
///
/// # Errors
/// Returns [`CobsError::BufferTooSmall`] if `dst` cannot hold the encoded output.
pub fn cobs_encode(src: &[u8], dst: &mut [u8]) -> Result<usize, CobsError> {
    if dst.len() < max_encoded_len(src.len()) {
        return Err(CobsError::BufferTooSmall);
    }
    if src.is_empty() {
        dst[0] = 1;
        return Ok(1);
    }

    let mut code_idx = 0usize;
    let mut write_idx = 1usize;
    let mut code = 1u8;

    for &b in src {
        if b == 0 {
            dst[code_idx] = code;
            code_idx = write_idx;
            write_idx += 1;
            code = 1;
        } else {
            dst[write_idx] = b;
            write_idx += 1;
            code += 1;
            if code == 0xFF {
                dst[code_idx] = code;
                code_idx = write_idx;
                write_idx += 1;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;
    Ok(write_idx)
}

/// COBS-decodes `src` (excluding any trailing `0x00` delimiter) into `dst`.
/// Returns the number of decoded bytes written into `dst`.
///
/// # Errors
/// Returns [`CobsError::Malformed`] on corrupt framing or [`CobsError::BufferTooSmall`].
pub fn cobs_decode(src: &[u8], dst: &mut [u8]) -> Result<usize, CobsError> {
    if src.is_empty() {
        return Err(CobsError::Malformed);
    }
    let mut read_idx = 0usize;
    let mut write_idx = 0usize;

    while read_idx < src.len() {
        let code = src[read_idx];
        if code == 0 {
            return Err(CobsError::Malformed);
        }
        read_idx += 1;
        let run = usize::from(code) - 1;
        if read_idx + run > src.len() {
            return Err(CobsError::Malformed);
        }
        if write_idx + run > dst.len() {
            return Err(CobsError::BufferTooSmall);
        }
        for _ in 0..run {
            let b = src[read_idx];
            if b == 0 {
                return Err(CobsError::Malformed);
            }
            dst[write_idx] = b;
            read_idx += 1;
            write_idx += 1;
        }
        if code < 0xFF && read_idx < src.len() {
            if write_idx >= dst.len() {
                return Err(CobsError::BufferTooSmall);
            }
            dst[write_idx] = 0;
            write_idx += 1;
        }
    }
    Ok(write_idx)
}

/// Appends LE CRC-16-CCITT to `payload`, COBS-encodes the result into `out`,
/// and appends the trailing `0x00` frame delimiter. Returns total wire bytes.
///
/// # Errors
/// Returns [`CobsError::BufferTooSmall`] if `out` is too small.
pub fn encode_framed_packet(payload: &[u8], out: &mut [u8]) -> Result<usize, CobsError> {
    let raw_len = payload.len() + 2;
    if out.len() < max_encoded_len(raw_len) + 1 {
        return Err(CobsError::BufferTooSmall);
    }
    let crc = crc16_ccitt_bytes(payload).to_le_bytes();

    // Stream-encode `payload` followed by `crc` directly into `out` (zero scratch copy!).
    let mut code_idx = 0usize;
    let mut write_idx = 1usize;
    let mut code = 1u8;

    for &b in payload.iter().chain(crc.iter()) {
        if b == 0 {
            out[code_idx] = code;
            code_idx = write_idx;
            write_idx += 1;
            code = 1;
        } else {
            out[write_idx] = b;
            write_idx += 1;
            code += 1;
            if code == 0xFF {
                out[code_idx] = code;
                code_idx = write_idx;
                write_idx += 1;
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    out[write_idx] = 0x00;
    Ok(write_idx + 1)
}

/// Decodes one COBS-encoded frame (`wire` with or without trailing `0x00`) into `out`
/// and verifies its trailing LE CRC-16-CCITT. Returns payload byte length (excluding CRC).
///
/// # Errors
/// Returns [`CobsError::Malformed`], [`CobsError::BufferTooSmall`], or [`CobsError::BadCrc`].
pub fn decode_framed_packet(wire: &[u8], out: &mut [u8]) -> Result<usize, CobsError> {
    let body = wire.strip_suffix(&[0]).unwrap_or(wire);
    let n = cobs_decode(body, out)?;
    if n < 2 {
        return Err(CobsError::Malformed);
    }
    let pay_len = n - 2;
    let got_crc = u16::from_le_bytes([out[pay_len], out[pay_len + 1]]);
    let calc_crc = crc16_ccitt_bytes(&out[..pay_len]);
    if got_crc != calc_crc {
        return Err(CobsError::BadCrc);
    }
    Ok(pay_len)
}

/// Stateful, zero-heap COBS + CRC-16 byte-stream accumulator for UART / USB-Serial-JTAG.
///
/// Feed incoming bytes via [`Self::push_byte`]; whenever a `0x00` frame delimiter
/// arrives, the accumulated frame is COBS-decoded and CRC-verified into `out`.
pub struct CobsStreamDecoder<const MAX_WIRE: usize> {
    buf: [u8; MAX_WIRE],
    len: usize,
    overflowed: bool,
}

impl<const MAX_WIRE: usize> CobsStreamDecoder<MAX_WIRE> {
    /// Creates an empty decoder suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_WIRE],
            len: 0,
            overflowed: false,
        }
    }

    /// Resets any partially accumulated frame.
    pub fn reset(&mut self) {
        self.len = 0;
        self.overflowed = false;
    }

    /// Feeds one raw wire byte. Returns:
    /// - `Ok(None)`: still accumulating bytes (or empty delimiter skipped).
    /// - `Ok(Some(n))`: complete, CRC-verified payload written to `out[..n]`.
    /// - `Err(e)`: frame delimiter arrived, but frame overflowed, was malformed, or failed CRC.
    ///
    /// # Errors
    /// Returns [`CobsError`] when a delimited frame fails decoding or CRC verification.
    pub fn push_byte(&mut self, byte: u8, out: &mut [u8]) -> Result<Option<usize>, CobsError> {
        if byte == 0 {
            let n = self.len;
            let ovf = self.overflowed;
            self.len = 0;
            self.overflowed = false;
            if ovf {
                return Err(CobsError::BufferTooSmall);
            }
            if n == 0 {
                return Ok(None);
            }
            return decode_framed_packet(&self.buf[..n], out).map(Some);
        }

        if self.len < MAX_WIRE {
            self.buf[self.len] = byte;
            self.len += 1;
        } else {
            self.overflowed = true;
        }
        Ok(None)
    }
}

impl<const MAX_WIRE: usize> Default for CobsStreamDecoder<MAX_WIRE> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cobs_roundtrip_edge_cases() {
        let mut enc = [0u8; 320];
        let mut dec = [0u8; 320];

        // Empty, all-zeros, single byte, embedded zeros, and 260 non-zero bytes (> 254).
        let mut long_nz = [0x5Au8; 260];
        long_nz[127] = 0xA5;
        let cases: &[&[u8]] = &[
            &[],
            &[0],
            &[0, 0, 0],
            &[1, 2, 3],
            &[0, 1, 0, 2, 0],
            &long_nz,
        ];

        for &src in cases {
            let ne = cobs_encode(src, &mut enc).expect("encode");
            assert!(!enc[..ne].contains(&0), "COBS output must contain no 0x00");
            let nd = cobs_decode(&enc[..ne], &mut dec).expect("decode");
            assert_eq!(&dec[..nd], src);
        }
    }

    #[test]
    fn framed_stream_decoder_handles_fragmentation_and_bad_crc() {
        let pay = [0x10, 0x00, 0x01, 0x00, 0xDE, 0xAD, 0xBE, 0xEF];
        let mut wire = [0u8; 64];
        let n = encode_framed_packet(&pay, &mut wire).expect("frame");
        assert_eq!(wire[n - 1], 0x00);

        let mut dec = CobsStreamDecoder::<64>::new();
        let mut out = [0u8; 64];
        let mut got = None;
        for &b in &wire[..n] {
            if let Some(len) = dec.push_byte(b, &mut out).expect("push") {
                got = Some(len);
            }
        }
        assert_eq!(got, Some(pay.len()));
        assert_eq!(&out[..pay.len()], &pay);

        // Flip a byte inside the wire frame -> must reject with BadCrc and recover cleanly.
        wire[3] ^= 0x01;
        let mut saw_err = None;
        for &b in &wire[..n] {
            if let Err(e) = dec.push_byte(b, &mut out) {
                saw_err = Some(e);
            }
        }
        assert_eq!(saw_err, Some(CobsError::BadCrc));
    }
}
