//! Bit-packing and Gray coding for `SF7` / `SF8` CSS frames.

use crate::css_common::{gray_decode16, gray_encode16};
use crate::frame::{BASE_HDR_LEN, CRC_LEN, pn9_xor_seeded};

use super::{CssProfile, CssSf, MAX_CSS_WIRE_LEN};

/// Packs a serialized `sdr-link` wire frame (`[len, !len, pn9(wire)]`) into Gray-coded
/// CSS payload symbols (`7` bits/sym for `SF7`, `8` bits/sym for `SF8`).
///
/// Returns the number of payload symbols written to `out_syms` (`0` on invalid length).
pub fn encode_css_symbols(profile: CssProfile, wire_frame: &[u8], out_syms: &mut [u8]) -> usize {
    if wire_frame.len() < BASE_HDR_LEN + CRC_LEN || wire_frame.len() > MAX_CSS_WIRE_LEN {
        return 0;
    }
    let wlen = wire_frame.len();
    let mut framed = [0u8; MAX_CSS_WIRE_LEN + 2];
    framed[0] = wlen as u8;
    framed[1] = !(wlen as u8);
    framed[2..2 + wlen].copy_from_slice(wire_frame);
    pn9_xor_seeded(profile.net_id, &mut framed[2..2 + wlen]);

    let total_bytes = wlen + 2;
    match profile.sf {
        CssSf::Sf8 => {
            if out_syms.len() < total_bytes {
                return 0;
            }
            for (dst, &b) in out_syms[..total_bytes]
                .iter_mut()
                .zip(&framed[..total_bytes])
            {
                *dst = gray_encode16(u16::from(b)) as u8;
            }
            total_bytes
        }
        CssSf::Sf7 => {
            let total_bits = total_bytes * 8;
            let n_syms = total_bits.div_ceil(7);
            if out_syms.len() < n_syms {
                return 0;
            }
            for (s, slot) in out_syms[..n_syms].iter_mut().enumerate() {
                let mut val = 0u16;
                for b in 0..7 {
                    let bit_idx = s * 7 + b;
                    let bit = if bit_idx < total_bits {
                        u16::from((framed[bit_idx >> 3] >> (7 - (bit_idx & 7))) & 1)
                    } else {
                        0
                    };
                    val = (val << 1) | bit;
                }
                *slot = gray_encode16(val) as u8;
            }
            n_syms
        }
    }
}

/// Unpacks the 2-byte `[len, !len]` protected header from the leading received symbols.
pub(crate) fn unpack_header_len(sf: CssSf, syms: &[u8]) -> Option<usize> {
    let (b0, b1) = match sf {
        CssSf::Sf8 => {
            if syms.len() < 2 {
                return None;
            }
            (
                gray_decode16(u16::from(syms[0])) as u8,
                gray_decode16(u16::from(syms[1])) as u8,
            )
        }
        CssSf::Sf7 => {
            if syms.len() < 3 {
                return None;
            }
            let s0 = u32::from(gray_decode16(u16::from(syms[0])) & 0x7F);
            let s1 = u32::from(gray_decode16(u16::from(syms[1])) & 0x7F);
            let s2 = u32::from(gray_decode16(u16::from(syms[2])) & 0x7F);
            let bits21 = (s0 << 14) | (s1 << 7) | s2;
            (((bits21 >> 13) & 0xFF) as u8, ((bits21 >> 5) & 0xFF) as u8)
        }
    };
    if b0 != !b1 {
        return None;
    }
    let wlen = usize::from(b0);
    if (BASE_HDR_LEN + CRC_LEN..=MAX_CSS_WIRE_LEN).contains(&wlen) {
        Some(wlen)
    } else {
        None
    }
}

/// Unpacks received payload symbols into `wire[..wlen]` (stripping the 2-byte length header).
pub(crate) fn unpack_wire_bytes(sf: CssSf, syms: &[u8], wlen: usize, wire: &mut [u8]) {
    let total_bytes = wlen + 2;
    match sf {
        CssSf::Sf8 => {
            for i in 0..wlen {
                wire[i] = gray_decode16(u16::from(syms[2 + i])) as u8;
            }
        }
        CssSf::Sf7 => {
            let mut acc = 0u32;
            let mut acc_bits = 0u8;
            let mut byte_idx = 0usize;
            for &g in syms {
                let v = u32::from(gray_decode16(u16::from(g)) & 0x7F);
                acc = (acc << 7) | v;
                acc_bits += 7;
                while acc_bits >= 8 && byte_idx < total_bytes {
                    acc_bits -= 8;
                    let byte = ((acc >> acc_bits) & 0xFF) as u8;
                    if byte_idx >= 2 {
                        wire[byte_idx - 2] = byte;
                    }
                    byte_idx += 1;
                }
            }
        }
    }
}
