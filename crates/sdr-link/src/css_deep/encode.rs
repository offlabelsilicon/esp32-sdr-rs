//! Implicit-length `K = 7` `R1/2` convolutional encoder + Gray symbol packer
//! for `CSS SF8/SF9/SF10 + FEC`.

use sdr_core::{CodeRate, conv_encode_bytes};

use crate::css_common::gray_encode16;
use crate::frame::{BASE_HDR_LEN, CRC_LEN, pn9_xor_seeded};

use super::{CssDeepProfile, MAX_DEEP_BLOCK_WIRE_BYTES, MAX_DEEP_CODED_BITS};

/// Encodes a serialized `sdr-link` wire frame into an implicit-length `K = 7` `R1/2`
/// FEC-protected sequence of `SF`-bit Gray-coded CSS symbols (`u16`).
///
/// Returns the number of payload symbols written to `out_syms`, or `0` on invalid profile/length.
pub fn encode_css_deep_symbols(
    profile: CssDeepProfile,
    wire_frame: &[u8],
    out_syms: &mut [u16],
) -> usize {
    let max_wire = usize::from(profile.block_wire_bytes);
    if !(BASE_HDR_LEN + CRC_LEN..=MAX_DEEP_BLOCK_WIRE_BYTES).contains(&max_wire)
        || !(BASE_HDR_LEN + CRC_LEN..=max_wire).contains(&wire_frame.len())
    {
        return 0;
    }

    let block_bytes = profile.block_bytes();
    let mut block = [0u8; MAX_DEEP_BLOCK_WIRE_BYTES + 1];
    block[0] = wire_frame.len() as u8;
    block[1..=wire_frame.len()].copy_from_slice(wire_frame);
    pn9_xor_seeded(profile.net_id, &mut block[..block_bytes]);

    let mut coded = [0u8; MAX_DEEP_CODED_BITS];
    let n_coded = conv_encode_bytes(&block[..block_bytes], CodeRate::R1_2, &mut coded);
    if n_coded == 0 {
        return 0;
    }

    let bps = profile.sf.bits_per_sym();
    let n_syms = n_coded.div_ceil(bps);
    if out_syms.len() < n_syms {
        return 0;
    }
    for (s, slot) in out_syms[..n_syms].iter_mut().enumerate() {
        let mut val = 0u16;
        for b in 0..bps {
            let bit_idx = s * bps + b;
            let bit = if bit_idx < n_coded {
                u16::from(coded[bit_idx] & 1)
            } else {
                0
            };
            val = (val << 1) | bit;
        }
        *slot = gray_encode16(val);
    }
    n_syms
}
