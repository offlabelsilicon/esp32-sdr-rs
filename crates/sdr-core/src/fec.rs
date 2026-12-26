//! Industry-standard `K = 7` convolutional FEC encoder (`G0 = 0o171`, `G1 = 0o133`)
//! and soft-decision radix-2 butterfly Viterbi decoder (`#![no_std]`, zero-heap, zero-float).
//!
//! Shared across `sdr-link` `MCS 2` (`MSK 1M + R1/2`), `MCS 5` (`OFDM QPSK R1/2`),
//! `MCS 6` (`OFDM 16-QAM R1/2 or R2/3`), and `MCS 7` (`OFDM 64-QAM R2/3 or R3/4`).
//! Uses 64-state bit-packed `u64` survivor rows (`1 u64` per decoded bit) so
//! `ViterbiScratch<MAX_BITS>` stays compact and cache-resident in internal SRAM.

/// Constraint length `K = 7` -> `64` trellis states (`0..64`).
pub const NUM_STATES: usize = 64;

/// Number of flush tail bits appended to return the encoder trellis to state `0`.
pub const TAIL_BITS: usize = 6;

/// Generator polynomial `G0 = 0o171` (`0b111_1001` = `1 + D + D^2 + D^3 + D^6`).
const G0: u8 = 0o171;
/// Generator polynomial `G1 = 0o133` (`0b101_1011` = `1 + D^2 + D^3 + D^5 + D^6`).
const G1: u8 = 0o133;

/// Punctured code rate supported by the `K = 7` encoder/decoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodeRate {
    /// Rate `1/2` (no puncturing; `d_free = 10`, ~5.5 dB coding gain).
    R1_2,
    /// Rate `2/3` (`[1, 1, 1, 0]` IEEE 802.11a puncture pattern: 3 coded bits per 2 data bits).
    R2_3,
    /// Rate `3/4` (`[1, 1, 1, 0, 0, 1]` IEEE 802.11a puncture pattern: 4 coded bits per 3 data bits).
    R3_4,
}

impl CodeRate {
    /// Returns the number of punctured coded bits emitted for `data_bits` input bits
    /// (including the 6 zero flush tail bits).
    #[must_use]
    pub const fn coded_len(self, data_bits: usize) -> usize {
        let total_in = data_bits + TAIL_BITS;
        match self {
            Self::R1_2 => total_in * 2,
            Self::R2_3 => {
                // 2 input bits -> 3 coded bits (pattern 11 10).
                let pairs = total_in / 2;
                let rem = total_in % 2;
                pairs * 3 + rem * 2
            }
            Self::R3_4 => {
                // 3 input bits -> 4 coded bits (pattern 11 10 01).
                let triples = total_in / 3;
                let rem = total_in % 3;
                triples * 4
                    + match rem {
                        0 => 0,
                        1 => 2,
                        _ => 3,
                    }
            }
        }
    }
}

/// Computes `((parity(x & G0) << 1) | parity(x & G1))` for all 128 `(state << 1) | bit` values
/// at compile time (`128 B` `.rodata`).
const fn build_branch_lut() -> [u8; 128] {
    let mut lut = [0u8; 128];
    let mut i = 0usize;
    while i < 128 {
        let reg = i as u8;
        let b0 = (reg & G0).count_ones() as u8 & 1;
        let b1 = (reg & G1).count_ones() as u8 & 1;
        lut[i] = (b0 << 1) | b1;
        i += 1;
    }
    lut
}

/// Branch output table indexed by `(prev_state << 1) | input_bit`:
/// bit 1 = `c0` (`G0`), bit 0 = `c1` (`G1`).
const BRANCH_OUT: [u8; 128] = build_branch_lut();

/// Precomputed 32-entry butterfly output table `BRANCH_OUT[k << 1]` for `k in 0..32`.
/// Because both `G0` and `G1` have MSB = 1 and LSB = 1, all four edges of butterfly `k`
/// share a single signed branch metric `±bm_lut[BUTTERFLY_SYM[k]]`.
const fn build_butterfly_sym() -> [u8; 32] {
    let mut tbl = [0u8; 32];
    let mut k = 0usize;
    while k < 32 {
        tbl[k] = BRANCH_OUT[k << 1];
        k += 1;
    }
    tbl
}

const BUTTERFLY_SYM: [u8; 32] = build_butterfly_sym();

/// Encodes `input` bytes MSB-first with `K = 7` (`G0 = 0o171, G1 = 0o133`),
/// appends `6` zero tail bits, punctures according to `rate`, and writes
/// unpacked `0`/`1` coded bits into `out_bits`.
///
/// Returns the number of coded bits written, or `0` if `out_bits` is too small.
pub fn conv_encode_bytes(input: &[u8], rate: CodeRate, out_bits: &mut [u8]) -> usize {
    let data_bits = input.len() * 8;
    let needed = rate.coded_len(data_bits);
    if out_bits.len() < needed {
        return 0;
    }

    let mut state: usize = 0;
    let mut out_pos: usize = 0;
    let total_in = data_bits + TAIL_BITS;

    for bit_idx in 0..total_in {
        let in_bit = if bit_idx < data_bits {
            usize::from((input[bit_idx >> 3] >> (7 - (bit_idx & 7))) & 1)
        } else {
            0
        };
        let sym = BRANCH_OUT[((state << 1) | in_bit) & 0x7F];
        let c0 = (sym >> 1) & 1;
        let c1 = sym & 1;
        state = ((state << 1) | in_bit) & 0x3F;

        match rate {
            CodeRate::R1_2 => {
                out_bits[out_pos] = c0;
                out_bits[out_pos + 1] = c1;
                out_pos += 2;
            }
            CodeRate::R2_3 => {
                out_bits[out_pos] = c0;
                out_pos += 1;
                if (bit_idx & 1) == 0 {
                    out_bits[out_pos] = c1;
                    out_pos += 1;
                }
            }
            CodeRate::R3_4 => match bit_idx % 3 {
                0 => {
                    out_bits[out_pos] = c0;
                    out_bits[out_pos + 1] = c1;
                    out_pos += 2;
                }
                1 => {
                    out_bits[out_pos] = c0;
                    out_pos += 1;
                }
                _ => {
                    out_bits[out_pos] = c1;
                    out_pos += 1;
                }
            },
        }
    }
    out_pos
}

/// Caller-owned zero-heap Viterbi traceback scratch (`8 * MAX_BITS` bytes).
///
/// For up to `200`-byte payloads (`1,600 + 6 = 1,606` bits), `ViterbiScratch<1_632>`
/// uses only `13 KiB` of `.bss` SRAM.
pub struct ViterbiScratch<const MAX_BITS: usize> {
    /// Bit `s` of `survivors[t]` stores which predecessor (`0` = `s >> 1`, `1` = `(s >> 1) | 32`)
    /// won the ACS comparison for state `s` at trellis step `t`.
    survivors: [u64; MAX_BITS],
}

impl<const MAX_BITS: usize> ViterbiScratch<MAX_BITS> {
    /// Creates zero-initialized Viterbi scratch suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            survivors: [0; MAX_BITS],
        }
    }

    /// Mutable access to bit-packed `u64` survivor rows for hardware [`crate::DspAccel`] backends.
    #[must_use]
    #[inline]
    pub fn survivors_mut(&mut self) -> &mut [u64; MAX_BITS] {
        &mut self.survivors
    }

    /// Read-only access to bit-packed `u64` survivor rows for hardware [`crate::DspAccel`] backends.
    #[must_use]
    #[inline]
    pub fn survivors(&self) -> &[u64; MAX_BITS] {
        &self.survivors
    }
}

impl<const MAX_BITS: usize> Default for ViterbiScratch<MAX_BITS> {
    fn default() -> Self {
        Self::new()
    }
}

/// Runs 16 branchless, bounds-check-free radix-2 Viterbi ACS butterflies into a native
/// 32-bit survivor bitmask using Xtensa/ARM single-cycle `MAX` + arithmetic sign extraction.
#[inline]
fn acs_16(
    syms: &[u8; 16],
    pm_lo: &[i16; 16],
    pm_hi: &[i16; 16],
    out: &mut [i16; 32],
    bm_lut: [i16; 4],
) -> u32 {
    let mut surv = 0u32;
    let mut k = 0usize;
    while k < 16 {
        let m = bm_lut[usize::from(syms[k] & 3)];
        let p0 = pm_lo[k];
        let p1 = pm_hi[k];

        let c0_p0 = p0.wrapping_add(m);
        let c0_p1 = p1.wrapping_sub(m);
        out[k << 1] = c0_p0.max(c0_p1);
        // `1` iff `c0_p1 > c0_p0` (overflow-free in `i32`, zero branch mispredicts!).
        let w0 = ((i32::from(c0_p0) - i32::from(c0_p1)) >> 31) as u32 & 1;

        let c1_p0 = p0.wrapping_sub(m);
        let c1_p1 = p1.wrapping_add(m);
        out[(k << 1) | 1] = c1_p0.max(c1_p1);
        let w1 = ((i32::from(c1_p0) - i32::from(c1_p1)) >> 31) as u32 & 1;

        surv |= (w0 | (w1 << 1)) << (k << 1);
        k += 1;
    }
    surv
}

const BUTTERFLY_SYM_LO: [u8; 16] = [
    BUTTERFLY_SYM[0],
    BUTTERFLY_SYM[1],
    BUTTERFLY_SYM[2],
    BUTTERFLY_SYM[3],
    BUTTERFLY_SYM[4],
    BUTTERFLY_SYM[5],
    BUTTERFLY_SYM[6],
    BUTTERFLY_SYM[7],
    BUTTERFLY_SYM[8],
    BUTTERFLY_SYM[9],
    BUTTERFLY_SYM[10],
    BUTTERFLY_SYM[11],
    BUTTERFLY_SYM[12],
    BUTTERFLY_SYM[13],
    BUTTERFLY_SYM[14],
    BUTTERFLY_SYM[15],
];

const BUTTERFLY_SYM_HI: [u8; 16] = [
    BUTTERFLY_SYM[16],
    BUTTERFLY_SYM[17],
    BUTTERFLY_SYM[18],
    BUTTERFLY_SYM[19],
    BUTTERFLY_SYM[20],
    BUTTERFLY_SYM[21],
    BUTTERFLY_SYM[22],
    BUTTERFLY_SYM[23],
    BUTTERFLY_SYM[24],
    BUTTERFLY_SYM[25],
    BUTTERFLY_SYM[26],
    BUTTERFLY_SYM[27],
    BUTTERFLY_SYM[28],
    BUTTERFLY_SYM[29],
    BUTTERFLY_SYM[30],
    BUTTERFLY_SYM[31],
];

/// Soft-decision `K = 7` Viterbi decoder over signed `i8` channel LLRs.
///
/// LLR convention:
/// - **Positive (`+1..=+127`):** received bit is likely `1`.
/// - **Negative (`-127..=-1`):** received bit is likely `0`.
/// - **Zero (`0`):** erasure / punctured bit (neutral branch metric).
///
/// Decodes `data_bytes` payload bytes (expecting `rate.coded_len(data_bytes * 8)`
/// LLRs in `llrs`, terminated with 6 zero tail bits) into `out_bytes[..data_bytes]`.
/// Returns `Some(data_bytes)` on success or `None` if input lengths exceed `MAX_BITS`
/// or `out_bytes` / `llrs` are too short.
#[inline(never)]
pub fn viterbi_decode_soft<const MAX_BITS: usize>(
    llrs: &[i8],
    rate: CodeRate,
    data_bytes: usize,
    scratch: &mut ViterbiScratch<MAX_BITS>,
    out_bytes: &mut [u8],
) -> Option<usize> {
    const NEG_INF: i16 = -16_000;

    let data_bits = data_bytes.checked_mul(8)?;
    let total_steps = data_bits.checked_add(TAIL_BITS)?;
    let expected_llrs = rate.coded_len(data_bits);
    if total_steps > MAX_BITS || out_bytes.len() < data_bytes || llrs.len() < expected_llrs {
        return None;
    }

    // Maximize correlation path metric in `i16` (128 B hot working set; renormalized every 16 steps).
    // Swap `&mut` references (1 register swap) instead of copying `128 B x 3` per bit!
    let mut pm_a = [NEG_INF; NUM_STATES];
    let mut pm_b = [NEG_INF; NUM_STATES];
    pm_a[0] = 0;
    let mut cur: &mut [i16; NUM_STATES] = &mut pm_a;
    let mut nxt: &mut [i16; NUM_STATES] = &mut pm_b;

    let mut in_pos = 0usize;
    for (step, surv_slot) in scratch.survivors[..total_steps].iter_mut().enumerate() {
        let (l0, l1): (i16, i16) = match rate {
            CodeRate::R1_2 => {
                let a = i16::from(llrs[in_pos]);
                let b = i16::from(llrs[in_pos + 1]);
                in_pos += 2;
                (a, b)
            }
            CodeRate::R2_3 => {
                let a = i16::from(llrs[in_pos]);
                in_pos += 1;
                let b = if (step & 1) == 0 {
                    let v = i16::from(llrs[in_pos]);
                    in_pos += 1;
                    v
                } else {
                    0
                };
                (a, b)
            }
            CodeRate::R3_4 => match step % 3 {
                0 => {
                    let a = i16::from(llrs[in_pos]);
                    let b = i16::from(llrs[in_pos + 1]);
                    in_pos += 2;
                    (a, b)
                }
                1 => {
                    let a = i16::from(llrs[in_pos]);
                    in_pos += 1;
                    (a, 0)
                }
                _ => {
                    let b = i16::from(llrs[in_pos]);
                    in_pos += 1;
                    (0, b)
                }
            },
        };

        // Branch correlation for 2-bit output `sym`:
        // 0b00 -> -l0 - l1, 0b01 -> -l0 + l1, 0b10 -> +l0 - l1, 0b11 -> +l0 + l1.
        let bm_lut = [-l0 - l1, -l0 + l1, l0 - l1, l0 + l1];

        let pm0: &[i16; 16] = cur[0..16].try_into().ok()?;
        let pm1: &[i16; 16] = cur[16..32].try_into().ok()?;
        let pm2: &[i16; 16] = cur[32..48].try_into().ok()?;
        let pm3: &[i16; 16] = cur[48..64].try_into().ok()?;
        let (out_lo_s, out_hi_s) = nxt.split_at_mut(32);
        let out_lo: &mut [i16; 32] = out_lo_s.try_into().ok()?;
        let out_hi: &mut [i16; 32] = out_hi_s.try_into().ok()?;

        let surv_lo = acs_16(&BUTTERFLY_SYM_LO, pm0, pm2, out_lo, bm_lut);
        let surv_hi = acs_16(&BUTTERFLY_SYM_HI, pm1, pm3, out_hi, bm_lut);
        *surv_slot = u64::from(surv_lo) | (u64::from(surv_hi) << 32);
        (cur, nxt) = (nxt, cur);

        // Renormalize every 16 steps (max growth 16*254 = 4,064 << i16::MAX) to stay overflow-free.
        if (step & 15) == 15 {
            let base = cur[0];
            for v in cur.iter_mut() {
                *v = v.saturating_sub(base);
            }
        }
    }

    // Traceback from terminated state `0`.
    out_bytes[..data_bytes].fill(0);
    let mut state = 0usize;
    for step in (0..total_steps).rev() {
        let decoded_bit = (state & 1) as u8;
        if step < data_bits && decoded_bit != 0 {
            out_bytes[step >> 3] |= 1u8 << (7 - (step & 7));
        }
        let prev_msb = ((scratch.survivors[step] >> state) & 1) as usize;
        state = (state >> 1) | (prev_msb << 5);
    }

    Some(data_bytes)
}

/// Hard-decision convenience wrapper mapping unpacked `0`/`1` bits to `±64` LLRs.
pub fn viterbi_decode_hard<const MAX_BITS: usize>(
    coded_bits: &[u8],
    rate: CodeRate,
    data_bytes: usize,
    scratch: &mut ViterbiScratch<MAX_BITS>,
    llr_buf: &mut [i8],
    out_bytes: &mut [u8],
) -> Option<usize> {
    let n = rate.coded_len(data_bytes.checked_mul(8)?);
    if coded_bits.len() < n || llr_buf.len() < n {
        return None;
    }
    for (dst, &b) in llr_buf[..n].iter_mut().zip(&coded_bits[..n]) {
        *dst = if (b & 1) != 0 { 64 } else { -64 };
    }
    viterbi_decode_soft(&llr_buf[..n], rate, data_bytes, scratch, out_bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_all_code_rates_noiseless() {
        let payload = b"sdr-link K=7 FEC test payload 0123456789!";
        let mut coded = [0u8; 1024];
        let mut llrs = [0i8; 1024];
        let mut out = [0u8; 64];
        let mut scratch = ViterbiScratch::<512>::new();

        for rate in [CodeRate::R1_2, CodeRate::R2_3, CodeRate::R3_4] {
            let n = conv_encode_bytes(payload, rate, &mut coded);
            assert_eq!(n, rate.coded_len(payload.len() * 8));
            let dec = viterbi_decode_hard(
                &coded[..n],
                rate,
                payload.len(),
                &mut scratch,
                &mut llrs,
                &mut out,
            );
            assert_eq!(dec, Some(payload.len()));
            assert_eq!(&out[..payload.len()], payload);
        }
    }

    #[test]
    fn r1_2_corrects_four_hard_bit_errors_in_single_span() {
        let payload = [0xDE, 0xAD, 0xBE, 0xEF, 0x13, 0x37, 0x42, 0x99];
        let mut coded = [0u8; 256];
        let mut llrs = [0i8; 256];
        let mut out = [0u8; 16];
        let mut scratch = ViterbiScratch::<128>::new();

        let n = conv_encode_bytes(&payload, CodeRate::R1_2, &mut coded);
        // Flip 4 coded bits within a 14-bit window (d_free = 10 -> guaranteed 4-error correction).
        for pos in [20usize, 23, 27, 31] {
            coded[pos] ^= 1;
        }
        let dec = viterbi_decode_hard(
            &coded[..n],
            CodeRate::R1_2,
            payload.len(),
            &mut scratch,
            &mut llrs,
            &mut out,
        );
        assert_eq!(dec, Some(payload.len()));
        assert_eq!(&out[..payload.len()], &payload);
    }

    #[test]
    fn soft_viterbi_recovers_heavy_noise_where_hard_fails() {
        let payload = [
            0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0x55, 0xAA, 0xF0, 0x0F, 0x11, 0x22,
            0x33, 0x44,
        ];
        let mut coded = [0u8; 512];
        let n = conv_encode_bytes(&payload, CodeRate::R1_2, &mut coded);

        // Deterministic approximate-Gaussian noise (`sum of 6 uniforms`) at ~11% raw hard BER.
        let mut rng = 0xCAFE_BABEu32;
        let mut soft_llrs = [0i8; 512];
        let mut hard_llrs = [0i8; 512];
        let mut hard_errs = 0usize;
        for i in 0..n {
            let signal = if coded[i] != 0 { 26i32 } else { -26i32 };
            let mut noise = 0i32;
            for _ in 0..6 {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                noise += ((rng >> 26) as i32) - 32; // uniform [-32, 31]
            }
            // Approximate ~10% raw channel BER (~25-30 flips in 268 coded bits).
            let y = (signal + (noise >> 1)).clamp(-127, 127) as i8;
            soft_llrs[i] = y;
            hard_llrs[i] = if y >= 0 { 64 } else { -64 };
            if (y >= 0) != (coded[i] != 0) {
                hard_errs += 1;
            }
        }
        assert!(
            hard_errs >= 24,
            "expected >=24 raw channel bit errors, got {hard_errs}"
        );

        let mut scratch = ViterbiScratch::<256>::new();
        let mut out_soft = [0u8; 16];
        let mut out_hard = [0u8; 16];
        let dec_soft = viterbi_decode_soft(
            &soft_llrs[..n],
            CodeRate::R1_2,
            payload.len(),
            &mut scratch,
            &mut out_soft,
        );
        let dec_hard = viterbi_decode_soft(
            &hard_llrs[..n],
            CodeRate::R1_2,
            payload.len(),
            &mut scratch,
            &mut out_hard,
        );
        assert_eq!(dec_soft, Some(payload.len()));
        assert_eq!(dec_hard, Some(payload.len()));
        assert_eq!(
            &out_soft[..payload.len()],
            &payload,
            "soft Viterbi should recover frame cleanly with {hard_errs}/{n} raw channel errors"
        );
        // At ~10% raw BER, hard-decision Viterbi loses ~2 dB coding gain and fails where soft succeeds.
        assert_ne!(&out_hard[..payload.len()], &payload);
    }
}
