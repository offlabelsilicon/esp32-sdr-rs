//! Constant-envelope MSK PHY for `sdr-link` `MCS 2` (`1M + K=7 R1/2 soft Viterbi`),
//! `MCS 3` (`2M`), and `MCS 4` (`4M`) implementing [`BurstRxModem`] and [`TxModem`].

use sdr_core::dsp::BurstGateConfig;
use sdr_core::{
    BurstRxModem, CodeRate, DspAccel, FskBytesTxStream, RxMeta, Sample, ScalarDsp, TxModem,
    ViterbiScratch, power_to_db_q4,
};

use crate::frame::{
    BASE_HDR_LEN, CRC_LEN, LinkFrame, LinkKey, MAX_WIRE_LEN, Mcs, decode_frame_into_with,
    pn9_xor_seeded,
};

/// Default `16 MS/s` burst buffer capacity (`12,288` words = `768 us`).
/// Board profiles may choose smaller or larger const-generic sizes on [`MskScratch`] / [`MskModem`].
pub const DEFAULT_MSK_BURST_WORDS: usize = 12_288;

/// Default wire buffer capacity inside [`MskScratch`] (`256 B`, keeping multi-protocol apps compact).
pub const DEFAULT_MSK_MAX_WIRE: usize = 256;

/// Maximum sliced bits supported per MSK burst (`16,384 / 4 + 8` = `4,104` bits).
const MAX_BITS: usize = 4_104;

/// Maximum air-frame length in bytes for legacy `<= 254 B` `MCS 2` R1/2 frames
/// (`4 pre + 4 sync + 6 len + 510 coded + 1 tail = 525 B`; callers sending longer
/// frames pass a proportionally larger buffer up to `4 + 4 + 6 + 2_048 + 1 = 2_063 B`).
pub const MAX_MSK_AIR_BYTES: usize = 528;

/// Default LLR pair capacity for `MCS 2` `K=7` R1/2 (`128 B` wire frame = `1,030` bits).
/// Larger-RAM targets can instantiate `MskScratch<12_288, 2_048, 680>` for larger FEC frames.
pub const DEFAULT_MSK_VITERBI_BITS: usize = 1_040;

const CONV_G0: u8 = 0o171;
const CONV_G1: u8 = 0o133;

#[inline]
const fn parity7(x: u8) -> u8 {
    (x.count_ones() & 1) as u8
}

/// 6-bit CRC binding 10-bit MSK air length + MCS + `net_id` (rejects bogus lengths early).
#[inline]
fn msk_len_crc6(wlen: u16, mcs: Mcs, net_id: u16) -> u8 {
    let bytes = [
        (wlen & 0xFF) as u8,
        (((wlen >> 8) & 3) as u8) | ((mcs.as_u8() & 7) << 2),
        (net_id & 0xFF) as u8,
        ((net_id >> 8) & 0xFF) as u8,
    ];
    let mut crc = 0x3Fu8;
    for &b in &bytes {
        for bit in (0..8).rev() {
            let in_bit = (b >> bit) & 1;
            let fb = ((crc >> 5) & 1) ^ in_bit;
            crc = ((crc << 1) & 0x3F) ^ if fb != 0 { 0x03 } else { 0 };
        }
    }
    crc & 0x3F
}

#[inline]
fn encode_msk_len16(wlen: u16, mcs: Mcs, net_id: u16) -> [u8; 2] {
    let crc6 = msk_len_crc6(wlen, mcs, net_id);
    [(wlen & 0xFF) as u8, (((wlen >> 8) & 3) as u8) | (crc6 << 2)]
}

#[inline]
fn decode_msk_len16(b0: u8, b1: u8, mcs: Mcs, net_id: u16, max_wire: usize) -> Option<usize> {
    let wlen_u16 = u16::from(b0) | (u16::from(b1 & 3) << 8);
    let wlen = usize::from(wlen_u16);
    if !(BASE_HDR_LEN + CRC_LEN..=MAX_WIRE_LEN).contains(&wlen) || wlen > max_wire {
        return None;
    }
    let got_crc = b1 >> 2;
    if got_crc != msk_len_crc6(wlen_u16, mcs, net_id) {
        return None;
    }
    Some(wlen)
}

/// Returns the 32-bit network-isolated PHY sync word for `net_id`.
#[must_use]
#[inline]
pub const fn sync_word_for_net(net_id: u16) -> u32 {
    let b0 = 0xD3u32;
    let b1 = 0x91u32;
    let b2 = ((net_id & 0xFF) as u32) ^ 0x5A;
    let b3 = (((net_id >> 8) & 0xFF) as u32) ^ 0xA5;
    (b0 << 24) | (b1 << 16) | (b2 << 8) | b3
}

/// Profile parameters for [`MskModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MskProfile {
    /// Target MSK MCS (`Mcs::Msk1mFec`, `Mcs::Msk2m`, or `Mcs::Msk4m`).
    pub mcs: Mcs,
    /// 16-bit `sdr-link` network identifier (isolates sync word & PN9 whitening).
    pub net_id: u16,
    /// Burst gate configuration (`LOW_LATENCY_ISM` for `< 1 ms` turnaround).
    pub gate: BurstGateConfig,
    /// Optional 128-bit CCM key (`None` for cleartext links).
    pub key: Option<LinkKey>,
}

impl MskProfile {
    /// Creates an MSK profile with [`BurstGateConfig::LOW_LATENCY_ISM`].
    #[must_use]
    pub const fn new(mcs: Mcs, net_id: u16) -> Self {
        Self {
            mcs,
            net_id,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
            key: None,
        }
    }

    #[inline]
    const fn decim(self) -> usize {
        match self.mcs {
            Mcs::Msk1mFec => 4, // 16 -> 4 MS/s (4 sps @ 1 Mbps)
            Mcs::Msk2m => 2,    // 16 -> 8 MS/s (4 sps @ 2 Mbps)
            _ => 1,             // 16 MS/s (4 sps @ 4 Mbps)
        }
    }

    /// Returns `(tx_sps, dphi)` at `40.0 MS/s` for this MSK tier.
    #[must_use]
    #[inline]
    pub const fn tx_params(self) -> (usize, u32) {
        self.tx_sps_and_dphi()
    }

    #[inline]
    const fn tx_sps_and_dphi(self) -> (usize, u32) {
        match self.mcs {
            Mcs::Msk1mFec => (40, 26_843_546), // 1 Mbps ±250 kHz MSK @ 40 MS/s
            Mcs::Msk2m => (20, 53_687_091),    // 2 Mbps ±500 kHz MSK @ 40 MS/s
            _ => (10, 107_374_182),            // 4 Mbps ±1.0 MHz MSK @ 40 MS/s
        }
    }

    #[inline]
    const fn cfo_scale_khz(self) -> i32 {
        match self.mcs {
            Mcs::Msk1mFec => 2_000,
            Mcs::Msk2m => 4_000,
            _ => 8_000,
        }
    }
}

/// Caller-owned static scratch for zero-heap [`MskModem`] demodulation.
///
/// Parameterized by `MAX_FM` (burst sample capacity), `MAX_VITERBI_BITS` (LLR pair
/// capacity for `MCS 2` FEC; `0` for uncoded-only receivers), `MAX_WIRE` (max wire
/// frame bytes up to [`MAX_WIRE_LEN`]), and `VITERBI_SLOTS` (`1` for FEC receivers,
/// `0` to omit the `2 KiB` [`ViterbiScratch`] on uncoded-only receivers).
pub struct MskScratch<
    const MAX_FM: usize = DEFAULT_MSK_BURST_WORDS,
    const MAX_VITERBI_BITS: usize = DEFAULT_MSK_VITERBI_BITS,
    const MAX_WIRE: usize = DEFAULT_MSK_MAX_WIRE,
    const VITERBI_SLOTS: usize = 1,
> {
    fm: [i16; MAX_FM],
    bits: [u8; MAX_BITS],
    llrs: [[i8; 2]; MAX_VITERBI_BITS],
    wire: [u8; MAX_WIRE],
    viterbi: [ViterbiScratch; VITERBI_SLOTS],
}

impl<
    const MAX_FM: usize,
    const MAX_VITERBI_BITS: usize,
    const MAX_WIRE: usize,
    const VITERBI_SLOTS: usize,
> MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>
{
    /// Creates zero-initialized scratch suitable for a `static` / `ConstStaticCell` (`.bss`).
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` placement via ConstStaticCell.
    pub const fn new() -> Self {
        Self {
            fm: [0; MAX_FM],
            bits: [0; MAX_BITS],
            llrs: [[0; 2]; MAX_VITERBI_BITS],
            wire: [0; MAX_WIRE],
            viterbi: [const { ViterbiScratch::new() }; VITERBI_SLOTS],
        }
    }
}

impl<
    const MAX_FM: usize,
    const MAX_VITERBI_BITS: usize,
    const MAX_WIRE: usize,
    const VITERBI_SLOTS: usize,
> Default for MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>
{
    fn default() -> Self {
        Self::new()
    }
}

/// Builds a complete MSK air frame (`preamble + sync32 + 10-bit CRC-6 len + whitened/FEC body + tail`)
/// from a serialized `sdr-link` wire frame into `out` (zero heap, zero large stack buffers).
/// Returns the air-byte count (`0` on error).
pub fn build_msk_air_bytes(profile: MskProfile, wire_frame: &[u8], out: &mut [u8]) -> usize {
    let wlen = wire_frame.len();
    if !(BASE_HDR_LEN + CRC_LEN..=MAX_WIRE_LEN).contains(&wlen) {
        return 0;
    }

    let sync = sync_word_for_net(profile.net_id).to_be_bytes();
    let len_hdr = encode_msk_len16(wlen as u16, profile.mcs, profile.net_id);
    if out.len() < 16 {
        return 0;
    }
    out[0..4].fill(0xAA);
    out[4..8].copy_from_slice(&sync);

    let mut lfsr: u16 = ((profile.net_id ^ 0x01FF) & 0x01FF).max(1);
    if profile.mcs == Mcs::Msk1mFec {
        // 6-byte majority-voted 10-bit CRC-6 length header `[b0, b1, !b0, !b1, b0, b1]`
        // followed by streamed K=7 R1/2 coded bits (zero intermediate coded_bits array).
        let n_bits = CodeRate::R1_2.coded_len(wlen * 8);
        let n_bytes = n_bits.div_ceil(8);
        let total = 8 + 6 + n_bytes + 1;
        if out.len() < total {
            return 0;
        }
        out[8] = len_hdr[0];
        out[9] = len_hdr[1];
        out[10] = !len_hdr[0];
        out[11] = !len_hdr[1];
        out[12] = len_hdr[0];
        out[13] = len_hdr[1];
        out[14..14 + n_bytes].fill(0);

        let mut conv_reg = 0u8;
        let mut bit_out = 0usize;
        let mut push_bit = |bit: u8, dst: &mut [u8]| {
            if bit != 0 {
                dst[14 + (bit_out >> 3)] |= 1u8 << (7 - (bit_out & 7));
            }
            bit_out += 1;
        };
        for &raw in wire_frame {
            let wb = raw ^ ((lfsr & 0xFF) as u8);
            let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
            let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
            lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
            for b in (0..8).rev() {
                conv_reg = ((conv_reg << 1) | ((wb >> b) & 1)) & 0x7F;
                push_bit(parity7(conv_reg & CONV_G0), out);
                push_bit(parity7(conv_reg & CONV_G1), out);
            }
        }
        for _ in 0..6 {
            conv_reg = (conv_reg << 1) & 0x7F;
            push_bit(parity7(conv_reg & CONV_G0), out);
            push_bit(parity7(conv_reg & CONV_G1), out);
        }
        out[14 + n_bytes] = 0x55;
        total
    } else {
        let total = 8 + 2 + wlen + 1;
        if out.len() < total {
            return 0;
        }
        out[8] = len_hdr[0];
        out[9] = len_hdr[1];
        for (dst, &raw) in out[10..10 + wlen].iter_mut().zip(wire_frame) {
            *dst = raw ^ ((lfsr & 0xFF) as u8);
            let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
            let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
            lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
        }
        out[10 + wlen] = 0x55;
        total
    }
}

#[inline]
fn read_byte_msb(bits: &[u8], pos: usize, inv: u8) -> u8 {
    let mut v = 0u8;
    for &b in &bits[pos..pos + 8] {
        v = (v << 1) | ((b ^ inv) & 1);
    }
    v
}

/// Estimates link SNR in `Q4` (`1/16 dB`) as `min(rf_burst_snr, fm_eye_snr)`
/// anchored inside the decoded frame (`body_fm_start..body_fm_end`) and stratified by
/// 3-tap neighbor class (`0`/`1`/`2` matching adjacent bits) so deterministic `LPF3`
/// pattern ISI does not depress `MSK-4M` SNR readings below its operational floor.
fn estimate_burst_snr_q4(
    words: &[u32],
    fm: &[i16],
    thr: i16,
    ph: usize,
    decim: usize,
    body_fm_start: usize,
    body_fm_end: usize,
) -> i16 {
    let mut rf_snr_q4 = 320i16;
    if words.len() >= 512 {
        let step = (words.len() >> 6).max(1);
        let mut dc_i = 0i32;
        let mut dc_q = 0i32;
        let mut idx = 0usize;
        let mut cnt = 0usize;
        while cnt < 64 && idx < words.len() {
            let s = Sample::from_esp_iq10(words[idx]);
            dc_i += i32::from(s.re);
            dc_q += i32::from(s.im);
            idx += step;
            cnt += 1;
        }
        dc_i >>= 6;
        dc_q >>= 6;

        let blk_pwr = |slice: &[u32]| -> u32 {
            let mut p = 0u32;
            for &w in slice.iter().step_by(2) {
                let s = Sample::from_esp_iq10(w);
                let re = i32::from(s.re) - dc_i;
                let im = i32::from(s.im) - dc_q;
                p = p.saturating_add((re * re + im * im) as u32);
            }
            p
        };
        let quiet_p = blk_pwr(&words[..64])
            .min(blk_pwr(&words[words.len() - 64..]))
            .max(32);
        let mid_word = body_fm_start
            .midpoint(body_fm_end)
            .saturating_mul(decim.max(1))
            .min(words.len().saturating_sub(32));
        let lo = mid_word.saturating_sub(32).min(words.len() - 64);
        let sig_p = blk_pwr(&words[lo..lo + 64]).max(quiet_p);
        rf_snr_q4 = power_to_db_q4(u64::from(sig_p), 0) - power_to_db_q4(u64::from(quiet_p), 0);
    }

    let mut eye_snr_q4 = rf_snr_q4;
    let body_lo = body_fm_start.max(4);
    let body_hi = body_fm_end.min(fm.len().saturating_sub(4));
    if body_hi > body_lo + 32 {
        // Align start to the winning symbol phase `ph` inside the decoded body.
        let start = ((body_lo + 3 - (ph & 3)) & !3) + (ph & 3);
        let end = (start + 256).min(body_hi);
        let thr_i = i32::from(thr);
        let mut sum = [0i32; 3];
        let mut cnt = [0i32; 3];
        let mut p = start;
        while p < end {
            let x = i32::from(fm[p]) - thr_i;
            let sgn = x >= 0;
            let prev_sgn = i32::from(fm[p - 4]) - thr_i >= 0;
            let next_sgn = i32::from(fm[p + 4]) - thr_i >= 0;
            let b = usize::from(prev_sgn == sgn) + usize::from(next_sgn == sgn);
            sum[b] += x.abs();
            cnt[b] += 1;
            p += 4;
        }
        let mut mean = [1i32; 3];
        for b in 0..3 {
            if cnt[b] > 0 {
                mean[b] = (sum[b] / cnt[b]).max(1);
            }
        }
        let mut sig_sq = 0u64;
        let mut var = 0u64;
        let mut used = 0u32;
        let mut p = start;
        while p < end {
            let x = i32::from(fm[p]) - thr_i;
            let sgn = x >= 0;
            let prev_sgn = i32::from(fm[p - 4]) - thr_i >= 0;
            let next_sgn = i32::from(fm[p + 4]) - thr_i >= 0;
            let b = usize::from(prev_sgn == sgn) + usize::from(next_sgn == sgn);
            if cnt[b] >= 2 {
                let m = i64::from(mean[b]);
                let dev = i64::from(x.abs()) - m;
                sig_sq += (m * m) as u64;
                var += (dev * dev) as u64;
                used += 1;
            }
            p += 4;
        }
        if used >= 8 {
            eye_snr_q4 = power_to_db_q4(sig_sq, 0) - power_to_db_q4(var.max(1), 0);
        }
    }

    rf_snr_q4.min(eye_snr_q4).clamp(-160, 480)
}

#[inline]
fn majority_byte(a: u8, inv_b: u8, c: u8) -> Option<u8> {
    if a == c || a == !inv_b {
        Some(a)
    } else if c == !inv_b {
        Some(c)
    } else {
        None
    }
}

/// Ranks the 4 symbol sampling phases (`0..4`) descending by interior FM eye opening
/// so the best-centered phase is tried first.
fn rank_symbol_phases(fm: &[i16], thr: i16) -> [usize; 4] {
    let mut ph_order = [0usize, 2, 1, 3];
    if fm.len() < 256 {
        return ph_order;
    }
    let mid = (fm.len() / 4) & !3;
    let thr_i = i32::from(thr);
    let mut scores = [0i32; 4];
    for k in 0..32usize {
        let base = mid + (k << 2);
        scores[0] += (i32::from(fm[base]) - thr_i).abs();
        scores[1] += (i32::from(fm[base + 1]) - thr_i).abs();
        scores[2] += (i32::from(fm[base + 2]) - thr_i).abs();
        scores[3] += (i32::from(fm[base + 3]) - thr_i).abs();
    }
    for i in 1..4 {
        let p = ph_order[i];
        let sc = scores[p];
        let mut j = i;
        while j > 0 && scores[ph_order[j - 1]] < sc {
            ph_order[j] = ph_order[j - 1];
            j -= 1;
        }
        ph_order[j] = p;
    }
    ph_order
}

/// Zero-sized MSK modem (`MCS 2/3/4`) implementing [`BurstRxModem`] and [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct MskModem<
    const MAX_FM: usize = DEFAULT_MSK_BURST_WORDS,
    const MAX_VITERBI_BITS: usize = DEFAULT_MSK_VITERBI_BITS,
    const MAX_WIRE: usize = DEFAULT_MSK_MAX_WIRE,
    const VITERBI_SLOTS: usize = 1,
>;

/// Per-phase demodulation parameters shared by `MSK-4M` and `MSK-1M/2M` helpers.
#[derive(Clone, Copy)]
struct PhaseCtx {
    fm_n: usize,
    ph: usize,
    thr: i16,
    cfo_khz: i16,
    eye_scale: i32,
    sync: u32,
}

impl<
    const MAX_FM: usize,
    const MAX_VITERBI_BITS: usize,
    const MAX_WIRE: usize,
    const VITERBI_SLOTS: usize,
> MskModem<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>
{
    /// Single-pass 3-tap matched-filter `MSK-4M` demodulator supporting back-to-back
    /// A-MPDU frame aggregation within one RF burst.
    fn demod_msk4m_phase<A: DspAccel>(
        accel: A,
        profile: MskProfile,
        words: &[u32],
        ctx: PhaseCtx,
        scratch: &mut MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>,
        on_frame: &mut impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        let nb_total = ctx.fm_n.saturating_sub(ctx.ph).div_ceil(4).min(MAX_BITS);
        if nb_total < 56 {
            return 0;
        }
        let thr4 = i32::from(ctx.thr) << 2;
        let fm = &scratch.fm[..ctx.fm_n];
        let mut pos = 0usize;
        let mut found = 0usize;
        let mut scan_limit = nb_total.min(448);
        let mut cached_snr_q4 = 0i16;
        while let Some((hit_pos, inv_mask)) =
            accel.msk4m_find_sync(fm, ctx.ph, pos, scan_limit, thr4, ctx.sync)
        {
            let len_idx = ctx.ph + ((hit_pos + 32) << 2);
            if len_idx == 0 || ctx.ph + ((hit_pos + 47) << 2) + 1 >= ctx.fm_n {
                pos = hit_pos + 1;
                continue;
            }
            let mut len_buf = [0u8; 2];
            accel.msk4m_slice_bytes(fm, len_idx, thr4, inv_mask, &mut len_buf);
            let Some(wlen) = decode_msk_len16(
                len_buf[0],
                len_buf[1],
                profile.mcs,
                profile.net_id,
                MAX_WIRE,
            ) else {
                pos = hit_pos + 1;
                continue;
            };
            let body_start = hit_pos + 48;
            let body_end = body_start + wlen * 8;
            if body_end > nb_total || ctx.ph + ((body_end - 1) << 2) + 1 >= ctx.fm_n {
                pos = hit_pos + 1;
                continue;
            }
            let body_idx = ctx.ph + (body_start << 2);
            accel.msk4m_slice_bytes(fm, body_idx, thr4, inv_mask, &mut scratch.wire[..wlen]);
            pn9_xor_seeded(profile.net_id, &mut scratch.wire[..wlen]);
            let mut frame = LinkFrame::empty();
            if let Ok((hdr, _)) = decode_frame_into_with(
                accel,
                &scratch.wire[..wlen],
                profile.key.as_ref(),
                &mut frame.payload,
            ) && hdr.net_id == profile.net_id
            {
                frame.hdr = hdr;
                if found == 0 {
                    let body_fm_end = ctx.ph + (body_end << 2);
                    cached_snr_q4 =
                        estimate_burst_snr_q4(words, fm, ctx.thr, ctx.ph, 1, body_idx, body_fm_end);
                }
                on_frame(
                    &frame,
                    RxMeta {
                        snr_db_q4: cached_snr_q4,
                        cfo_khz: ctx.cfo_khz,
                        ..RxMeta::default()
                    },
                );
                found += 1;
                pos = body_end;
                if nb_total.saturating_sub(pos) < 160 {
                    break;
                }
                scan_limit = nb_total;
                continue;
            }
            pos = hit_pos + 1;
        }
        found
    }

    /// Decodes a rate-1/2 `K=7` soft-Viterbi `MSK-1M` payload body after sync match.
    fn decode_msk1m_fec<A: DspAccel>(
        accel: A,
        profile: MskProfile,
        ctx: PhaseCtx,
        pos: usize,
        nb_total: usize,
        inv: u8,
        scratch: &mut MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>,
    ) -> Option<usize> {
        if pos + 80 > nb_total {
            return None;
        }
        let a0 = read_byte_msb(&scratch.bits, pos + 32, inv);
        let a1 = read_byte_msb(&scratch.bits, pos + 40, inv);
        let b0 = read_byte_msb(&scratch.bits, pos + 48, inv);
        let b1 = read_byte_msb(&scratch.bits, pos + 56, inv);
        let c0 = read_byte_msb(&scratch.bits, pos + 64, inv);
        let c1 = read_byte_msb(&scratch.bits, pos + 72, inv);
        let l0 = majority_byte(a0, b0, c0)?;
        let l1 = majority_byte(a1, b1, c1)?;
        let wlen = decode_msk_len16(l0, l1, profile.mcs, profile.net_id, MAX_WIRE)?;
        let coded_bits = CodeRate::R1_2.coded_len(wlen * 8);
        let body_start = pos + 80;
        let llrs = scratch.llrs.as_flattened_mut();
        if body_start + coded_bits > nb_total || coded_bits > llrs.len() {
            return None;
        }
        let pol = if inv == 0 { 1i32 } else { -1i32 };
        let fm = &scratch.fm[..ctx.fm_n];
        let thr4 = i32::from(ctx.thr) << 2;
        let scale4 = (ctx.eye_scale << 2).max(64);
        for (k, slot) in llrs[..coded_bits].iter_mut().enumerate() {
            let fm_idx = ctx.ph + (body_start + k) * 4;
            // 3-tap [1, 2, 1] matched filter across the 4-sample symbol eye (~3 dB SNR gain).
            let mf = if fm_idx > 0 && fm_idx + 1 < ctx.fm_n {
                i32::from(fm[fm_idx - 1]) + (i32::from(fm[fm_idx]) << 1) + i32::from(fm[fm_idx + 1])
            } else {
                i32::from(fm[fm_idx]) << 2
            };
            let dist = (mf - thr4) * pol;
            *slot = ((dist * 64) / scale4).clamp(-127, 127) as i8;
        }
        let viterbi = scratch.viterbi.first_mut()?;
        accel
            .viterbi_decode_soft(
                &llrs[..coded_bits],
                CodeRate::R1_2,
                wlen,
                viterbi,
                &mut scratch.wire[..wlen],
            )
            .filter(|&n| n == wlen)
    }

    /// Demodulates `MCS 2` (`1M + K=7 R1/2 soft Viterbi`) or `MCS 3` (`2M`) at one symbol phase.
    #[allow(clippy::too_many_lines)]
    fn demod_msk12_phase<A: DspAccel>(
        accel: A,
        profile: MskProfile,
        words: &[u32],
        ctx: PhaseCtx,
        scratch: &mut MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>,
        on_frame: &mut impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        let nb_total = ctx.fm_n.saturating_sub(ctx.ph).div_ceil(4).min(MAX_BITS);
        if nb_total < 48 {
            return 0;
        }
        let inv_sync = !ctx.sync;
        let max_sync_err: u32 = if profile.mcs == Mcs::Msk1mFec { 3 } else { 1 };
        let thr4 = i32::from(ctx.thr) << 2;
        let fm = &scratch.fm[..ctx.fm_n];
        for (bit_idx, slot) in scratch.bits[..nb_total].iter_mut().enumerate() {
            let i = ctx.ph + (bit_idx << 2);
            let mf = if i > 0 && i + 1 < ctx.fm_n {
                i32::from(fm[i - 1]) + (i32::from(fm[i]) << 1) + i32::from(fm[i + 1])
            } else {
                i32::from(fm[i]) << 2
            };
            *slot = u8::from(mf > thr4);
        }

        let mut sh = 0u32;
        for &b in &scratch.bits[..31] {
            sh = (sh << 1) | u32::from(b);
        }
        let mut pos = 0usize;
        while pos + 40 <= nb_total {
            sh = (sh << 1) | u32::from(scratch.bits[pos + 31]);
            let d0 = sh ^ ctx.sync;
            let d1 = sh ^ inv_sync;
            let hit0 = if max_sync_err == 1 {
                (d0 & d0.wrapping_sub(1)) == 0
            } else {
                d0.count_ones() <= max_sync_err
            };
            let hit1 = if max_sync_err == 1 {
                (d1 & d1.wrapping_sub(1)) == 0
            } else {
                d1.count_ones() <= max_sync_err
            };
            let inv = if hit0 {
                0u8
            } else if hit1 {
                1u8
            } else {
                pos += 1;
                continue;
            };

            let decoded_len = if profile.mcs == Mcs::Msk1mFec {
                let Some(wlen) =
                    Self::decode_msk1m_fec(accel, profile, ctx, pos, nb_total, inv, scratch)
                else {
                    pos += 1;
                    continue;
                };
                wlen
            } else {
                if pos + 48 > nb_total {
                    pos += 1;
                    continue;
                }
                let l0 = read_byte_msb(&scratch.bits, pos + 32, inv);
                let l1 = read_byte_msb(&scratch.bits, pos + 40, inv);
                let Some(wlen) = decode_msk_len16(l0, l1, profile.mcs, profile.net_id, MAX_WIRE)
                else {
                    pos += 1;
                    continue;
                };
                if pos + 48 + wlen * 8 > nb_total {
                    pos += 1;
                    continue;
                }
                for i in 0..wlen {
                    scratch.wire[i] = read_byte_msb(&scratch.bits, pos + 48 + i * 8, inv);
                }
                wlen
            };

            pn9_xor_seeded(profile.net_id, &mut scratch.wire[..decoded_len]);
            let mut frame = LinkFrame::empty();
            if let Ok((hdr, _)) = decode_frame_into_with(
                accel,
                &scratch.wire[..decoded_len],
                profile.key.as_ref(),
                &mut frame.payload,
            ) && hdr.net_id == profile.net_id
            {
                frame.hdr = hdr;
                let (b_start_bit, b_bits) = if profile.mcs == Mcs::Msk1mFec {
                    (pos + 80, CodeRate::R1_2.coded_len(decoded_len * 8))
                } else {
                    (pos + 48, decoded_len * 8)
                };
                let body_fm_start = ctx.ph + (b_start_bit << 2);
                let body_fm_end = ctx.ph + ((b_start_bit + b_bits) << 2);
                let word_scale = (words.len() / ctx.fm_n.max(1)).max(1);
                let snr_db_q4 = estimate_burst_snr_q4(
                    words,
                    &scratch.fm[..ctx.fm_n],
                    ctx.thr,
                    ctx.ph,
                    word_scale,
                    body_fm_start,
                    body_fm_end,
                );
                on_frame(
                    &frame,
                    RxMeta {
                        snr_db_q4,
                        cfo_khz: ctx.cfo_khz,
                        ..RxMeta::default()
                    },
                );
                return 1;
            }
            pos += 1;
        }
        0
    }

    /// Hardware-accelerated variant of [`BurstRxModem::demod_burst_iq10`] using `accel`
    /// (`PIE` soft Viterbi on `MCS 2`, HW AES-128-CCM on `MCS 2/3/4`).
    #[inline]
    pub fn demod_burst_iq10_with<A: DspAccel>(
        &self,
        accel: A,
        profile: MskProfile,
        words: &[u32],
        scratch: &mut MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        Self::demod_burst_iq10_rate_with(accel, profile, words, profile.decim(), scratch, on_frame)
    }

    /// Demodulates a burst already boxcar-decimated at the symbol-tier baseband rate
    /// (`4 MS/s` for `Msk1mFec`, `8 MS/s` for `Msk2m`, `16 MS/s` for `Msk4m`).
    ///
    /// Pre-decimating `Msk1mFec` (`4:1`) before buffering multiplies capture airtime by `4x`
    /// in the same SRAM ring (enabling `160..=250 B` payloads on the `+4 dB` anchor tier).
    #[inline]
    pub fn demod_burst_iq10_predecimated_with<A: DspAccel>(
        &self,
        accel: A,
        profile: MskProfile,
        words: &[u32],
        scratch: &mut MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        Self::demod_burst_iq10_rate_with(accel, profile, words, 1, scratch, on_frame)
    }

    fn demod_burst_iq10_rate_with<A: DspAccel>(
        accel: A,
        profile: MskProfile,
        words: &[u32],
        decim: usize,
        scratch: &mut MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>,
        mut on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        let fm_n = accel.fm_demod_quad_lpf3_iq10(words, decim, &mut scratch.fm);
        if fm_n < 160 {
            return 0;
        }
        // Skip the 1-block (256-sample @ 16 MS/s) quiet pre-roll and tail added by `BurstExtractor`
        // so out-of-burst FM noise does not skew p5/p95 thresholding on short bursts.
        let edge_skip = 256 / profile.decim();
        let thr_slice = if fm_n > edge_skip * 2 + 64 {
            &scratch.fm[edge_skip..fm_n - edge_skip]
        } else {
            &scratch.fm[..fm_n]
        };
        let thr = accel.fm_threshold_q12(thr_slice);
        let cfo_khz = ((i32::from(thr) * profile.cfo_scale_khz()) / 4_096) as i16;
        let sync = sync_word_for_net(profile.net_id);

        let mut eye_scale = 256i32;
        if profile.mcs == Mcs::Msk1mFec {
            let mut sum = 0i32;
            let mut cnt = 0i32;
            for &v in scratch.fm[..fm_n].iter().step_by(8) {
                sum += (i32::from(v) - i32::from(thr)).abs();
                cnt += 1;
            }
            eye_scale = (sum / cnt.max(1)).max(32);
        }

        let ph_order = rank_symbol_phases(&scratch.fm[..fm_n], thr);
        for ph in ph_order {
            let ctx = PhaseCtx {
                fm_n,
                ph,
                thr,
                cfo_khz,
                eye_scale,
                sync,
            };
            let found = if profile.mcs == Mcs::Msk4m {
                Self::demod_msk4m_phase(accel, profile, words, ctx, scratch, &mut on_frame)
            } else {
                Self::demod_msk12_phase(accel, profile, words, ctx, scratch, &mut on_frame)
            };
            if found > 0 {
                return found;
            }
        }
        0
    }
}

impl<
    const MAX_FM: usize,
    const MAX_VITERBI_BITS: usize,
    const MAX_WIRE: usize,
    const VITERBI_SLOTS: usize,
> BurstRxModem for MskModem<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>
{
    type Profile = MskProfile;
    type Scratch = MskScratch<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>;
    type Frame = LinkFrame;

    #[inline]
    fn gate_config(&self, profile: Self::Profile) -> BurstGateConfig {
        profile.gate
    }

    #[inline]
    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        self.demod_burst_iq10_with(ScalarDsp, profile, words, scratch, on_frame)
    }
}

impl<
    const MAX_FM: usize,
    const MAX_VITERBI_BITS: usize,
    const MAX_WIRE: usize,
    const VITERBI_SLOTS: usize,
> TxModem for MskModem<MAX_FM, MAX_VITERBI_BITS, MAX_WIRE, VITERBI_SLOTS>
{
    type Profile = MskProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = FskBytesTxStream<'a>;

    #[inline]
    fn begin_tx<'a>(
        &'a self,
        profile: Self::Profile,
        air_bytes: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a> {
        let (sps, dphi) = profile.tx_sps_and_dphi();
        FskBytesTxStream::new(air_bytes, sps, dphi, amp.clamp(1, 240), 40_000_000)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{FrameFlags, LinkHeader, ROOT_ADDR, encode_frame};
    use sdr_core::{BurstAdapter, BurstAdapterState, StreamingRxModem, TxStream};

    #[test]
    fn msk_all_three_mcs_tiers_roundtrip_via_traits() {
        let mut wire = [0u8; MAX_WIRE_LEN];
        let mut air = [0u8; MAX_MSK_AIR_BYTES];
        let mut dac = std::vec![0u32; 40_000];
        let mut rx = std::vec![Sample::ZERO.to_esp_iq10(); 12_288];
        let mut state: std::boxed::Box<
            BurstAdapterState<
                MskScratch<DEFAULT_MSK_BURST_WORDS, DEFAULT_MSK_VITERBI_BITS>,
                DEFAULT_MSK_BURST_WORDS,
            >,
        > = std::boxed::Box::new(BurstAdapterState::new(MskScratch::new()));
        let modem: MskModem<DEFAULT_MSK_BURST_WORDS, DEFAULT_MSK_VITERBI_BITS> = MskModem;
        let adapter: BurstAdapter<_, DEFAULT_MSK_BURST_WORDS> = BurstAdapter::new(modem);

        for mcs in [Mcs::Msk1mFec, Mcs::Msk2m, Mcs::Msk4m] {
            let profile = MskProfile::new(mcs, 0x1337);
            let hdr = LinkHeader {
                net_id: 0x1337,
                flags: FrameFlags(0),
                current_mcs: mcs,
                peer_mcs_hint: mcs,
                src_addr: 0x0042,
                dst_addr: ROOT_ADDR,
                seq: 77,
                rx_snr_db: 18,
                payload_len: 16,
                csa: None,
                epoch: None,
            };
            let wn = encode_frame(&hdr, b"Hello sdr-link!!", None, &mut wire).expect("encode");
            let an = build_msk_air_bytes(profile, &wire[..wn], &mut air);
            assert!(an > 0);

            // Stream DAC words (handles both single-bank MCS 3/4 and multi-bank MCS 2).
            let mut stream = modem.begin_tx(profile, &air[..an], 192);
            let mut n_dac = 0usize;
            loop {
                let end = (n_dac + 4_096).min(dac.len());
                let c = stream.next_chunk(&mut dac[n_dac..end]);
                n_dac += c.written;
                if c.done {
                    break;
                }
            }

            // Resample 40 MS/s DAC -> 16 MS/s RX iq10 with quiet noise floor before/after.
            let quiet = Sample::new(2, -1).to_esp_iq10();
            rx.fill(quiet);
            let n_rx = (n_dac * 2) / 5;
            for i in 0..n_rx {
                let s = Sample::from_esp_dac_iq10(dac[(i * 5) / 2]);
                rx[512 + i] = s.to_esp_iq10();
            }

            state.extractor.reset_burst();
            let mut got = None;
            let total_rx = (512 + n_rx + 1_024).min(rx.len());
            for blk in rx[..total_rx].chunks(256) {
                adapter.push_iq10(profile, blk, &mut state, |frame, meta| {
                    got = Some((*frame, meta));
                });
            }
            let (frame, meta) = got.unwrap_or_else(|| panic!("failed to decode {mcs:?}"));
            assert_eq!(frame.hdr.seq, 77);
            assert_eq!(frame.payload_bytes(), b"Hello sdr-link!!");
            assert!(
                meta.snr_db_q4 >= (i16::from(mcs.min_snr_db()) + 2) * 16,
                "{mcs:?} clean-channel SNR depressed below floor+2 dB: {} dB",
                meta.snr_db_q4 / 16
            );
        }
    }
}
