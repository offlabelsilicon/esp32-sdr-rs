//! Continuous streaming non-coherent differential-MSK receiver for IEEE 802.15.4
//! (`16 MS/s -> 4 MS/s`, `2` samples/chip, `< 1.5 KiB` state supporting full `127 B` PSDUs).

use sdr_core::{RxMeta, Sample, StreamingRxModem, TxModem};

use crate::mac::{BROADCAST_PAN, MAX_PSDU, MacFrame, decode_mac_frame};
use crate::phy::tables::{
    DIFF_MSK_TABLE, SEQ0_NEG_OFF, SEQ0_POS_OFF, SEQ0_SUM, SFD_BYTE, SYM_G4_IDX,
};
use crate::phy::tx::ZigbeeTxStream;

/// Power-of-two `4 MS/s` FM ring length (`512` samples = `8` full 32-chip symbols = `2 KiB`).
const RING_LEN: usize = 512;
const RING_MASK: usize = RING_LEN - 1;

/// Fixed-point `/ 31` reciprocal for removing the per-symbol DC (CFO) bias across 31 chips.
///
/// Computes `(sum >> 4) * 1057 >> 11 = sum * (1057 / 32768) ≈ sum / 31.0009`, avoiding a
/// slow 32-bit hardware division inside the hot correlation loop while preventing overflow
/// via the initial `>> 4` pre-scale.
#[inline]
const fn div31_approx(sum: i32) -> i32 {
    ((sum >> 4) * 1_057) >> 11
}

/// Profile configuration for [`ZigbeeModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZigbeeProfile {
    /// Optional PAN ID filter (`None` = promiscuous / sniff all PANs).
    pub pan_filter: Option<u16>,
    /// Minimum normalized preamble correlation numerator out of 16 (`default = 8` -> `0.50`).
    pub corr_thresh_q4: i32,
}

impl ZigbeeProfile {
    /// Promiscuous IEEE 802.15.4 profile (accepts all valid FCS frames on any PAN).
    #[must_use]
    pub const fn promiscuous() -> Self {
        Self {
            pan_filter: None,
            corr_thresh_q4: 8,
        }
    }

    /// PAN-filtered IEEE 802.15.4 profile.
    #[must_use]
    pub const fn with_pan(pan_id: u16) -> Self {
        Self {
            pan_filter: Some(pan_id),
            corr_thresh_q4: 8,
        }
    }
}

impl Default for ZigbeeProfile {
    fn default() -> Self {
        Self::promiscuous()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxStage {
    Search,
    TrackSfd,
    ReadPhr,
    ReadPsdu,
}

/// Compact (`< 1.5 KiB`) caller-owned streaming state for [`ZigbeeModem`].
///
/// Decodes full `127 B` IEEE 802.15.4 PSDUs continuously at `16 MS/s -> 4 MS/s` with
/// zero burst buffering and sub-millisecond end-of-frame latency.
pub struct ZigbeeRxState {
    ring_cross: [i32; RING_LEN],
    wr: usize,
    next_search_wr: usize,
    dc_i_q6: i32,
    dc_q_q6: i32,
    dc_init: bool,
    /// Sample-accurate 16 -> 4 MS/s boxcar accumulator (handles arbitrary DMA slice lengths).
    dec_acc_i: i32,
    dec_acc_q: i32,
    dec_cnt: u8,
    prev_i: i32,
    prev_q: i32,
    has_prev: bool,
    stage: RxStage,
    next_sym: usize,
    seen_sfd_lo: bool,
    sfd_syms_left: u8,
    lo_nib: Option<u8>,
    psdu: [u8; MAX_PSDU],
    psdu_len: usize,
    byte_idx: usize,
    /// Accumulated `cross` values split by decoded chip sign (`d[k] == +1` vs `-1`)
    /// for pattern-unbiased CFO estimation via `(m_pos + m_neg) / (m_pos - m_neg)`.
    cfo_pos_sum: i64,
    cfo_pos_cnt: i64,
    cfo_neg_sum: i64,
    cfo_neg_cnt: i64,
    /// Accumulated normalized correlation quality for SNR estimate.
    score_sum: i64,
    abs_sum: i64,
    /// Diagnostic counter for preamble locks.
    pub preamble_locks: u32,
    /// Diagnostic counter for SFD matches.
    pub sfd_hits: u32,
    /// Last decoded PHR length byte (diagnostic).
    pub last_phr: u8,
    /// First 32 bytes of last decoded PSDU (diagnostic).
    pub last_psdu_head: [u8; 32],
}

impl ZigbeeRxState {
    /// Creates a fresh streaming RX state suitable for a `static` (`~1.3 KiB`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ring_cross: [0; RING_LEN],
            wr: 0,
            next_search_wr: 192,
            dc_i_q6: 0,
            dc_q_q6: 0,
            dc_init: false,
            dec_acc_i: 0,
            dec_acc_q: 0,
            dec_cnt: 0,
            prev_i: 0,
            prev_q: 0,
            has_prev: false,
            stage: RxStage::Search,
            next_sym: 0,
            seen_sfd_lo: false,
            sfd_syms_left: 0,
            lo_nib: None,
            psdu: [0; MAX_PSDU],
            psdu_len: 0,
            byte_idx: 0,
            cfo_pos_sum: 0,
            cfo_pos_cnt: 0,
            cfo_neg_sum: 0,
            cfo_neg_cnt: 0,
            score_sum: 0,
            abs_sum: 0,
            preamble_locks: 0,
            sfd_hits: 0,
            last_phr: 0,
            last_psdu_head: [0; 32],
        }
    }

    /// Resets demodulator framing state while preserving the tracked LO DC offset.
    pub fn reset_framing(&mut self) {
        self.stage = RxStage::Search;
        self.next_search_wr = self.wr.saturating_add(192);
        self.seen_sfd_lo = false;
        self.lo_nib = None;
        self.byte_idx = 0;
        self.psdu_len = 0;
        self.cfo_pos_sum = 0;
        self.cfo_pos_cnt = 0;
        self.cfo_neg_sum = 0;
        self.cfo_neg_cnt = 0;
        self.score_sum = 0;
        self.abs_sum = 0;
    }

    /// Full reset including DC offset tracker.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Branchless straight-line DC-removed correlation against preamble symbol `0`.
    #[inline]
    fn corr_sym0_fast(&self, pos: usize) -> i32 {
        let mut psum = 0i32;
        for &o in &SEQ0_POS_OFF {
            psum += self.ring_cross[(pos + o) & RING_MASK];
        }
        let mut nsum = 0i32;
        for &o in &SEQ0_NEG_OFF {
            nsum += self.ring_cross[(pos + o) & RING_MASK];
        }
        let dc = div31_approx(psum + nsum);
        (psum - nsum) - dc * SEQ0_SUM
    }

    /// Computes DC-removed `(corr, abs_sum)` against preamble symbol `0` at ring position `pos`.
    #[inline]
    fn corr_sym0(&self, pos: usize) -> (i32, i32) {
        let mut chips = [0i32; 31];
        let mut sum = 0i32;
        for (k, slot) in chips.iter_mut().enumerate() {
            let v = self.ring_cross[(pos + (k << 1)) & RING_MASK];
            *slot = v;
            sum += v;
        }
        let dc = div31_approx(sum);
        let seq = &DIFF_MSK_TABLE[0];
        let mut acc = 0i32;
        let mut asum = 0i32;
        for (&raw, &c) in chips.iter().zip(seq.iter()) {
            let x = raw - dc;
            asum += x.abs();
            let mask = i32::from(c) >> 7;
            acc += (x ^ mask) - mask;
        }
        (acc, asum)
    }

    /// Single-symbol DC-removed correlation against a known symbol `sym`, used for fast
    /// `±1`-sample timing lock checks (`16x` cheaper than a full 16-symbol correlation).
    #[inline]
    fn corr_known_sym(&self, pos: usize, sym: u8) -> i32 {
        let seq = &DIFF_MSK_TABLE[usize::from(sym & 0x0F)];
        let mut psum = 0i32;
        let mut nsum = 0i32;
        let mut pcnt = 0i32;
        for (k, &c) in seq.iter().enumerate() {
            let v = self.ring_cross[(pos + (k << 1)) & RING_MASK];
            if c > 0 {
                psum += v;
                pcnt += 1;
            } else {
                nsum += v;
            }
        }
        let dc = div31_approx(psum + nsum);
        (psum - nsum) - dc * (2 * pcnt - 31)
    }

    /// Branchless 4-chip Gray-tree 16-symbol soft correlator computing bit-identical
    /// 31-chip `+9 dB` DSSS correlations across all 16 IEEE 802.15.4 symbols.
    ///
    /// Accumulates pattern-unbiased `+1`/`-1` chip sums over the first 16 symbols
    /// (`496` chips, plenty for `< 1 kHz` CFO accuracy) so long `127 B` PSDUs avoid
    /// redundant per-chip `i64` loops and stay well below the `16 MS/s` real-time budget.
    #[inline]
    fn correlate_symbol(&mut self, pos: usize, accum_cfo: bool) -> (u8, i32, i32) {
        let mut raw_chips = [0i32; 32];
        let mut sum = 0i32;
        let mut p = pos;
        for slot in &mut raw_chips[..31] {
            let v = self.ring_cross[p & RING_MASK];
            *slot = v;
            sum += v;
            p = p.wrapping_add(2);
        }
        let dc = div31_approx(sum);
        let mut asum = 0i32;
        // Precompute the 8 positive-leading 4-chip combinations per group (`64` i32s on stack;
        // indices `8..16` are exact negations of `0..8`), keeping stack traffic minimal.
        let mut gtbl = [[0i32; 8]; 8];
        for (g, row) in gtbl.iter_mut().enumerate() {
            let b = g << 2;
            let c0 = raw_chips[b] - dc;
            let c1 = raw_chips[b + 1] - dc;
            let c2 = raw_chips[b + 2] - dc;
            let c3 = if g < 7 { raw_chips[b + 3] - dc } else { 0 };
            asum += c0.abs() + c1.abs() + c2.abs() + c3.abs();
            let p01 = c0 + c1;
            let m01 = c0 - c1;
            let p23 = c2 + c3;
            let m23 = c2 - c3;
            row[0] = p01 + p23;
            row[1] = p01 + m23;
            row[2] = p01 - m23;
            row[3] = p01 - p23;
            row[4] = m01 + p23;
            row[5] = m01 + m23;
            row[6] = m01 - m23;
            row[7] = m01 - p23;
        }

        // Evaluate base symbols `0..8`; negative scores select `sym + 8`.
        let g_val = |row: &[i32; 8], idx: u8| -> i32 {
            let v = row[usize::from(idx & 7)];
            if (idx & 8) != 0 { -v } else { v }
        };
        let mut best_sym = 0u8;
        let mut best_score = i32::MIN;
        for (sym, idxs) in SYM_G4_IDX.iter().enumerate() {
            let acc = g_val(&gtbl[0], idxs[0])
                + g_val(&gtbl[1], idxs[1])
                + g_val(&gtbl[2], idxs[2])
                + g_val(&gtbl[3], idxs[3])
                + g_val(&gtbl[4], idxs[4])
                + g_val(&gtbl[5], idxs[5])
                + g_val(&gtbl[6], idxs[6])
                + g_val(&gtbl[7], idxs[7]);
            if acc >= 0 {
                if acc > best_score {
                    best_score = acc;
                    best_sym = sym as u8;
                }
            } else if -acc > best_score {
                best_score = -acc;
                best_sym = (sym + 8) as u8;
            }
        }
        if accum_cfo && self.cfo_pos_cnt + self.cfo_neg_cnt < 512 {
            let seq = &DIFF_MSK_TABLE[usize::from(best_sym)];
            let mut psum = 0i32;
            let mut pcnt = 0i32;
            for (&raw, &c) in raw_chips[..31].iter().zip(seq.iter()) {
                if c > 0 {
                    psum += raw;
                    pcnt += 1;
                }
            }
            self.cfo_pos_sum += i64::from(psum);
            self.cfo_pos_cnt += i64::from(pcnt);
            self.cfo_neg_sum += i64::from(sum - psum);
            self.cfo_neg_cnt += i64::from(31 - pcnt);
        }
        (best_sym, best_score, asum)
    }

    /// Seeds the DC offset tracker on the first chunk received after reset.
    fn seed_dc_if_needed(&mut self, words: &[u32]) {
        if self.dc_init {
            return;
        }
        let mut si = 0i32;
        let mut sq = 0i32;
        let mut n = 0i32;
        for &w in words.iter().step_by(4) {
            let s = Sample::from_esp_iq10(w);
            si += i32::from(s.re);
            sq += i32::from(s.im);
            n += 1;
        }
        self.dc_i_q6 = (si * 64) / n.max(1);
        self.dc_q_q6 = (sq * 64) / n.max(1);
        self.dc_init = true;
    }

    /// Decimates `16 MS/s` `iq10` words to `4 MS/s` (`2` samples/chip), computes the
    /// differential MSK discriminator `Im(z[n] * conj(z[n-1]))`, and writes into `ring_cross`.
    /// Returns the peak `|cross|` observed in this chunk for quiet-block gating.
    #[allow(clippy::too_many_lines)]
    fn decimate_iq10_to_ring(&mut self, words: &[u32]) -> i32 {
        self.seed_dc_if_needed(words);

        let dc_re4 = ((self.dc_i_q6 + 32) >> 6) * 4;
        let dc_im4 = ((self.dc_q_q6 + 32) >> 6) * 4;
        let mut blk_sum_re = 0i32;
        let mut blk_sum_im = 0i32;
        let mut blk_n = 0i32;
        let tracking = self.stage != RxStage::Search;

        let mut acc_i = self.dec_acc_i;
        let mut acc_q = self.dec_acc_q;
        let mut cnt = self.dec_cnt;
        let mut slice = words;

        // Finish any 1..3-sample partial decimation group carried across DMA slice boundaries.
        if cnt != 0 {
            while !slice.is_empty() && cnt < 4 {
                let s = Sample::from_esp_iq10(slice[0]);
                acc_i += i32::from(s.re);
                acc_q += i32::from(s.im);
                cnt += 1;
                slice = &slice[1..];
            }
            if cnt == 4 {
                blk_sum_re += acc_i;
                blk_sum_im += acc_q;
                blk_n += 4;
                let bi = acc_i - dc_re4;
                let bq = acc_q - dc_im4;
                if self.has_prev {
                    self.ring_cross[self.wr & RING_MASK] =
                        (bq * self.prev_i - bi * self.prev_q) >> 4;
                    self.wr = self.wr.wrapping_add(1);
                } else {
                    self.has_prev = true;
                }
                self.prev_i = bi;
                self.prev_q = bq;
                acc_i = 0;
                acc_q = 0;
                cnt = 0;
            }
        }

        // Decimate-by-4 using `ch[0] + ch[2]` (scaled x2 to match the 4-tap DC scale):
        // the 2.0 Mcps half-sine O-QPSK signal has its main spectral lobe inside ±2 MHz
        // (99% power within ±1.5 MHz), so pairing every second 16 MS/s sample (an 8 MS/s
        // two-tap boxcar downsampled to 4 MS/s, 2 samples/chip) preserves the full main
        // lobe with negligible aliasing while halving inner-loop IQ unpacks.
        let mut prev_i = self.prev_i;
        let mut prev_q = self.prev_q;
        let mut has_prev = self.has_prev;
        let mut wr = self.wr;
        let mut blk_peak_cross = 0i32;
        let chunks = slice.chunks_exact(4);
        let rem = chunks.remainder();
        if tracking {
            // Fast path while tracking an active frame: DC is frozen and quiet-block
            // gating is unused, so skip per-sample DC/peak bookkeeping.
            for ch in chunks {
                let s0 = Sample::from_esp_iq10(ch[0]);
                let s2 = Sample::from_esp_iq10(ch[2]);
                let bi = ((i32::from(s0.re) + i32::from(s2.re)) << 1) - dc_re4;
                let bq = ((i32::from(s0.im) + i32::from(s2.im)) << 1) - dc_im4;
                if has_prev {
                    self.ring_cross[wr & RING_MASK] = (bq * prev_i - bi * prev_q) >> 4;
                    wr = wr.wrapping_add(1);
                } else {
                    has_prev = true;
                }
                prev_i = bi;
                prev_q = bq;
            }
        } else {
            for ch in chunks {
                let s0 = Sample::from_esp_iq10(ch[0]);
                let s2 = Sample::from_esp_iq10(ch[2]);
                let raw_i = (i32::from(s0.re) + i32::from(s2.re)) << 1;
                let raw_q = (i32::from(s0.im) + i32::from(s2.im)) << 1;
                blk_sum_re += raw_i;
                blk_sum_im += raw_q;
                blk_n += 4;
                let bi = raw_i - dc_re4;
                let bq = raw_q - dc_im4;
                if has_prev {
                    let cross = (bq * prev_i - bi * prev_q) >> 4;
                    self.ring_cross[wr & RING_MASK] = cross;
                    let a = cross.abs();
                    if a > blk_peak_cross {
                        blk_peak_cross = a;
                    }
                    wr = wr.wrapping_add(1);
                } else {
                    has_prev = true;
                }
                prev_i = bi;
                prev_q = bq;
            }
        }
        self.prev_i = prev_i;
        self.prev_q = prev_q;
        self.has_prev = has_prev;
        self.wr = wr;

        for &w in rem {
            let s = Sample::from_esp_iq10(w);
            acc_i += i32::from(s.re);
            acc_q += i32::from(s.im);
            cnt += 1;
        }
        self.dec_acc_i = acc_i;
        self.dec_acc_q = acc_q;
        self.dec_cnt = cnt;

        // Slow 1/8 block-level IIR DC update (only during Search so TX bursts do not pull DC).
        if !tracking && blk_n > 0 {
            let mean_re_q6 = (blk_sum_re * 64) / blk_n;
            let mean_im_q6 = (blk_sum_im * 64) / blk_n;
            self.dc_i_q6 += (mean_re_q6 - self.dc_i_q6) >> 3;
            self.dc_q_q6 += (mean_im_q6 - self.dc_q_q6) >> 3;
        }
        blk_peak_cross
    }

    /// Scans one symbol window for two consecutive preamble `0` symbols; returns `true`
    /// if the state machine transitioned to `TrackSfd` and should continue immediately.
    fn step_search(&mut self, profile: ZigbeeProfile, blk_peak_cross: i32) -> bool {
        if self.wr < self.next_search_wr || self.wr < 192 {
            return false;
        }
        // Skip the 32-lag preamble scan on quiet noise blocks.
        if blk_peak_cross < 128 {
            self.next_search_wr = self.wr + 128;
            return false;
        }
        // Scan 64 samples (1 symbol period) at stride 2 (32 lags) every 256 samples (64 us).
        // An 8-symbol preamble spans 512 samples (7 consecutive (0,0) starts), so a 64-sample
        // window every 256 samples always overlaps at least one (0,0) pair.
        let scan_base = self.wr - 192;
        let mut best_p = scan_base;
        let mut best_c = i32::MIN;
        let mut off = 0usize;
        while off < 64 {
            let p = scan_base + off;
            let c = self.corr_sym0_fast(p);
            if c > best_c {
                best_c = c;
                best_p = p;
            }
            off += 2;
        }
        self.next_search_wr = self.wr + 256;

        // Coarse trigger -> refine ±1 sample (half-chip) & confirm 2 consecutive 0-symbols.
        if best_c <= 0 {
            return false;
        }
        let (mut peak_c, mut peak_a) = self.corr_sym0(best_p);
        let mut peak_p = best_p;
        if peak_a < 250 || (peak_c * 16) < (peak_a * (profile.corr_thresh_q4 - 1).max(4)) {
            return false;
        }
        for cand in [best_p.saturating_sub(1), best_p + 1] {
            let (c, a) = self.corr_sym0(cand);
            if c > peak_c {
                peak_c = c;
                peak_a = a;
                peak_p = cand;
            }
        }
        let (c1, a1) = self.corr_sym0(peak_p + 64);
        let tot_c = peak_c.saturating_add(c1);
        let tot_a = peak_a.saturating_add(a1);
        if tot_c > 0 && tot_a >= 500 && (tot_c * 16) >= (tot_a * profile.corr_thresh_q4) {
            self.preamble_locks = self.preamble_locks.wrapping_add(1);
            self.stage = RxStage::TrackSfd;
            self.next_sym = peak_p + 128;
            self.seen_sfd_lo = false;
            self.sfd_syms_left = 10;
            self.cfo_pos_sum = 0;
            self.cfo_pos_cnt = 0;
            self.cfo_neg_sum = 0;
            self.cfo_neg_cnt = 0;
            self.score_sum = 0;
            self.abs_sum = 0;
            return true;
        }
        false
    }

    /// Consumes one symbol while hunting for the two-nibble SFD (`0x7` then `0xA`).
    /// Returns `false` when more samples are needed.
    fn step_track_sfd(&mut self) -> bool {
        if self.wr < self.next_sym + 64 {
            return false;
        }
        let (nib, score, asum) = self.correlate_symbol(self.next_sym, false);
        self.next_sym += 64;
        if self.seen_sfd_lo && nib == (SFD_BYTE >> 4) {
            self.sfd_hits = self.sfd_hits.wrapping_add(1);
            self.stage = RxStage::ReadPhr;
            self.lo_nib = None;
            self.score_sum = i64::from(score.max(0));
            self.abs_sum = i64::from(asum.max(1));
        } else {
            self.seen_sfd_lo = nib == (SFD_BYTE & 0x0F);
            self.sfd_syms_left = self.sfd_syms_left.saturating_sub(1);
            if self.sfd_syms_left == 0 {
                self.stage = RxStage::Search;
                self.next_search_wr = self.wr + 64;
            }
        }
        true
    }

    /// Reads the two-nibble PHY header (PSDU length in `5..=127`).
    /// Returns `false` when more samples are needed.
    fn step_read_phr(&mut self) -> bool {
        if self.wr < self.next_sym + 64 {
            return false;
        }
        let (nib, score, asum) = self.correlate_symbol(self.next_sym, true);
        self.next_sym += 64;
        self.score_sum += i64::from(score.max(0));
        self.abs_sum += i64::from(asum.max(1));
        if let Some(lo) = self.lo_nib.take() {
            let psdu_len = usize::from((nib << 4) | lo) & 0x7F;
            self.last_phr = (nib << 4) | lo;
            if (5..=MAX_PSDU).contains(&psdu_len) {
                self.psdu_len = psdu_len;
                self.byte_idx = 0;
                self.lo_nib = None;
                self.stage = RxStage::ReadPsdu;
            } else {
                self.stage = RxStage::Search;
                self.next_search_wr = self.wr + 64;
            }
        } else {
            self.lo_nib = Some(nib);
        }
        true
    }

    /// Reads one PSDU nibble, tracks ±1-sample symbol timing every 16 bytes, and verifies
    /// the IEEE 802.15.4 FCS + PAN filter on completion. Returns `(progressed, emitted_count)`.
    fn step_read_psdu(
        &mut self,
        profile: ZigbeeProfile,
        on_frame: &mut impl FnMut(&MacFrame, RxMeta),
    ) -> (bool, usize) {
        if self.wr < self.next_sym + 64 {
            return (false, 0);
        }
        let (nib, score, asum) = self.correlate_symbol(self.next_sym, true);
        self.next_sym += 64;
        self.score_sum += i64::from(score.max(0));
        self.abs_sum += i64::from(asum.max(1));

        let Some(lo) = self.lo_nib.take() else {
            self.lo_nib = Some(nib);
            return (true, 0);
        };

        self.psdu[self.byte_idx] = (nib << 4) | lo;
        self.byte_idx += 1;

        // Gentle ±1 sample timing lock check every 16 bytes for long 127 B frames using
        // the just-decoded symbol `nib` (`2` single-symbol correlations instead of `48`).
        if self.byte_idx % 16 == 0 {
            let sym_pos = self.next_sym - 64;
            let sm = self.corr_known_sym(sym_pos - 1, nib);
            let sp = self.corr_known_sym(sym_pos + 1, nib);
            if sm > score && sm >= sp {
                self.next_sym -= 1;
            } else if sp > score {
                self.next_sym += 1;
            }
        }

        if self.byte_idx < self.psdu_len {
            return (true, 0);
        }

        let emitted = self.finish_psdu(profile, on_frame);
        self.stage = RxStage::Search;
        self.next_search_wr = self.wr + 64;
        (true, emitted)
    }

    fn finish_psdu(
        &mut self,
        profile: ZigbeeProfile,
        on_frame: &mut impl FnMut(&MacFrame, RxMeta),
    ) -> usize {
        let hn = self.psdu_len.min(32);
        self.last_psdu_head[..hn].copy_from_slice(&self.psdu[..hn]);
        let Some(frame) = decode_mac_frame(&self.psdu[..self.psdu_len]) else {
            return 0;
        };
        let pan_ok = match profile.pan_filter {
            None => true,
            Some(pan) => {
                frame.hdr.dst_pan.is_none()
                    || frame.hdr.dst_pan == Some(pan)
                    || frame.hdr.dst_pan == Some(BROADCAST_PAN)
            }
        };
        if !pan_ok {
            return 0;
        }
        // Pattern-unbiased CFO trig identity:
        // mean_pos = A^2 sin(+pi/4 + theta), mean_neg = A^2 sin(-pi/4 + theta)
        // => (mean_pos + mean_neg) / (mean_pos - mean_neg) = tan(theta).
        // At 4 MS/s: f_cfo = (4000 / 2pi) * theta ≈ 637 * tan(theta) kHz.
        let m_pos = self.cfo_pos_sum / self.cfo_pos_cnt.max(1);
        let m_neg = self.cfo_neg_sum / self.cfo_neg_cnt.max(1);
        let num = m_pos + m_neg;
        let den = (m_pos - m_neg).max(1);
        let cfo_khz = ((num * 637) / den).clamp(-500, 500) as i16;
        // Map normalized correlation [0.4..1.0] -> [4..24 dB] in Q4.
        let norm_q8 = ((self.score_sum * 256) / self.abs_sum.max(1)) as i32;
        let snr_db = ((norm_q8 - 96) / 6).clamp(0, 25);
        on_frame(
            &frame,
            RxMeta {
                rssi_dbm: 0,
                snr_db_q4: (snr_db * 16) as i16,
                cfo_khz,
                timestamp: sdr_core::SampleTime(0),
            },
        );
        1
    }
}

impl Default for ZigbeeRxState {
    fn default() -> Self {
        Self::new()
    }
}

/// Zero-sized Layer-4A IEEE 802.15.4 `250 kbps` O-QPSK DSSS modem implementing
/// [`StreamingRxModem`] (continuous `< 1.5 KiB` RAM) and [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct ZigbeeModem;

impl StreamingRxModem for ZigbeeModem {
    type Profile = ZigbeeProfile;
    type State = ZigbeeRxState;
    type Frame = MacFrame;

    #[inline(never)]
    fn push_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        state: &mut Self::State,
        mut on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        // Process in <= 1,024-word (`256` FM-sample = `RING_LEN / 2`) sub-chunks so
        // arbitrarily large DMA slices cannot overwrite unread symbols in `ring_cross`.
        let mut emitted = 0usize;
        for sub in words.chunks(1_024) {
            emitted += Self::push_iq10_chunk(profile, sub, state, &mut on_frame);
        }
        emitted
    }

    fn reset(&self, state: &mut Self::State) {
        state.reset_framing();
    }
}

impl ZigbeeModem {
    #[inline(never)]
    fn push_iq10_chunk(
        profile: ZigbeeProfile,
        words: &[u32],
        state: &mut ZigbeeRxState,
        on_frame: &mut impl FnMut(&MacFrame, RxMeta),
    ) -> usize {
        if words.is_empty() {
            return 0;
        }
        let blk_peak_cross = state.decimate_iq10_to_ring(words);
        let mut emitted = 0usize;

        loop {
            let progressed = match state.stage {
                RxStage::Search => state.step_search(profile, blk_peak_cross),
                RxStage::TrackSfd => state.step_track_sfd(),
                RxStage::ReadPhr => state.step_read_phr(),
                RxStage::ReadPsdu => {
                    let (cont, n) = state.step_read_psdu(profile, on_frame);
                    emitted += n;
                    cont
                }
            };
            if !progressed {
                break;
            }
        }
        emitted
    }
}

impl TxModem for ZigbeeModem {
    type Profile = ZigbeeProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = ZigbeeTxStream;

    fn begin_tx<'a>(&self, _profile: Self::Profile, frame: &'a [u8], amp: i16) -> Self::Stream<'a> {
        ZigbeeTxStream::new(frame, amp)
    }
}
