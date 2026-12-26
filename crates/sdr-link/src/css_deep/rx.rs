//! Streaming sub-noise `CSS SF8/SF9/SF10 + K = 7 R1/2` soft-Viterbi receiver.

use sdr_core::{
    CodeRate, Complex32, DspAccel, RxMeta, Sample, ScalarDsp, StreamingRxModem, ViterbiScratch,
    power_to_db_q4,
};

use crate::css_common::decimator::CssDecimatorCore;
use crate::css_common::{gray_decode16, signed_mod};
use crate::frame::{
    BASE_HDR_LEN, CRC_LEN, LinkFrame, MAX_WIRE_LEN, decode_frame_with, pn9_xor_seeded,
};

use super::tables::{ref_chirp_q15, static_ref_chirp};
use super::{
    CssDeepProfile, CssDeepSf, DEFAULT_CSS_DEEP_RING_CHIPS, DEFAULT_CSS_DEEP_VITERBI_BITS,
    MAX_DEEP_BLOCK_WIRE_BYTES, MAX_DEEP_CODED_BITS, SFD_SYMS,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DeepRxPhase {
    SearchPreamble,
    WaitSfd {
        up_pk: usize,
        wait_syms: u8,
    },
    TrackSfd {
        up_pk: usize,
        first_dn_win: usize,
        best_dn_pk: usize,
        best_dn_pwr: u64,
        hits: u8,
        probe_step: u8,
        w0: usize,
    },
    MeasureCfo {
        shift: usize,
        step: u8,
    },
    /// Incrementally demodulates payload symbols (`slot = 0..=n_syms`) and runs each
    /// Viterbi hypothesis (`0`, `-M`, `+M` symbol + Viterbi) on its own paced step so
    /// every callback performs at most one FFT or one Viterbi decode.
    DecodePayload {
        shift: usize,
        slot: usize,
        snr_acc_q4: i32,
    },
}

/// Caller-owned zero-heap state for [`CssDeepModem`].
///
/// `RING_CHIPS` must be a multiple of `1024` (`>= 2048`). `MAX_VITERBI_BITS` must
/// be at least `(block_wire_bytes + 1) * 8 + 6`.
pub struct CssDeepState<
    const RING_CHIPS: usize = DEFAULT_CSS_DEEP_RING_CHIPS,
    const MAX_VITERBI_BITS: usize = DEFAULT_CSS_DEEP_VITERBI_BITS,
> {
    decim: CssDecimatorCore,
    chips: [(i8, i8); RING_CHIPS],
    chip_wr: usize,
    chips_since_step: usize,

    rx_phase: DeepRxPhase,
    last_up_pk: usize,
    up_streak: u8,
    cfo_q8: i32,

    fft_buf: [Complex32; 1_024],
    acc_mag: [u32; 1_024],
    chip_tmp: [Sample; 1_024],
    cfo_ref: [Sample; 1_024],
    // Extra 20 LLR slots hold symbol `-1` (`[0..bps]`) and `+1` (`[bps + n_syms*bps..]`)
    // so `-M` and `+M` boundary retries reuse all interior symbol FFTs (1 FFT instead of 90).
    llrs: [i8; MAX_DEEP_CODED_BITS + 20],
    viterbi: ViterbiScratch<MAX_VITERBI_BITS>,
    decoded_block: [u8; MAX_DEEP_BLOCK_WIRE_BYTES + 1],
    /// Live RX diagnostics `(pre_locks, sfd_locks, block_tries, last_cfo_q8, last_wlen)`.
    pub diag: (u32, u32, u32, i32, u8),
}

impl<const RING_CHIPS: usize, const MAX_VITERBI_BITS: usize>
    CssDeepState<RING_CHIPS, MAX_VITERBI_BITS>
{
    #[inline]
    const fn ring_idx(pos: usize) -> usize {
        if RING_CHIPS.is_power_of_two() {
            pos & (RING_CHIPS - 1)
        } else {
            pos % RING_CHIPS
        }
    }

    /// Creates zero-initialized deep CSS+FEC state suitable for a `static` (`.bss`).
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` placement via ConstStaticCell.
    pub const fn new() -> Self {
        const {
            assert!(
                RING_CHIPS >= 2048 && RING_CHIPS.trailing_zeros() >= 10,
                "CssDeepState RING_CHIPS must be a multiple of 1024 >= 2048"
            );
        }
        Self {
            decim: CssDecimatorCore::new(),
            chips: [(0, 0); RING_CHIPS],
            chip_wr: 0,
            chips_since_step: 0,
            rx_phase: DeepRxPhase::SearchPreamble,
            last_up_pk: 0,
            up_streak: 0,
            cfo_q8: 0,
            fft_buf: [Complex32::ZERO; 1_024],
            acc_mag: [0; 1_024],
            chip_tmp: [Sample::ZERO; 1_024],
            cfo_ref: [Sample::ZERO; 1_024],
            llrs: [0; MAX_DEEP_CODED_BITS + 20],
            viterbi: ViterbiScratch::new(),
            decoded_block: [0; MAX_DEEP_BLOCK_WIRE_BYTES + 1],
            diag: (0, 0, 0, 0, 0),
        }
    }

    fn reset_sync(&mut self) {
        self.rx_phase = DeepRxPhase::SearchPreamble;
        self.up_streak = 0;
    }

    /// Returns the most recent dechirped complex FFT buffer (`[0..sf.chips()]`) for
    /// spectrum inspection or SNR diagnostics.
    #[must_use]
    pub fn last_fft_buf(&self) -> &[Complex32] {
        &self.fft_buf
    }

    #[inline(never)]
    fn decimate_into_ring(&mut self, words: &[u32]) -> usize {
        let mut chip_wr = self.chip_wr;
        let chips = &mut self.chips;
        let written = self.decim.decimate_words(words, |ci, cq| {
            chips[Self::ring_idx(chip_wr)] = (ci, cq);
            chip_wr = chip_wr.wrapping_add(1);
        });
        self.chip_wr = chip_wr;
        written
    }

    /// Fused de-chirp + BFP FFT + 2-bin scalloped peak search (`peak_pwr + max(neighbor)`
    /// eliminates the `-3.9 dB` half-bin FFT scalloping loss during sub-noise acquisition).
    #[inline(never)]
    fn dechirp_fft_with_ref<A: DspAccel>(
        &mut self,
        accel: A,
        m: usize,
        start: usize,
        use_cfo_ref: bool,
        sf: CssDeepSf,
        dechirp_down: bool,
    ) -> (usize, u64, u64) {
        let ridx = Self::ring_idx(start);
        let first = m.min(RING_CHIPS - ridx);
        for (dst, &(s_re, s_im)) in self.chip_tmp[..first]
            .iter_mut()
            .zip(&self.chips[ridx..ridx + first])
        {
            *dst = Sample::new(i16::from(s_re) << 3, i16::from(s_im) << 3);
        }
        if first < m {
            for (dst, &(s_re, s_im)) in self.chip_tmp[first..m]
                .iter_mut()
                .zip(&self.chips[..m - first])
            {
                *dst = Sample::new(i16::from(s_re) << 3, i16::from(s_im) << 3);
            }
        }
        let ref_slice: &[Sample] = if use_cfo_ref {
            &self.cfo_ref[..m]
        } else {
            static_ref_chirp(sf, dechirp_down)
        };
        let (_exp, peak_bin, peak_mag, total_mag) =
            accel.dechirp_and_fft_peak_bfp(&self.chip_tmp[..m], ref_slice, &mut self.fft_buf[..m]);

        let prev = self.fft_buf[(peak_bin + m - 1) & (m - 1)].mag_sq();
        let next = self.fft_buf[(peak_bin + 1) & (m - 1)].mag_sq();
        let peak2_u64 = peak_mag.saturating_add(prev.max(next));
        let other = total_mag.saturating_sub(peak2_u64);
        let avg_other = (other >> m.trailing_zeros()).max(1);
        (peak_bin, peak2_u64, avg_other)
    }

    #[inline]
    fn dechirp_fft<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssDeepSf,
        start: usize,
        dechirp_down: bool,
        cfo_q8: i32,
    ) -> (usize, u64, u64) {
        let m = sf.chips();
        if cfo_q8 == 0 {
            self.dechirp_fft_with_ref(accel, m, start, false, sf, dechirp_down)
        } else {
            for (k, slot) in self.cfo_ref.iter_mut().enumerate().take(m) {
                let (cr, ci) = ref_chirp_q15(sf, k, dechirp_down, cfo_q8);
                *slot = Sample::new(cr as i16, ci as i16);
            }
            self.dechirp_fft_with_ref(accel, m, start, true, sf, dechirp_down)
        }
    }

    /// Computes non-coherent Max-Log-MAP soft bit LLRs (`+127` = bit 1, `-127` = bit 0)
    /// from `self.fft_buf[..m]` using Robertson's `max + 0.375 * min` magnitude
    /// approximation (< 3.5% max error without `sqrt`), normalized by per-symbol mean
    /// magnitude so BFP shifts cancel out automatically.
    #[inline]
    fn robertson_mag(c: Complex32) -> i32 {
        let ax = c.re.unsigned_abs();
        let ay = c.im.unsigned_abs();
        let (hi, lo) = if ax >= ay { (ax, ay) } else { (ay, ax) };
        (hi + ((lo * 3) >> 3)) as i32
    }

    #[inline]
    fn isqrt_u64(n: u64) -> u64 {
        if n < 2 {
            return n;
        }
        let mut x = 1u64 << ((64 - n.leading_zeros()).div_ceil(2));
        loop {
            let y = x.midpoint(n / x);
            if y >= x {
                return x;
            }
            x = y;
        }
    }

    fn extract_symbol_llrs(
        &self,
        sf: CssDeepSf,
        pk_bin: usize,
        avg_other_pwr: u64,
        out_llrs: &mut [i8],
    ) {
        let m = sf.chips();
        let bps = sf.bits_per_sym();
        let mask = (1u16 << bps) - 1;
        let pk_bin = pk_bin & (m - 1);
        let pk_bits = gray_decode16(pk_bin as u16);
        let pk_mag = Self::robertson_mag(self.fft_buf[pk_bin]);
        let mut same_max = [pk_mag; 10];
        let mut opp_max = [0i32; 10];

        // Since `pk_bin` is the global FFT peak, one side of every bit's Max-Log-MAP
        // pair is already `pk_mag`; we only need `opp_max[bit]` over bins whose Gray bit
        // differs from `pk_bits`. Pre-seeding 32 coprime-strided bins starting at the
        // exact Gray complement lifts `min_bound` into the upper noise tail before the
        // full scan so the exact `|re|,|im| <= 23/32 * min_bound` guard skips ~90%+ of
        // bins without computing `robertson_mag` or Gray decoding.
        let opp_bits = pk_bits ^ mask;
        let mut sk = usize::from(opp_bits ^ (opp_bits >> 1)) & (m - 1);
        for _ in 0..32usize {
            let mag = Self::robertson_mag(self.fft_buf[sk]);
            let diff_all = gray_decode16(sk as u16) ^ pk_bits;
            let mut diff = diff_all;
            while diff != 0 {
                let bit = diff.trailing_zeros() as usize;
                diff &= diff - 1;
                if mag > opp_max[bit] {
                    opp_max[bit] = mag;
                }
            }
            if mag > pk_mag {
                let mut same = (!diff_all) & mask;
                while same != 0 {
                    let bit = same.trailing_zeros() as usize;
                    same &= same - 1;
                    if mag > same_max[bit] {
                        same_max[bit] = mag;
                    }
                }
            }
            sk = (sk + 37) & (m - 1);
        }
        let mut min_bound = i32::MAX;
        for &v in opp_max.iter().take(bps) {
            if v < min_bound {
                min_bound = v;
            }
        }
        // `robertson_mag(re, im) <= (11/8) * max(|re|, |im|)`, and `(11/8) * (23/32) = 253/256 < 1`,
        // so any bin with both `|re| <= thresh_xy` and `|im| <= thresh_xy` is strictly below `min_bound`.
        let mut thresh_xy = ((min_bound as u32).saturating_mul(23)) >> 5;

        for (k, &c) in self.fft_buf.iter().enumerate().take(m) {
            let ax = c.re.unsigned_abs();
            let ay = c.im.unsigned_abs();
            if ax <= thresh_xy && ay <= thresh_xy {
                continue;
            }
            let (hi, lo) = if ax >= ay { (ax, ay) } else { (ay, ax) };
            let mag = (hi + ((lo * 3) >> 3)) as i32;
            if mag <= min_bound {
                continue;
            }
            let diff_all = gray_decode16(k as u16) ^ pk_bits;
            let mut diff = diff_all;
            let mut updated = false;
            while diff != 0 {
                let bit = diff.trailing_zeros() as usize;
                diff &= diff - 1;
                if mag > opp_max[bit] {
                    opp_max[bit] = mag;
                    updated = true;
                }
            }
            if mag > pk_mag {
                let mut same = (!diff_all) & mask;
                while same != 0 {
                    let bit = same.trailing_zeros() as usize;
                    same &= same - 1;
                    if mag > same_max[bit] {
                        same_max[bit] = mag;
                    }
                }
            }
            if updated {
                let mut new_min = i32::MAX;
                for &v in opp_max.iter().take(bps) {
                    if v < new_min {
                        new_min = v;
                    }
                }
                min_bound = new_min;
                thresh_xy = ((min_bound as u32).saturating_mul(23)) >> 5;
            }
        }

        // For Rayleigh noise `E[robertson_mag] ~= 0.9 * sqrt(E[|X|^2])`, computed once
        // from the `avg_other` power already accumulated by `dechirp_and_fft_peak_bfp`.
        let rms = Self::isqrt_u64(avg_other_pwr);
        let avg_mag = ((rms.saturating_mul(9) / 10).max(1)).min(i32::MAX as u64) as i32;
        for (b, slot) in out_llrs.iter_mut().enumerate().take(bps) {
            let bit = bps - 1 - b;
            let diff = if ((pk_bits >> bit) & 1) != 0 {
                same_max[bit] - opp_max[bit]
            } else {
                opp_max[bit] - same_max[bit]
            };
            let scaled = diff.saturating_mul(32) / avg_mag;
            *slot = scaled.clamp(-127, 127) as i8;
        }
    }

    /// Runs `K = 7 R1/2` soft Viterbi + PN9 de-whitening + CRC/CCM verification over
    /// `self.llrs[llr_off..llr_off + n_coded]`.
    fn try_viterbi_and_decode<A: DspAccel>(
        &mut self,
        accel: A,
        profile: CssDeepProfile,
        llr_off: usize,
        snr_acc_q4: i32,
    ) -> Option<(LinkFrame, RxMeta)> {
        let m = profile.sf.chips();
        let block_bytes = profile.block_bytes();
        let n_coded = profile.coded_bits();
        let n_syms = profile.payload_syms();
        if llr_off + n_coded > self.llrs.len() || block_bytes > MAX_DEEP_BLOCK_WIRE_BYTES + 1 {
            return None;
        }

        let dec_len = accel.viterbi_decode_soft(
            &self.llrs[llr_off..llr_off + n_coded],
            CodeRate::R1_2,
            block_bytes,
            &mut self.viterbi,
            &mut self.decoded_block[..block_bytes],
        )?;
        if dec_len != block_bytes {
            return None;
        }

        pn9_xor_seeded(profile.net_id, &mut self.decoded_block[..block_bytes]);
        let actual_wlen = usize::from(self.decoded_block[0]);
        self.diag.4 = self.decoded_block[0];
        if actual_wlen < BASE_HDR_LEN + CRC_LEN
            || actual_wlen > usize::from(profile.block_wire_bytes)
            || actual_wlen > MAX_WIRE_LEN
        {
            return None;
        }

        let frame = decode_frame_with(
            accel,
            &self.decoded_block[1..=actual_wlen],
            profile.key.as_ref(),
        )
        .ok()?;
        if frame.hdr.net_id != profile.net_id {
            return None;
        }

        let avg_snr_q4 = (snr_acc_q4 / (n_syms as i32)) as i16;
        let cfo_khz = ((self.cfo_q8 * 1_000) / ((m as i32) << 8)) as i16;
        Some((
            frame,
            RxMeta {
                snr_db_q4: avg_snr_q4,
                cfo_khz,
                ..RxMeta::default()
            },
        ))
    }

    /// Demodulates a single payload symbol slot (`slot = 0` is `shift - M`,
    /// `slot = 1..=n_syms` are nominal symbols `0..n_syms`, `slot = n_syms + 1` is `+M`)
    /// into `self.llrs` and returns the symbol's post-processing SNR in Q4 dB.
    fn demod_payload_slot<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssDeepSf,
        shift: usize,
        slot: usize,
    ) -> i32 {
        let m = sf.chips();
        let bps = sf.bits_per_sym();
        let sym_start = if slot == 0 {
            shift.wrapping_sub(m)
        } else {
            shift.wrapping_add((slot - 1) * m)
        };
        let use_cfo_ref = self.cfo_q8 != 0;
        let (pk, pwr, avg) = self.dechirp_fft_with_ref(accel, m, sym_start, use_cfo_ref, sf, true);
        let fft_snr_q4 = power_to_db_q4(pwr, 0) - power_to_db_q4(avg, 0);
        let mut sym_llrs = [0i8; 10];
        self.extract_symbol_llrs(sf, pk, avg, &mut sym_llrs[..bps]);
        let base = slot * bps;
        for (b, &llr) in sym_llrs.iter().enumerate().take(bps) {
            let idx = base + b;
            if idx < self.llrs.len() {
                self.llrs[idx] = llr;
            }
        }
        i32::from(fft_snr_q4 - sf.proc_gain_q4())
    }

    fn step_search_preamble<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssDeepSf,
        cursor: usize,
        peak_thresh: u64,
    ) {
        let m = sf.chips();
        let win_start = cursor.wrapping_sub(m);
        let (pk, pwr, avg) = self.dechirp_fft(accel, sf, win_start, true, 0);
        if pwr >= avg.saturating_mul(peak_thresh) {
            let diff = signed_mod((pk as i32) - (self.last_up_pk as i32), m as i32).abs();
            if self.up_streak > 0 && diff <= 1 {
                self.up_streak += 1;
                if self.up_streak >= 2 {
                    self.diag.0 = self.diag.0.wrapping_add(1);
                    self.rx_phase = DeepRxPhase::WaitSfd {
                        up_pk: pk,
                        wait_syms: 0,
                    };
                }
            } else {
                self.last_up_pk = pk;
                self.up_streak = 1;
            }
        } else {
            self.up_streak = 0;
        }
    }

    fn step_wait_sfd<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssDeepSf,
        cursor: usize,
        sfd_thresh: u64,
        up_pk: usize,
        wait_syms: u8,
    ) {
        let m = sf.chips();
        let win_start = cursor.wrapping_sub(m);
        let (dn_pk, dn_pwr, dn_avg) = self.dechirp_fft(accel, sf, win_start, false, 0);
        if dn_pwr >= dn_avg.saturating_mul(sfd_thresh) {
            self.rx_phase = DeepRxPhase::TrackSfd {
                up_pk,
                first_dn_win: win_start,
                best_dn_pk: dn_pk,
                best_dn_pwr: dn_pwr,
                hits: 1,
                probe_step: 1,
                w0: win_start,
            };
        } else if wait_syms >= 16 {
            self.reset_sync();
        } else {
            self.rx_phase = DeepRxPhase::WaitSfd {
                up_pk,
                wait_syms: wait_syms + 1,
            };
        }
    }

    fn step_track_sfd<A: DspAccel>(&mut self, accel: A, sf: CssDeepSf, sfd_thresh: u64) {
        let DeepRxPhase::TrackSfd {
            up_pk,
            mut first_dn_win,
            mut best_dn_pk,
            mut best_dn_pwr,
            mut hits,
            probe_step,
            w0,
        } = self.rx_phase
        else {
            return;
        };
        let m = sf.chips();
        let mi = m as i32;
        let win_start = match probe_step {
            1 => w0.wrapping_sub(m),
            2 => w0.wrapping_add(m),
            _ => w0.wrapping_add(2 * m),
        };
        let (dn_pk, dn_pwr, dn_avg) = self.dechirp_fft(accel, sf, win_start, false, 0);
        if dn_pwr >= dn_avg.saturating_mul(sfd_thresh) {
            if probe_step == 1 {
                first_dn_win = win_start;
            }
            if dn_pwr > best_dn_pwr {
                best_dn_pwr = dn_pwr;
                best_dn_pk = dn_pk;
            }
            hits += 1;
        }
        if probe_step < 3 {
            self.rx_phase = DeepRxPhase::TrackSfd {
                up_pk,
                first_dn_win,
                best_dn_pk,
                best_dn_pwr,
                hits,
                probe_step: probe_step + 1,
                w0,
            };
            return;
        }
        if hits < 2 {
            self.reset_sync();
            return;
        }
        let sum = signed_mod((up_pk as i32) + (best_dn_pk as i32), mi);
        let cfo_coarse = (sum + if sum >= 0 { 1 } else { -1 }) / 2;
        if cfo_coarse.abs() > (mi / 4).min(28) {
            self.reset_sync();
            return;
        }
        let tau = ((best_dn_pk as i32) - cfo_coarse).rem_euclid(mi);
        let offset = if hits >= 4 { tau } else { signed_mod(tau, mi) };
        let shift = first_dn_win
            .wrapping_add(SFD_SYMS * m)
            .wrapping_add(offset as usize);
        self.diag.1 = self.diag.1.wrapping_add(1);
        self.rx_phase = DeepRxPhase::MeasureCfo { shift, step: 0 };
    }

    /// Accumulates one mean-normalized preamble FFT magnitude spectrum into `self.acc_mag`
    /// using a single reciprocal multiply-shift instead of `M` 64-bit divisions.
    fn acc_normalized_fft_mag(&mut self, m: usize) {
        let mut sum_m = 0u64;
        for c in self.fft_buf.iter().take(m) {
            let ax = c.re.unsigned_abs();
            let ay = c.im.unsigned_abs();
            let (hi, lo) = if ax >= ay { (ax, ay) } else { (ay, ax) };
            sum_m += u64::from(hi + ((lo * 3) >> 3));
        }
        let avg_m = (sum_m >> m.trailing_zeros()).max(1);
        let inv_q20 = ((256u64 << 20) / avg_m).clamp(1, u64::from(u32::MAX)) as u32;
        for (c, acc) in self.fft_buf.iter().zip(self.acc_mag.iter_mut()).take(m) {
            let ax = c.re.unsigned_abs();
            let ay = c.im.unsigned_abs();
            let (hi, lo) = if ax >= ay { (ax, ay) } else { (ay, ax) };
            let mag = hi + ((lo * 3) >> 3);
            let norm = ((u64::from(mag) * u64::from(inv_q20)) >> 20).min(65_535) as u32;
            *acc = acc.saturating_add(norm);
        }
    }

    /// Incrementally refines symbol boundary and averages 3 normalized preamble FFT magnitude
    /// spectra (1 FFT per step to bound per-batch Core 1 latency) to estimate integer + sub-bin
    /// CFO via a noise-floor-canceling parabolic estimator.
    fn step_measure_cfo<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssDeepSf,
        mut shift: usize,
        step: u8,
    ) {
        let m = sf.chips();
        let mi = m as i32;
        match step {
            0 => {
                self.acc_mag[..m].fill(0);
                let check_mul: u64 = if m <= 64 { 7 } else { 8 };
                let (_, u_pwr, u_avg) =
                    self.dechirp_fft(accel, sf, shift.wrapping_sub((SFD_SYMS + 1) * m), true, 0);
                if u_pwr < u_avg.saturating_mul(check_mul) {
                    shift = shift.wrapping_sub(m);
                    self.rx_phase = DeepRxPhase::MeasureCfo { shift, step: 1 };
                } else {
                    self.acc_normalized_fft_mag(m);
                    self.rx_phase = DeepRxPhase::MeasureCfo { shift, step: 2 };
                }
            }
            1 => {
                let _ =
                    self.dechirp_fft(accel, sf, shift.wrapping_sub((SFD_SYMS + 1) * m), true, 0);
                self.acc_normalized_fft_mag(m);
                self.rx_phase = DeepRxPhase::MeasureCfo { shift, step: 2 };
            }
            2 => {
                let _ =
                    self.dechirp_fft(accel, sf, shift.wrapping_sub((SFD_SYMS + 2) * m), true, 0);
                self.acc_normalized_fft_mag(m);
                self.rx_phase = DeepRxPhase::MeasureCfo { shift, step: 3 };
            }
            3 => {
                let _ =
                    self.dechirp_fft(accel, sf, shift.wrapping_sub((SFD_SYMS + 3) * m), true, 0);
                self.acc_normalized_fft_mag(m);
                let mut pk = 0usize;
                let mut best_m = 0u32;
                for (k, &v) in self.acc_mag[..m].iter().enumerate() {
                    if v > best_m {
                        best_m = v;
                        pk = k;
                    }
                }
                let a = i64::from(self.acc_mag[(pk + m - 1) & (m - 1)]);
                let b = i64::from(self.acc_mag[pk]);
                let c = i64::from(self.acc_mag[(pk + 1) & (m - 1)]);
                let den = 2 * (2 * b - a - c);
                let frac = if den <= 0 {
                    0
                } else {
                    (((c - a) * 256) / den).clamp(-128, 128) as i32
                };
                self.cfo_q8 = (signed_mod(pk as i32, mi) << 8) + frac;
                if self.cfo_q8 != 0 {
                    // Build `cfo_ref` on its own paced step so `step 3` stays bounded to 1 FFT.
                    self.rx_phase = DeepRxPhase::MeasureCfo { shift, step: 4 };
                } else {
                    self.rx_phase = DeepRxPhase::DecodePayload {
                        shift,
                        slot: 0,
                        snr_acc_q4: 0,
                    };
                }
            }
            _ => {
                for (k, slot) in self.cfo_ref.iter_mut().enumerate().take(m) {
                    let (cr, ci) = ref_chirp_q15(sf, k, true, self.cfo_q8);
                    *slot = Sample::new(cr as i16, ci as i16);
                }
                self.rx_phase = DeepRxPhase::DecodePayload {
                    shift,
                    slot: 0,
                    snr_acc_q4: 0,
                };
            }
        }
    }
}

impl<const RING_CHIPS: usize, const MAX_VITERBI_BITS: usize> Default
    for CssDeepState<RING_CHIPS, MAX_VITERBI_BITS>
{
    fn default() -> Self {
        Self::new()
    }
}

/// Zero-sized sub-noise `CSS SF8/SF9/SF10 + K = 7 R1/2` soft-decision Viterbi modem.
#[derive(Clone, Copy, Debug, Default)]
pub struct CssDeepModem<
    const RING_CHIPS: usize = DEFAULT_CSS_DEEP_RING_CHIPS,
    const MAX_VITERBI_BITS: usize = DEFAULT_CSS_DEEP_VITERBI_BITS,
>;

impl<const RING_CHIPS: usize, const MAX_VITERBI_BITS: usize>
    CssDeepModem<RING_CHIPS, MAX_VITERBI_BITS>
{
    /// Feeds pre-decimated packed chips (`2` `(i8, i8)` chips per `u32`, produced by
    /// [`crate::css_deep::CssChipDecimator::decimate_to_packed`]) into the CSS state machine.
    pub fn push_packed_chips(
        self,
        profile: CssDeepProfile,
        packed: &[u32],
        state: &mut CssDeepState<RING_CHIPS, MAX_VITERBI_BITS>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        self.push_packed_chips_with(ScalarDsp, profile, packed, state, on_frame)
    }

    /// Hardware-accelerated variant of [`Self::push_packed_chips`] using `accel`.
    pub fn push_packed_chips_with<A: DspAccel>(
        self,
        accel: A,
        profile: CssDeepProfile,
        packed: &[u32],
        state: &mut CssDeepState<RING_CHIPS, MAX_VITERBI_BITS>,
        on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        if packed.is_empty() {
            return 0;
        }
        let mut chip_wr = state.chip_wr;
        let mut ridx = CssDeepState::<RING_CHIPS, MAX_VITERBI_BITS>::ring_idx(chip_wr);
        for &w in packed {
            let [i0, q0, i1, q1] = w.to_le_bytes();
            state.chips[ridx] = (i0 as i8, q0 as i8);
            ridx += 1;
            if ridx == RING_CHIPS {
                ridx = 0;
            }
            state.chips[ridx] = (i1 as i8, q1 as i8);
            ridx += 1;
            if ridx == RING_CHIPS {
                ridx = 0;
            }
            chip_wr = chip_wr.wrapping_add(2);
        }
        state.chip_wr = chip_wr;
        Self::advance_chips(accel, profile, packed.len() * 2, state, on_frame)
    }

    #[allow(clippy::too_many_lines)]
    fn advance_chips<A: DspAccel>(
        accel: A,
        profile: CssDeepProfile,
        new_chips: usize,
        state: &mut CssDeepState<RING_CHIPS, MAX_VITERBI_BITS>,
        mut on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        if new_chips == 0 {
            return 0;
        }
        let m = profile.sf.chips();
        let peak_thresh: u64 = match profile.sf {
            CssDeepSf::Sf5 | CssDeepSf::Sf6 => 12,
            CssDeepSf::Sf7 | CssDeepSf::Sf8 => 13,
            CssDeepSf::Sf9 | CssDeepSf::Sf10 => 14,
        };
        let sfd_thresh = peak_thresh.saturating_sub(1);
        let mut decoded = 0usize;

        let end_wr = state.chip_wr;
        let mut cursor = end_wr.wrapping_sub(new_chips);
        let mut rem_chips = new_chips;

        let pre_stride = m * profile.pacing.preamble_stride_sf8.max(1);
        let sfd_stride = m * profile.pacing.sfd_stride_syms.max(1);
        let hdr_pace = m * profile.pacing.header_pace_syms.max(1);
        let bps = profile.sf.bits_per_sym();
        let n_syms = profile.payload_syms();

        while rem_chips > 0 {
            // Pace every phase cleanly by its physical chip stride (`DecodePayload` runs at
            // 1 symbol FFT per `M` incoming chips = <= 100% real-time rate even while catching
            // up behind `MeasureCfo`, preventing Core 1 SPSC queue overflow).
            let step_need = match state.rx_phase {
                DeepRxPhase::SearchPreamble => pre_stride,
                DeepRxPhase::WaitSfd { .. } | DeepRxPhase::TrackSfd { .. } => sfd_stride,
                DeepRxPhase::MeasureCfo { .. } => hdr_pace,
                // 7/8 of `M` catches up the ~5-symbol `MeasureCfo` lag before block end
                // while keeping Core 1 strictly below real-time load; Viterbi-only steps
                // (~200 us, no FFT) pace at `M / 2` so retries finish within the tail.
                DeepRxPhase::DecodePayload { slot, .. }
                    if slot == n_syms + 1 || slot == n_syms + 2 || slot > n_syms + 3 =>
                {
                    m >> 1
                }
                DeepRxPhase::DecodePayload { .. } => m - (m >> 3),
            };
            let need = step_need.saturating_sub(state.chips_since_step);
            if rem_chips < need {
                state.chips_since_step += rem_chips;
                break;
            }
            cursor = cursor.wrapping_add(need);
            rem_chips -= need;
            state.chips_since_step = 0;

            match state.rx_phase {
                DeepRxPhase::SearchPreamble => {
                    state.step_search_preamble(accel, profile.sf, cursor, peak_thresh);
                }
                DeepRxPhase::WaitSfd { up_pk, wait_syms } => {
                    state.step_wait_sfd(accel, profile.sf, cursor, sfd_thresh, up_pk, wait_syms);
                }
                DeepRxPhase::TrackSfd { .. } => {
                    state.step_track_sfd(accel, profile.sf, sfd_thresh);
                }
                DeepRxPhase::MeasureCfo { shift, step } => {
                    state.step_measure_cfo(accel, profile.sf, shift, step);
                }
                DeepRxPhase::DecodePayload {
                    shift,
                    slot,
                    mut snr_acc_q4,
                } => {
                    if slot <= n_syms {
                        let sym_end = if slot == 0 {
                            shift
                        } else {
                            shift.wrapping_add(slot * m)
                        };
                        // Wait if chips for this symbol haven't arrived yet.
                        if (end_wr.wrapping_sub(sym_end) as isize) < 0 {
                            continue;
                        }
                        let sym_snr = state.demod_payload_slot(accel, profile.sf, shift, slot);
                        if slot >= 1 {
                            snr_acc_q4 += sym_snr;
                        }
                        state.rx_phase = DeepRxPhase::DecodePayload {
                            shift,
                            slot: slot + 1,
                            snr_acc_q4,
                        };
                    } else if slot == n_syms + 1 {
                        state.diag.2 = state.diag.2.wrapping_add(1);
                        state.diag.3 = state.cfo_q8;
                        if let Some((frame, meta)) =
                            state.try_viterbi_and_decode(accel, profile, bps, snr_acc_q4)
                        {
                            on_frame(&frame, meta);
                            decoded += 1;
                            state.reset_sync();
                        } else {
                            state.rx_phase = DeepRxPhase::DecodePayload {
                                shift,
                                slot: slot + 1,
                                snr_acc_q4,
                            };
                        }
                    } else if slot == n_syms + 2 {
                        if let Some((frame, meta)) =
                            state.try_viterbi_and_decode(accel, profile, 0, snr_acc_q4)
                        {
                            on_frame(&frame, meta);
                            decoded += 1;
                            state.reset_sync();
                        } else {
                            state.rx_phase = DeepRxPhase::DecodePayload {
                                shift,
                                slot: slot + 1,
                                snr_acc_q4,
                            };
                        }
                    } else if slot == n_syms + 3 {
                        let sym_end = shift.wrapping_add((n_syms + 1) * m);
                        if (end_wr.wrapping_sub(sym_end) as isize) < 0 {
                            continue;
                        }
                        let _ = state.demod_payload_slot(accel, profile.sf, shift, n_syms + 1);
                        state.rx_phase = DeepRxPhase::DecodePayload {
                            shift,
                            slot: slot + 1,
                            snr_acc_q4,
                        };
                    } else {
                        if let Some((frame, meta)) =
                            state.try_viterbi_and_decode(accel, profile, 2 * bps, snr_acc_q4)
                        {
                            on_frame(&frame, meta);
                            decoded += 1;
                        }
                        state.reset_sync();
                    }
                }
            }
        }

        decoded
    }
}

impl<const RING_CHIPS: usize, const MAX_VITERBI_BITS: usize> StreamingRxModem
    for CssDeepModem<RING_CHIPS, MAX_VITERBI_BITS>
{
    type Profile = CssDeepProfile;
    type State = CssDeepState<RING_CHIPS, MAX_VITERBI_BITS>;
    type Frame = LinkFrame;

    #[inline]
    fn reset(&self, state: &mut Self::State) {
        state.decim.reset_alignment();
        state.chips_since_step = 0;
        state.reset_sync();
    }

    #[inline]
    fn push_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        state: &mut Self::State,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        let new_chips = state.decimate_into_ring(words);
        Self::advance_chips(ScalarDsp, profile, new_chips, state, on_frame)
    }
}
