//! `ESP32-S3` 128-bit PIE SIMD + IRAM + Hardware AES-128 backend implementing
//! [`sdr_core::DspAccel`].
//!
//! Strictly isolated inside Layer-2 `hal` (`#![allow(unsafe_code)]`) so all portable
//! `crates/*` remain `#![forbid(unsafe_code)]`.

mod aes;
mod fft;
mod modem;
mod ofdm;
mod scan;
mod tables;
mod viterbi;

use sdr_core::{CodeRate, Complex32, DspAccel, Sample, ViterbiScratch};

pub use aes::init_hw_aes;
pub use scan::{fft256_power_dual_core_512, harvest_dual_fft256_acc, run_dual_fft256_worker_loop};
pub use viterbi::{viterbi_decode_soft_pie_i8, viterbi_decode_soft_pie_s16};

/// Zero-sized `ESP32-S3` 128-bit PIE SIMD + IRAM + HW AES-128 DSP backend.
#[derive(Clone, Copy, Debug, Default)]
pub struct Esp32S3Pie;

impl DspAccel for Esp32S3Pie {
    /// Signals to `sdr-link` that AES-128-CCM can dispatch directly to hardware AES
    /// without software key expansion (allowing LTO to drop software `aes::Aes128`).
    const HAS_HW_AES: bool = true;

    #[inline]
    fn fft_bfp(self, buf: &mut [Complex32]) -> u8 {
        fft::fft_dispatch(buf, false)
    }

    #[inline]
    fn ifft_bfp_unscaled(self, buf: &mut [Complex32]) -> u8 {
        fft::fft_dispatch(buf, true)
    }

    #[inline]
    fn viterbi_decode_soft(
        self,
        llrs: &[i8],
        rate: CodeRate,
        data_bytes: usize,
        scratch: &mut ViterbiScratch,
        out_bytes: &mut [u8],
    ) -> Option<usize> {
        viterbi::viterbi_decode_soft_pie_i8(llrs, rate, data_bytes, scratch, out_bytes)
    }

    #[inline]
    fn aes128_encrypt_block_opt(self, key: &[u8; 16], block: &mut [u8; 16]) -> bool {
        aes::aes128_encrypt_block_hw(key, block)
    }

    #[inline]
    fn chase_combine_llrs_i8(self, acc: &mut [i8], incoming: &[i8]) {
        viterbi::chase_combine_llrs_pie(acc, incoming);
    }

    #[inline]
    fn dechirp_and_fft_peak_bfp(
        self,
        chips: &[Sample],
        ref_chirp_q15: &[Sample],
        buf: &mut [Complex32],
    ) -> (u8, usize, u64, u64) {
        fft::dechirp_fft_peak_dispatch(chips, ref_chirp_q15, buf)
    }

    #[inline]
    fn ofdm_derotate_and_fft64(
        self,
        words: &[u32],
        start: usize,
        phase_ref: usize,
        cfo_step: i32,
        dc_i: i32,
        dc_q: i32,
        out: &mut [Complex32; 64],
    ) -> u8 {
        ofdm::ofdm_derotate_fft64_iram(words, start, phase_ref, cfo_step, dc_i, dc_q, out)
    }

    #[inline]
    fn ofdm_equalize_48(
        self,
        fft_sym: &[Complex32; 64],
        w: &[Complex32; 64],
        shift: i32,
        cpe: i32,
        slope_per_k: i32,
        eq_data: &mut [Complex32; 48],
    ) {
        ofdm::ofdm_equalize_48_pie(fft_sym, w, shift, cpe, slope_per_k, eq_data);
    }

    #[inline]
    fn ddc_shift_lpf4_iq10(
        self,
        words: &[u32],
        nco_step: i32,
        phase: &mut u32,
        lpf_state: &mut [(i16, i16); 3],
        out_iq10: &mut [u32],
    ) -> usize {
        modem::ddc_shift_lpf4_iram(words, nco_step, phase, lpf_state, out_iq10)
    }

    #[inline]
    fn fm_demod_quad_iq10(self, words: &[u32], decim: usize, fm_out: &mut [i16]) -> usize {
        modem::fm_demod_quad_iq10_iram(words, decim, fm_out)
    }

    #[inline]
    fn fm_demod_quad_lpf3_iq10(self, words: &[u32], decim: usize, fm_out: &mut [i16]) -> usize {
        modem::fm_demod_quad_lpf3_iq10_iram(words, decim, fm_out)
    }

    #[inline]
    fn fm_threshold_q12(self, fm: &[i16]) -> i16 {
        modem::fm_threshold_q12_iram(fm)
    }

    #[inline]
    fn modulate_2fsk_bytes_dac_iq10(
        self,
        bytes: &[u8],
        sps: usize,
        dphi: u32,
        amp: i16,
        out: &mut [u32],
    ) -> usize {
        modem::modulate_2fsk_bytes_dac_iq10_iram(bytes, sps, dphi, amp, out)
    }

    #[inline]
    fn ofdm_encode_interleave(
        self,
        wire_frame: &[u8],
        net_id: u16,
        rate: CodeRate,
        n_coded: usize,
        stride: usize,
        inter_bits: &mut [u8],
    ) {
        ofdm::ofdm_encode_interleave(wire_frame, net_id, rate, n_coded, stride, inter_bits);
    }

    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_tx_data_sym_dac_iq10(
        self,
        inter_bits: &[u8],
        bit_base: usize,
        mod_code: u8,
        amp: i16,
        prev: Sample,
        out: &mut [u32],
    ) -> Sample {
        ofdm::ofdm_tx_data_sym_dac_iq10_iram(inter_bits, bit_base, mod_code, amp, prev, out)
    }

    #[inline]
    fn ofdm_estimate_pilots_phase(
        self,
        fft_sym: &[Complex32; 64],
        w: &[Complex32; 64],
        w_shift: u8,
        exp_y: u8,
        exp_ltf: u8,
    ) -> (i32, i32, i32) {
        ofdm::ofdm_estimate_pilots_phase_iram(fft_sym, w, w_shift, exp_y, exp_ltf)
    }

    #[inline]
    fn ofdm_render_sym_8m(self, buf: &[Complex32; 64], exp: u8, amp: i16, out: &mut [Sample; 80]) {
        ofdm::ofdm_render_sym_8m(buf, exp, amp, out);
    }

    #[inline]
    fn ofdm_sync_iq10(
        self,
        words: &[u32],
        ltf_time_ref: &[(i16, i16); 64],
    ) -> Option<(i32, i32, i32, usize, usize)> {
        ofdm::ofdm_sync_iq10_iram(words, ltf_time_ref)
    }

    #[inline]
    fn ofdm_ltf_avg_iq10(
        self,
        words: &[u32],
        ltf0_start: usize,
        cfo_coarse: i32,
        dc_i: i32,
        dc_q: i32,
        avg_out: &mut [Complex32; 64],
    ) -> i32 {
        ofdm::ofdm_ltf_avg_iq10_iram(words, ltf0_start, cfo_coarse, dc_i, dc_q, avg_out)
    }

    #[inline]
    fn ofdm_interp5x_dac_iq10(self, prev: Sample, sym: &[Sample; 80], out: &mut [u32]) {
        ofdm::ofdm_interp5x_dac_iq10_iram(prev, sym, out);
    }

    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_eq_and_demap_symbol(
        self,
        fft_sym: &[Complex32; 64],
        w: &[Complex32; 64],
        csi_q8: &[i32; 48],
        shift: i32,
        cpe: i32,
        slope_per_k: i32,
        mod_code: u8,
        inv_stride: usize,
        n_coded: usize,
        deint_idx: &mut usize,
        llrs_flat: &mut [i8],
    ) {
        ofdm::ofdm_eq_and_demap_symbol_iram(
            fft_sym,
            w,
            csi_q8,
            shift,
            cpe,
            slope_per_k,
            mod_code,
            inv_stride,
            n_coded,
            deint_idx,
            llrs_flat,
        );
    }

    #[inline]
    fn msk4m_find_sync(
        self,
        fm: &[i16],
        ph: usize,
        start_bit: usize,
        max_bits: usize,
        thr4: i32,
        sync: u32,
    ) -> Option<(usize, u8)> {
        modem::msk4m_find_sync_iram(fm, ph, start_bit, max_bits, thr4, sync)
    }

    #[inline]
    fn msk4m_slice_bytes(
        self,
        fm: &[i16],
        start_idx: usize,
        thr4: i32,
        inv_mask: u8,
        out: &mut [u8],
    ) {
        modem::msk4m_slice_bytes_iram(fm, start_idx, thr4, inv_mask, out);
    }

    #[inline]
    fn fft256_power_iq10_block(
        self,
        words_256: &[u32; 256],
        _fft_buf: &mut [Complex32; 256],
        bin_acc: &mut [u64; 256],
    ) {
        scan::fft256_power_iq10_pie(words_256, bin_acc);
    }

    #[inline]
    fn correlate_fft256_iq10(
        self,
        words_256: &[u32; 256],
        dc_i: i32,
        dc_q: i32,
        conj_fft_q15: &[Sample; 256],
        cir_out: &mut [Complex32; 256],
    ) -> (u8, usize, u64, u64) {
        fft::correlate_fft256_iq10_pie(words_256, dc_i, dc_q, conj_fft_q15, cir_out)
    }
}
