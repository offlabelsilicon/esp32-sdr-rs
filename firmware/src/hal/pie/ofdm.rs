//! IRAM + 128-bit PIE SIMD OFDM symbol derotation + 64-pt FFT, 48-subcarrier ZF
//! equalization, and fused Max-Log-MAP soft-LLR demapping + deinterleaving.

use core::mem::MaybeUninit;

use sdr_core::{Complex32, DspAccel, OFDM_DATA_CARRIERS_64};

use super::fft::{BFP_LIMIT, ifft64_bfp_pie, run_fft_stages_pie};
use super::tables::{
    Align16, BITREV_BYTES_64, FFT_TWIDDLES_256_DRAM, SIN256_DRAM, pie_cmul_vec_s16,
    pie_ofdm_unpack_derotate_bitrev_64_s16, pie_rshift_s16, pie_s16_unpack_c32,
};

/// Fused IRAM ASM OFDM `2x`-boxcar + CFO derotation + bit-reversal straight into `[i16; 128]`
/// followed by a direct 64-pt 128-bit PIE FFT.
///
/// Validates `(start << 1) + 128 <= words.len()` before indexing so safe callers can never
/// trigger out-of-bounds memory access.
#[allow(clippy::too_many_arguments)]
#[esp_hal::ram]
pub(crate) fn ofdm_derotate_fft64_iram(
    words: &[u32],
    start: usize,
    phase_ref: usize,
    cfo_step: i32,
    dc_i: i32,
    dc_q: i32,
    out: &mut [Complex32; 64],
) -> u8 {
    let Some(word_off) = start.checked_shl(1) else {
        out.fill(Complex32::ZERO);
        return 0;
    };
    if word_off.saturating_add(128) > words.len() {
        out.fill(Complex32::ZERO);
        return 0;
    }

    let phase_init = ((start as i64 - phase_ref as i64) * i64::from(cfo_step)) as u32;
    let params: [i32; 4] = [
        phase_init.wrapping_add(0x0080_0000) as i32,
        cfo_step,
        dc_i,
        dc_q,
    ];
    let mut work = Align16(MaybeUninit::<[i16; 128]>::uninit());
    let work_ptr = work.0.as_mut_ptr().cast::<i16>();

    // SAFETY: `word_off + 128 <= words.len()` was verified above; `work_ptr` is 16-byte
    // aligned for 64 complex `i16` pairs; `BITREV_BYTES_64` and `SIN256_DRAM` are static tables.
    let peak = unsafe {
        pie_ofdm_unpack_derotate_bitrev_64_s16(
            words.as_ptr().add(word_off),
            work_ptr,
            BITREV_BYTES_64.as_ptr(),
            SIN256_DRAM.as_ptr(),
            params.as_ptr(),
        )
    };
    if peak == 0 {
        out.fill(Complex32::ZERO);
        return 0;
    }

    let mut stage_shifts = 0u8;
    if peak > BFP_LIMIT {
        let (scale, sh) = if peak > BFP_LIMIT * 2 {
            (8_192u32, 2u8)
        } else {
            (16_384u32, 1u8)
        };
        // SAFETY: `work_ptr` is 16-byte aligned and initialized for 64 complex `i16`s.
        unsafe { pie_rshift_s16(work_ptr, 64, scale) };
        stage_shifts = stage_shifts.saturating_add(sh);
    }

    // SAFETY: `work_ptr` is initialized for 64 complex `i16`s and `FFT_TWIDDLES_256_DRAM` covers `64`.
    stage_shifts = stage_shifts.saturating_add(unsafe {
        run_fft_stages_pie(work_ptr, 64, FFT_TWIDDLES_256_DRAM.0.as_ptr())
    });

    // SAFETY: `work_ptr` and `out` both hold 64 complex elements (`Complex32` is `#[repr(C)]`).
    unsafe {
        pie_s16_unpack_c32(work_ptr, out.as_mut_ptr().cast::<i32>(), 64, 0, 0);
    }
    stage_shifts
}

/// IRAM + 128-bit PIE SIMD (`pie_cmul_vec_s16`) 48-subcarrier OFDM ZF equalizer +
/// CPE/slope phase derotator using 1-cycle DRAM `SIN256_DRAM` lookup.
#[allow(clippy::too_many_arguments)]
#[esp_hal::ram]
fn ofdm_equalize_48_raw_pie(
    fft_sym: &[Complex32; 64],
    w: &[Complex32; 64],
    shift: i32,
    cpe: i32,
    slope_per_k: i32,
    out_48: &mut Align16<[i16; 96]>,
) -> bool {
    if !(0..=15).contains(&shift) {
        return false;
    }
    let mut y_48 = Align16([0i16; 96]);
    let mut w_48 = Align16([0i16; 96]);
    let mut e_48 = Align16([0i16; 96]);
    let mut rot_48 = Align16([0i16; 96]);

    for (idx, &(k, bin_u8)) in OFDM_DATA_CARRIERS_64.iter().enumerate() {
        let bin = usize::from(bin_u8);
        let off = idx << 1;
        let y = fft_sym[bin];
        let wb = w[bin];
        y_48.0[off] = y.re.clamp(-32_767, 32_767) as i16;
        y_48.0[off + 1] = y.im.clamp(-32_767, 32_767) as i16;
        w_48.0[off] = wb.re.clamp(-32_767, 32_767) as i16;
        w_48.0[off + 1] = wb.im.clamp(-32_767, 32_767) as i16;

        let corr = (cpe.wrapping_add(slope_per_k.wrapping_mul(i32::from(k))) as u32)
            .wrapping_add(0x0080_0000);
        let s_idx = (corr >> 24) as usize;
        let sn = SIN256_DRAM[s_idx];
        let c = SIN256_DRAM[(s_idx + 64) & 255];
        rot_48.0[off] = c;
        rot_48.0[off + 1] = sn.saturating_neg();
    }

    // SAFETY: All four buffers are 16-byte aligned `[i16; 96]` = 12 vectors of 4 complex `i16`s.
    unsafe {
        pie_cmul_vec_s16(
            y_48.0.as_ptr(),
            w_48.0.as_ptr(),
            e_48.0.as_mut_ptr(),
            12,
            shift as u32,
        );
        pie_cmul_vec_s16(
            e_48.0.as_ptr(),
            rot_48.0.as_ptr(),
            out_48.0.as_mut_ptr(),
            12,
            15,
        );
    }
    true
}

#[allow(clippy::too_many_arguments)]
#[esp_hal::ram]
pub(crate) fn ofdm_equalize_48_pie(
    fft_sym: &[Complex32; 64],
    w: &[Complex32; 64],
    shift: i32,
    cpe: i32,
    slope_per_k: i32,
    eq_data: &mut [Complex32; 48],
) {
    let mut out_48 = Align16([0i16; 96]);
    if ofdm_equalize_48_raw_pie(fft_sym, w, shift, cpe, slope_per_k, &mut out_48) {
        for (idx, slot) in eq_data.iter_mut().enumerate() {
            let off = idx << 1;
            *slot = Complex32::new(i32::from(out_48.0[off]), i32::from(out_48.0[off + 1]));
        }
    } else {
        sdr_core::ScalarDsp.ofdm_equalize_48(fft_sym, w, shift, cpe, slope_per_k, eq_data);
    }
}

/// Fused IRAM + PIE 48-carrier equalize + Max-Log-MAP soft-LLR demap + additive deinterleave.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
#[esp_hal::ram]
pub(crate) fn ofdm_eq_and_demap_symbol_iram(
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
    const QAM16_S: i32 = 1295;
    const QAM64_S: i32 = 632;

    let mut out_48 = Align16([0i16; 96]);
    if !ofdm_equalize_48_raw_pie(fft_sym, w, shift, cpe, slope_per_k, &mut out_48) {
        sdr_core::ScalarDsp.ofdm_eq_and_demap_symbol(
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
        return;
    }

    let mut idx = *deint_idx;
    let out_slice = &out_48.0;
    let mut push = |val: i8| {
        llrs_flat[idx] = val;
        idx += inv_stride;
        if idx >= n_coded {
            idx -= n_coded;
        }
    };
    match mod_code {
        0 => {
            for sc in 0..48 {
                let csi = csi_q8[sc];
                let re = i32::from(out_slice[sc << 1]);
                let im = i32::from(out_slice[(sc << 1) + 1]);
                push(((re * csi) >> 14).clamp(-127, 127) as i8);
                push(((im * csi) >> 14).clamp(-127, 127) as i8);
            }
        }
        1 => {
            for sc in 0..48 {
                let csi = csi_q8[sc];
                let re = i32::from(out_slice[sc << 1]);
                let im = i32::from(out_slice[(sc << 1) + 1]);
                for x in [re, im] {
                    let ax = x.abs();
                    let l0 = if ax <= 2 * QAM16_S {
                        x
                    } else if x >= 0 {
                        2 * x - 2 * QAM16_S
                    } else {
                        2 * x + 2 * QAM16_S
                    };
                    let l1 = 2 * QAM16_S - ax;
                    push(((l0 * csi) >> 13).clamp(-127, 127) as i8);
                    push(((l1 * csi) >> 13).clamp(-127, 127) as i8);
                }
            }
        }
        2 => {
            for sc in 0..48 {
                let csi = csi_q8[sc];
                let re = i32::from(out_slice[sc << 1]);
                let im = i32::from(out_slice[(sc << 1) + 1]);
                for x in [re, im] {
                    let ax = x.abs();
                    let sgn = if x >= 0 { 1 } else { -1 };
                    let l0 = if ax <= 2 * QAM64_S {
                        x
                    } else if ax <= 4 * QAM64_S {
                        sgn * (2 * ax - 2 * QAM64_S)
                    } else if ax <= 6 * QAM64_S {
                        sgn * (3 * ax - 6 * QAM64_S)
                    } else {
                        sgn * (4 * ax - 12 * QAM64_S)
                    };
                    let l1 = if ax <= 2 * QAM64_S {
                        2 * (3 * QAM64_S - ax)
                    } else if ax <= 6 * QAM64_S {
                        4 * QAM64_S - ax
                    } else {
                        2 * (5 * QAM64_S - ax)
                    };
                    let l2 = 2 * QAM64_S - (ax - 4 * QAM64_S).abs();
                    push(((l0 * csi) >> 12).clamp(-127, 127) as i8);
                    push(((l1 * csi) >> 12).clamp(-127, 127) as i8);
                    push(((l2 * csi) >> 12).clamp(-127, 127) as i8);
                }
            }
        }
        _ => {
            for sc in 0..48 {
                let csi = csi_q8[sc];
                let re = i32::from(out_slice[sc << 1]);
                push(((re * csi) >> 14).clamp(-127, 127) as i8);
            }
        }
    }
    *deint_idx = idx;
}

/// IRAM-resident `8.0 MS/s` OFDM cyclic-prefix + amplitude scaler (`64 -> 80` samples).
#[esp_hal::ram]
pub(crate) fn ofdm_render_sym_8m_iram(
    buf: &[Complex32; 64],
    exp: u8,
    amp: i16,
    out: &mut [sdr_core::Sample; 80],
) {
    let a = i32::from(amp);
    let sh = u32::from(exp).min(6);
    for (dst, &src) in out[..16].iter_mut().zip(&buf[48..]) {
        let re = ((((src.re << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        let im = ((((src.im << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        *dst = sdr_core::Sample::new(re, im);
    }
    for (dst, &src) in out[16..].iter_mut().zip(buf.iter()) {
        let re = ((((src.re << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        let im = ((((src.im << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        *dst = sdr_core::Sample::new(re, im);
    }
}

/// IRAM-resident 4x coherent LTF time-domain averaging using 1-cycle `SIN256_DRAM` lookups.
#[allow(clippy::too_many_arguments)]
#[esp_hal::ram]
pub(crate) fn ofdm_ltf_avg_iq10_iram(
    words: &[u32],
    ltf0_start: usize,
    cfo_total: i32,
    dc_i: i32,
    dc_q: i32,
    avg_out: &mut [Complex32; 64],
) {
    avg_out.fill(Complex32::ZERO);
    let end_word = (ltf0_start + 3 * 80 + 64) << 1;
    if end_word > words.len() {
        return;
    }
    let cfo_step_u = cfo_total as u32;
    for s in 0..4usize {
        let sym_start = ltf0_start + s * 80;
        let mut phase = ((s * 80) as i32)
            .wrapping_mul(cfo_total)
            .wrapping_add(0x0080_0000) as u32;
        for (n, slot) in avg_out.iter_mut().enumerate() {
            let w_idx = (sym_start + n) << 1;
            let w0 = words[w_idx];
            let w1 = words[w_idx + 1];
            let sr = (((w0 << 12) as i32) >> 22) + (((w1 << 12) as i32) >> 22) - dc_i;
            let si = (((w0 << 22) as i32) >> 22) + (((w1 << 22) as i32) >> 22) - dc_q;
            let idx = (phase >> 24) as usize;
            let sn = i32::from(SIN256_DRAM[idx]);
            let c = i32::from(SIN256_DRAM[(idx + 64) & 255]);
            slot.re += (sr * c + si * sn + 1_024) >> 11;
            slot.im += (si * c - sr * sn + 1_024) >> 11;
            phase = phase.wrapping_add(cfo_step_u);
        }
    }
}

/// IRAM-resident `5x` linear-interpolation OFDM TX symbol renderer emitting `400`
/// `40.0 MS/s` packed 10-bit Espressif DAC words (`(Q << 10) | I`) per `80`-sample symbol.
#[esp_hal::ram]
pub(crate) fn ofdm_interp5x_dac_iq10_iram(
    prev: sdr_core::Sample,
    sym: &[sdr_core::Sample; 80],
    out: &mut [u32],
) {
    #[inline]
    fn pack_dac(re: i32, im: i32) -> u32 {
        (((im as u32) & 0x3FF) << 10) | ((re as u32) & 0x3FF)
    }
    if out.len() < 400 {
        return;
    }
    let mut p_re = i32::from(prev.re);
    let mut p_im = i32::from(prev.im);
    let mut pos = 0usize;
    for &next_s in sym {
        let n_re = i32::from(next_s.re);
        let n_im = i32::from(next_s.im);
        let d_re = n_re - p_re;
        let d_im = n_im - p_im;
        // Exact incremental Q15 stepping: 1 multiply per component instead of 4.
        let s_re = d_re * 6_554;
        let s_im = d_im * 6_554;
        let mut a_re = s_re + 16_384;
        let mut a_im = s_im + 16_384;
        out[pos] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        a_re += s_re;
        a_im += s_im;
        out[pos + 1] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        a_re += s_re;
        a_im += s_im;
        out[pos + 2] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        a_re += s_re;
        a_im += s_im;
        out[pos + 3] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        out[pos + 4] = pack_dac(n_re, n_im);
        pos += 5;
        p_re = n_re;
        p_im = n_im;
    }
}

/// DRAM-resident 128-entry `K=7` `(G0=0o171, G1=0o133)` lookup table for zero-Flash-miss TX encoding.
#[unsafe(link_section = ".data")]
static CONV_K7_LUT_DRAM: [u8; 128] = {
    let mut lut = [0u8; 128];
    let mut s = 0usize;
    while s < 128 {
        let c0 = (((s as u8) & 0o171).count_ones() & 1) as u8;
        let c1 = (((s as u8) & 0o133).count_ones() & 1) as u8;
        lut[s] = (c0 << 1) | c1;
        s += 1;
    }
    lut
};

/// DRAM-resident 48-carrier FFT bin index table for zero-Flash-miss OFDM symbol mapping.
#[unsafe(link_section = ".data")]
static OFDM_DATA_BINS_DRAM: [u8; 48] = {
    let mut bins = [0u8; 48];
    let mut i = 0usize;
    while i < 48 {
        bins[i] = OFDM_DATA_CARRIERS_64[i].1;
        i += 1;
    }
    bins
};

/// DRAM-resident Q12 4-PAM & 8-PAM Gray-coded constellation tables.
#[unsafe(link_section = ".data")]
static PAM4_DRAM: [i16; 4] = [-3 * 1_295, -1_295, 3 * 1_295, 1_295];
#[unsafe(link_section = ".data")]
static PAM8_DRAM: [i16; 8] = [
    -7 * 632,
    -5 * 632,
    -632,
    -3 * 632,
    7 * 632,
    5 * 632,
    632,
    3 * 632,
];

/// DRAM-resident 16-iteration CORDIC `atan(2^-i)` table for zero-Flash-miss pilot phase tracking.
#[unsafe(link_section = ".data")]
static CORDIC_ATAN_DRAM: [i32; 16] = [
    536_870_912,
    316_933_406,
    167_458_907,
    85_004_756,
    42_667_331,
    21_354_465,
    10_679_838,
    5_340_245,
    2_670_163,
    1_335_087,
    667_544,
    333_772,
    166_886,
    83_443,
    41_722,
    20_861,
];

/// IRAM-resident PN9 whitening + `K=7` convolutional encoder + coprime bit-packed interleaver
/// (compact single-loop implementation, `< 400 B` IRAM).
#[esp_hal::ram]
pub(crate) fn ofdm_encode_interleave_iram(
    wire_frame: &[u8],
    net_id: u16,
    rate: sdr_core::CodeRate,
    n_coded: usize,
    stride: usize,
    inter_bits: &mut [u8],
) {
    let mut dst_pos = 0usize;
    let mut emit = |bit: u8, dst: &mut [u8]| {
        if bit != 0 {
            let bi = dst_pos >> 3;
            if bi < dst.len() {
                dst[bi] |= 1u8 << (dst_pos & 7);
            }
        }
        dst_pos += stride;
        if dst_pos >= n_coded {
            dst_pos -= n_coded;
        }
    };
    let mut lfsr: u16 = ((net_id ^ 0x01FF) & 0x01FF).max(1);
    let mut conv_reg = 0u8;
    if matches!(rate, sdr_core::CodeRate::R2_3) {
        // Unbranched R2/3 hot path (OFDM-64QAM): 2 info bits -> 3 coded bits (pattern 11 10).
        for &raw in wire_frame {
            let wb = raw ^ ((lfsr & 0xFF) as u8);
            let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
            let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
            lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
            let mut sh = 6u8;
            loop {
                conv_reg = ((conv_reg << 1) | ((wb >> (sh + 1)) & 1)) & 0x7F;
                let p0 = CONV_K7_LUT_DRAM[usize::from(conv_reg)];
                emit(p0 >> 1, inter_bits);
                emit(p0 & 1, inter_bits);
                conv_reg = ((conv_reg << 1) | ((wb >> sh) & 1)) & 0x7F;
                let p1 = CONV_K7_LUT_DRAM[usize::from(conv_reg)];
                emit(p1 >> 1, inter_bits);
                if sh == 0 {
                    break;
                }
                sh -= 2;
            }
        }
        for _ in 0..3 {
            conv_reg = (conv_reg << 1) & 0x7F;
            let p0 = CONV_K7_LUT_DRAM[usize::from(conv_reg)];
            emit(p0 >> 1, inter_bits);
            emit(p0 & 1, inter_bits);
            conv_reg = (conv_reg << 1) & 0x7F;
            let p1 = CONV_K7_LUT_DRAM[usize::from(conv_reg)];
            emit(p1 >> 1, inter_bits);
        }
    } else {
        let mut phase = 0u8;
        let total_steps = wire_frame.len() * 8 + 6;
        let mut wb = 0u8;
        for step in 0..total_steps {
            let in_bit = if step.is_multiple_of(8) && (step >> 3) < wire_frame.len() {
                let raw = wire_frame[step >> 3];
                wb = raw ^ ((lfsr & 0xFF) as u8);
                let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
                let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
                lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
                (wb >> 7) & 1
            } else if (step >> 3) < wire_frame.len() {
                (wb >> (7 - (step & 7))) & 1
            } else {
                0
            };
            conv_reg = ((conv_reg << 1) | in_bit) & 0x7F;
            let pair = CONV_K7_LUT_DRAM[usize::from(conv_reg)];
            if matches!(rate, sdr_core::CodeRate::R1_2) {
                emit(pair >> 1, inter_bits);
                emit(pair & 1, inter_bits);
            } else if phase == 0 {
                emit(pair >> 1, inter_bits);
                emit(pair & 1, inter_bits);
                phase = 1;
            } else if phase == 1 {
                emit(pair >> 1, inter_bits);
                phase = 2;
            } else {
                emit(pair & 1, inter_bits);
                phase = 0;
            }
        }
    }
    let raw_bits = rate.coded_len(wire_frame.len() * 8);
    for i in 0..n_coded.saturating_sub(raw_bits) {
        emit(((i ^ (i >> 2) ^ 1) & 1) as u8, inter_bits);
    }
}

/// Fused IRAM OFDM data symbol modulator (subcarrier map + PIE 64-pt IFFT + CP render + 5x DAC).
#[esp_hal::ram]
pub(crate) fn ofdm_tx_data_sym_dac_iq10_iram(
    inter_bits: &[u8],
    bit_base: usize,
    mod_code: u8,
    amp: i16,
    prev: sdr_core::Sample,
    out: &mut [u32],
) -> sdr_core::Sample {
    #[inline]
    fn bit(buf: &[u8], idx: usize) -> usize {
        usize::from((buf[idx >> 3] >> (idx & 7)) & 1)
    }
    let mut freq = [Complex32::ZERO; 64];
    match mod_code {
        0 => {
            for (sc, &bin_u8) in OFDM_DATA_BINS_DRAM.iter().enumerate() {
                let off = bit_base + (sc << 1);
                freq[usize::from(bin_u8)] = Complex32::new(
                    if bit(inter_bits, off) != 0 {
                        2_896
                    } else {
                        -2_896
                    },
                    if bit(inter_bits, off + 1) != 0 {
                        2_896
                    } else {
                        -2_896
                    },
                );
            }
        }
        1 => {
            for (sc, &bin_u8) in OFDM_DATA_BINS_DRAM.iter().enumerate() {
                let off = bit_base + (sc << 2);
                let r = (bit(inter_bits, off) << 1) | bit(inter_bits, off + 1);
                let i = (bit(inter_bits, off + 2) << 1) | bit(inter_bits, off + 3);
                freq[usize::from(bin_u8)] =
                    Complex32::new(i32::from(PAM4_DRAM[r]), i32::from(PAM4_DRAM[i]));
            }
        }
        2 => {
            for (sc, &bin_u8) in OFDM_DATA_BINS_DRAM.iter().enumerate() {
                let off = bit_base + sc * 6;
                let r = (bit(inter_bits, off) << 2)
                    | (bit(inter_bits, off + 1) << 1)
                    | bit(inter_bits, off + 2);
                let i = (bit(inter_bits, off + 3) << 2)
                    | (bit(inter_bits, off + 4) << 1)
                    | bit(inter_bits, off + 5);
                freq[usize::from(bin_u8)] =
                    Complex32::new(i32::from(PAM8_DRAM[r]), i32::from(PAM8_DRAM[i]));
            }
        }
        _ => {
            for (sc, &bin_u8) in OFDM_DATA_BINS_DRAM.iter().enumerate() {
                let off = bit_base + sc;
                freq[usize::from(bin_u8)] = Complex32::new(
                    if bit(inter_bits, off) != 0 {
                        4_096
                    } else {
                        -4_096
                    },
                    0,
                );
            }
        }
    }
    freq[43] = Complex32::new(4_096, 0);
    freq[57] = Complex32::new(4_096, 0);
    freq[7] = Complex32::new(4_096, 0);
    freq[21] = Complex32::new(-4_096, 0);

    let exp = ifft64_bfp_pie(&mut freq);
    let mut cur_sym = [sdr_core::Sample::ZERO; 80];
    ofdm_render_sym_8m_iram(&freq, exp, amp, &mut cur_sym);
    ofdm_interp5x_dac_iq10_iram(prev, &cur_sym, out);
    cur_sym[79]
}

/// IRAM-resident 4-pilot ZF + 16-iteration CORDIC `atan2` common phase error & slope estimator.
#[allow(clippy::too_many_lines)]
#[esp_hal::ram]
pub(crate) fn ofdm_estimate_pilots_phase_iram(
    fft_sym: &[Complex32; 64],
    w: &[Complex32; 64],
    w_shift: u8,
    exp_y: u8,
    exp_ltf: u8,
) -> (i32, i32, i32) {
    #[inline]
    fn atan2_iram(im: i64, re: i64) -> i32 {
        if re == 0 && im == 0 {
            return 0;
        }
        let mut rx = re;
        let mut ry = im;
        let peak = rx.unsigned_abs().max(ry.unsigned_abs());
        if peak > (1u64 << 28) {
            let sh = (64 - peak.leading_zeros()) - 28;
            rx >>= sh;
            ry >>= sh;
        } else if peak < (1u64 << 20) && peak > 0 {
            let sh = 20 - (64 - peak.leading_zeros());
            rx <<= sh;
            ry <<= sh;
        }
        let mut x = rx as i32;
        let mut y = ry as i32;
        let mut ang = 0i32;
        if x < 0 {
            if y >= 0 {
                let nx = y;
                y = -x;
                x = nx;
                ang = 1 << 30;
            } else {
                let nx = -y;
                y = x;
                x = nx;
                ang = -(1 << 30);
            }
        }
        for (i, &step_ang) in CORDIC_ATAN_DRAM.iter().enumerate() {
            let dx = x >> i;
            let dy = y >> i;
            if y > 0 {
                x += dy;
                y -= dx;
                ang = ang.wrapping_add(step_ang);
            } else {
                x -= dy;
                y += dx;
                ang = ang.wrapping_sub(step_ang);
            }
        }
        ang
    }
    const PILOT_BINS: [usize; 4] = [43, 57, 7, 21];
    const PILOT_SIGNS: [i32; 4] = [1, 1, 1, -1];
    let shift = i32::from(w_shift) - (i32::from(exp_y) - i32::from(exp_ltf));
    let mut p = [Complex32::ZERO; 4];
    for i in 0..4 {
        let bin = PILOT_BINS[i];
        let y = fft_sym[bin];
        let wb = w[bin];
        let pr =
            y.re.wrapping_mul(wb.re)
                .wrapping_sub(y.im.wrapping_mul(wb.im));
        let pi =
            y.re.wrapping_mul(wb.im)
                .wrapping_add(y.im.wrapping_mul(wb.re));
        let (sr, si) = match shift.cmp(&0) {
            core::cmp::Ordering::Greater => {
                let s = (shift as u32).min(30);
                let rnd = 1i32 << (s - 1);
                ((pr.wrapping_add(rnd)) >> s, (pi.wrapping_add(rnd)) >> s)
            }
            core::cmp::Ordering::Less => {
                let s = ((-shift) as u32).min(15);
                (pr.saturating_mul(1 << s), pi.saturating_mul(1 << s))
            }
            core::cmp::Ordering::Equal => (pr, pi),
        };
        let sgn = PILOT_SIGNS[i];
        p[i] = Complex32::new(
            sr.clamp(-32_767, 32_767) * sgn,
            si.clamp(-32_767, 32_767) * sgn,
        );
    }
    let sum_re = i64::from(p[0].re) + i64::from(p[1].re) + i64::from(p[2].re) + i64::from(p[3].re);
    let sum_im = i64::from(p[0].im) + i64::from(p[1].im) + i64::from(p[2].im) + i64::from(p[3].im);
    let cpe = atan2_iram(sum_im, sum_re);
    let l_re = i64::from(p[0].re) + i64::from(p[1].re);
    let l_im = i64::from(p[0].im) + i64::from(p[1].im);
    let r_re = i64::from(p[2].re) + i64::from(p[3].re);
    let r_im = i64::from(p[2].im) + i64::from(p[3].im);
    let cross_re = r_re * l_re + r_im * l_im;
    let cross_im = r_im * l_re - r_re * l_im;
    let slope_per_k = atan2_iram(cross_im, cross_re) / 28;
    (shift, cpe, slope_per_k)
}
