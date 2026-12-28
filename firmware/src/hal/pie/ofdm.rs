//! IRAM + 128-bit PIE SIMD OFDM symbol derotation + 64-pt FFT, 48-subcarrier ZF
//! equalization, and fused Max-Log-MAP soft-LLR demapping + deinterleaving.

use core::mem::MaybeUninit;

use sdr_core::{Complex32, DspAccel, OFDM_DATA_CARRIERS_64};

use super::fft::{BFP_LIMIT, run_fft_stages_pie};
use super::tables::{
    Align16, BITREV_BYTES_64, FFT_TWIDDLES_256_DRAM, SIN256_DRAM, pie_atan2_q32, pie_cmul_vec_s16,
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
    let mut y_48 = Align16(MaybeUninit::<[i16; 96]>::uninit());
    let mut w_48 = Align16(MaybeUninit::<[i16; 96]>::uninit());
    let mut e_48 = Align16(MaybeUninit::<[i16; 96]>::uninit());
    let mut rot_48 = Align16(MaybeUninit::<[i16; 96]>::uninit());
    let yp = y_48.0.as_mut_ptr().cast::<i16>();
    let wp = w_48.0.as_mut_ptr().cast::<i16>();
    let ep = e_48.0.as_mut_ptr().cast::<i16>();
    let rp = rot_48.0.as_mut_ptr().cast::<i16>();

    for (idx, &(k, bin_u8)) in OFDM_DATA_CARRIERS_64.iter().enumerate() {
        let bin = usize::from(bin_u8);
        let off = idx << 1;
        let y = fft_sym[bin];
        let wb = w[bin];
        let corr = (cpe.wrapping_add(slope_per_k.wrapping_mul(i32::from(k))) as u32)
            .wrapping_add(0x0080_0000);
        let s_idx = (corr >> 24) as usize;
        let sn = SIN256_DRAM[s_idx];
        let c = SIN256_DRAM[(s_idx + 64) & 255];
        // SAFETY: `off + 1 < 96` for all `idx in 0..48`.
        unsafe {
            *yp.add(off) = y.re.clamp(-32_767, 32_767) as i16;
            *yp.add(off + 1) = y.im.clamp(-32_767, 32_767) as i16;
            *wp.add(off) = wb.re.clamp(-32_767, 32_767) as i16;
            *wp.add(off + 1) = wb.im.clamp(-32_767, 32_767) as i16;
            *rp.add(off) = c;
            *rp.add(off + 1) = sn.saturating_neg();
        }
    }

    // SAFETY: `yp`, `wp`, `rp` are initialized across all 96 `i16` elements; all four
    // buffers are 16-byte aligned (`12` vectors of 4 complex `i16`s).
    unsafe {
        pie_cmul_vec_s16(yp, wp, ep, 12, shift as u32);
        pie_cmul_vec_s16(ep, rp, out_48.0.as_mut_ptr(), 12, 15);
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

    if n_coded == 0 || n_coded > llrs_flat.len() || *deint_idx >= n_coded || inv_stride >= n_coded {
        return;
    }
    let dst_ptr = llrs_flat.as_mut_ptr();
    let mut idx = *deint_idx;
    let out_slice = &out_48.0;
    let mut push = |val: i8| {
        // SAFETY: `idx < n_coded <= llrs_flat.len()` and `inv_stride < n_coded` ensure
        // the single subtraction keeps `idx < n_coded` on every step.
        unsafe { *dst_ptr.add(idx) = val };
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

/// `8.0 MS/s` OFDM cyclic-prefix + amplitude scaler (`64 -> 80` samples, used for preamble/SIG).
pub(crate) fn ofdm_render_sym_8m(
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

/// Shared IRAM-resident 16-iteration CORDIC `atan2(im, re)` backed by branchless ASM
/// `pie_atan2_q32` (`~90 B` IRAM vs `1.7 KiB` unrolled Rust).
#[esp_hal::ram]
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
    // SAFETY: `rx` and `ry` are scaled to `|x|, |y| <= 2^28` and `CORDIC_ATAN_DRAM` has 16 entries.
    unsafe { pie_atan2_q32(ry as i32, rx as i32, CORDIC_ATAN_DRAM.as_ptr()) }
}

#[esp_hal::ram]
fn eval_ltf_corr(
    derot: &[(i16, i16); 176],
    ltf_ref: &[(i16, i16); 64],
    rel: usize,
    tap_step: usize,
) -> u32 {
    let mut cr = 0i32;
    let mut ci = 0i32;
    let mut n = 0usize;
    while n < 64 {
        let samp = derot[rel + n];
        let rf = ltf_ref[n];
        let x_re = i32::from(samp.0);
        let x_im = i32::from(samp.1);
        let r_re = i32::from(rf.0);
        let r_im = i32::from(rf.1);
        cr += x_re * r_re + x_im * r_im;
        ci += x_im * r_re - x_re * r_im;
        n += tap_step;
    }
    let sr = cr >> 9;
    let si = ci >> 9;
    (sr * sr + si * si) as u32
}

/// IRAM-resident OFDM DC estimation + Schmidl-Cox STF coarse CFO + LTF fine timing sync
/// using 1-cycle `SIN256_DRAM` lookups and stack-cached `LTF_TIME_REF` (zero Flash misses).
#[allow(clippy::too_many_lines)]
#[esp_hal::ram]
pub(crate) fn ofdm_sync_iq10_iram(
    words: &[u32],
    ltf_time_ref: &[(i16, i16); 64],
) -> Option<(i32, i32, i32, usize, usize)> {
    const OFDM_N: usize = 64;
    const OFDM_SYM: usize = 80;
    const NUM_LTF: usize = 4;

    let n8 = words.len() >> 1;
    if n8 < 8 * OFDM_SYM {
        return None;
    }
    // Cache the 256-byte LTF reference on stack so inner correlation loops never hit Flash.
    let ltf_ref = *ltf_time_ref;

    let step = (n8 >> 7).max(1);
    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut cnt = 0i32;
    let mut k = 0usize;
    while k < n8 && cnt < 128 {
        let w0 = words[k << 1];
        let w1 = words[(k << 1) + 1];
        sum_i += (((w0 << 12) as i32) >> 22) + (((w1 << 12) as i32) >> 22);
        sum_q += (((w0 << 22) as i32) >> 22) + (((w1 << 22) as i32) >> 22);
        cnt += 1;
        k += step;
    }
    let dc_i = sum_i / cnt.max(1);
    let dc_q = sum_q / cnt.max(1);

    let rx8 = |idx: usize| -> (i32, i32) {
        let w0 = words[idx << 1];
        let w1 = words[(idx << 1) + 1];
        (
            (((w0 << 12) as i32) >> 22) + (((w1 << 12) as i32) >> 22) - dc_i,
            (((w0 << 22) as i32) >> 22) + (((w1 << 22) as i32) >> 22) - dc_q,
        )
    };

    let stf_search_end = (n8 - 64).min(240);
    let mut best_d = 0usize;
    let mut best_num = 0u32;
    let mut best_den = 1u32;
    let mut best_p = (0i32, 0i32);
    let mut d = 0usize;
    while d < stf_search_end {
        let mut p_re = 0i32;
        let mut p_im = 0i32;
        let mut r_pwr = 0u32;
        let mut m = 0usize;
        while m < 32 {
            let (ar, ai) = rx8(d + m);
            let (br, bi) = rx8(d + m + 32);
            p_re += ar * br + ai * bi;
            p_im += ar * bi - ai * br;
            r_pwr = r_pwr.saturating_add((br * br + bi * bi) as u32);
            m += 2;
        }
        if r_pwr > 16_384 {
            let re32 = p_re >> 10;
            let im32 = p_im >> 10;
            let num = (re32 * re32 + im32 * im32) as u32;
            let e32 = r_pwr >> 10;
            let den = e32.saturating_mul(e32).max(1);
            if u64::from(num) * u64::from(best_den) > u64::from(best_num) * u64::from(den) {
                best_num = num;
                best_den = den;
                best_d = d;
                best_p = (p_re, p_im);
            }
        }
        d += 16;
    }
    if u64::from(best_num) * 20 < u64::from(best_den) * 7 {
        return None;
    }
    let cfo_coarse = atan2_iram(i64::from(best_p.1), i64::from(best_p.0)) / 32;

    let ltf_lo = best_d.saturating_add(136);
    let ltf_hi = best_d
        .saturating_add(240)
        .min(n8.saturating_sub(OFDM_N + 4));
    if ltf_lo >= ltf_hi {
        return None;
    }
    let win_len = (ltf_hi - ltf_lo + OFDM_N).min(176);
    let mut derot = [(0i16, 0i16); 176];
    let step_u = cfo_coarse as u32;
    let mut ph =
        ((ltf_lo as i32 - best_d as i32).wrapping_mul(cfo_coarse) as u32).wrapping_add(0x0080_0000);
    for (idx, slot) in derot[..win_len].iter_mut().enumerate() {
        let (sr, si) = rx8(ltf_lo + idx);
        let s_idx = (ph >> 24) as usize;
        let sn = i32::from(SIN256_DRAM[s_idx]);
        let c = i32::from(SIN256_DRAM[(s_idx + 64) & 255]);
        let dr = ((sr * c + si * sn + 16_384) >> 15) as i16;
        let di = ((si * c - sr * sn + 16_384) >> 15) as i16;
        *slot = (dr, di);
        ph = ph.wrapping_add(step_u);
    }

    let rel_max = win_len.saturating_sub(OFDM_N);
    let mut peak_rel = 0usize;
    let mut peak_val = 0u32;
    let mut rel = 0usize;
    while rel < rel_max {
        let v = eval_ltf_corr(&derot, &ltf_ref, rel, 4);
        if v > peak_val {
            peak_val = v;
            peak_rel = rel;
        }
        rel += 2;
    }
    let ref_lo = peak_rel.saturating_sub(3);
    let ref_hi = (peak_rel + 3).min(rel_max.saturating_sub(1));
    peak_val = 0;
    for r in ref_lo..=ref_hi {
        let v = eval_ltf_corr(&derot, &ltf_ref, r, 1);
        if v > peak_val {
            peak_val = v;
            peak_rel = r;
        }
    }
    let peak_pos = ltf_lo + peak_rel;

    let eval_ltf_abs = |pos: usize| -> u32 {
        let mut cr = 0i32;
        let mut ci = 0i32;
        let mut ph_c = ((pos as i32 - best_d as i32).wrapping_mul(cfo_coarse) as u32)
            .wrapping_add(0x0080_0000);
        let step2 = step_u.wrapping_mul(2);
        let mut n = 0usize;
        while n < OFDM_N {
            let (sr, si) = rx8(pos + n);
            let s_idx = (ph_c >> 24) as usize;
            let sn = i32::from(SIN256_DRAM[s_idx]);
            let c = i32::from(SIN256_DRAM[(s_idx + 64) & 255]);
            let x_re = (sr * c + si * sn + 16_384) >> 15;
            let x_im = (si * c - sr * sn + 16_384) >> 15;
            let rf = ltf_ref[n];
            let r_re = i32::from(rf.0);
            let r_im = i32::from(rf.1);
            cr += x_re * r_re + x_im * r_im;
            ci += x_im * r_re - x_re * r_im;
            ph_c = ph_c.wrapping_add(step2);
            n += 2;
        }
        let sr = cr >> 8;
        let si = ci >> 8;
        (sr * sr + si * si) as u32
    };

    let mut best_ltf_idx = 0usize;
    for step_back in 1..NUM_LTF {
        if let Some(prev_pos) = peak_pos.checked_sub(step_back * OFDM_SYM)
            && prev_pos >= 12
            && u64::from(eval_ltf_abs(prev_pos)) * 20 >= u64::from(peak_val) * 7
        {
            best_ltf_idx = step_back;
        }
    }
    Some((dc_i, dc_q, cfo_coarse, peak_pos, best_ltf_idx))
}

/// IRAM-resident 2-symbol fine CFO estimator + 4x coherent LTF time-domain averaging
/// using 1-cycle `SIN256_DRAM` lookups, returning refined `cfo_total`.
#[allow(clippy::too_many_arguments)]
#[esp_hal::ram]
pub(crate) fn ofdm_ltf_avg_iq10_iram(
    words: &[u32],
    ltf0_start: usize,
    cfo_coarse: i32,
    dc_i: i32,
    dc_q: i32,
    avg_out: &mut [Complex32; 64],
) -> i32 {
    avg_out.fill(Complex32::ZERO);
    let end_word = (ltf0_start + 3 * 80 + 64) << 1;
    if end_word > words.len() {
        return cfo_coarse;
    }

    let mut pf_re = 0i32;
    let mut pf_im = 0i32;
    let step_u = cfo_coarse as u32;
    let mut ph_a = 0x0080_0000u32;
    let mut ph_b = (160i32.wrapping_mul(cfo_coarse) as u32).wrapping_add(0x0080_0000);
    for n in 0..64usize {
        let early_w = (ltf0_start + n) << 1;
        let wa0 = words[early_w];
        let wa1 = words[early_w + 1];
        let sar = (((wa0 << 12) as i32) >> 22) + (((wa1 << 12) as i32) >> 22) - dc_i;
        let sai = (((wa0 << 22) as i32) >> 22) + (((wa1 << 22) as i32) >> 22) - dc_q;
        let ia = (ph_a >> 24) as usize;
        let sna = i32::from(SIN256_DRAM[ia]);
        let ca = i32::from(SIN256_DRAM[(ia + 64) & 255]);
        let ar = (sar * ca + sai * sna + 16_384) >> 15;
        let ai = (sai * ca - sar * sna + 16_384) >> 15;

        let late_w = (ltf0_start + 160 + n) << 1;
        let wb0 = words[late_w];
        let wb1 = words[late_w + 1];
        let sbr = (((wb0 << 12) as i32) >> 22) + (((wb1 << 12) as i32) >> 22) - dc_i;
        let sbi = (((wb0 << 22) as i32) >> 22) + (((wb1 << 22) as i32) >> 22) - dc_q;
        let ib = (ph_b >> 24) as usize;
        let snb = i32::from(SIN256_DRAM[ib]);
        let cb = i32::from(SIN256_DRAM[(ib + 64) & 255]);
        let br = (sbr * cb + sbi * snb + 16_384) >> 15;
        let bi = (sbi * cb - sbr * snb + 16_384) >> 15;

        pf_re += ar * br + ai * bi;
        pf_im += ar * bi - ai * br;
        ph_a = ph_a.wrapping_add(step_u);
        ph_b = ph_b.wrapping_add(step_u);
    }
    let cfo_fine = atan2_iram(i64::from(pf_im), i64::from(pf_re)) / 160;
    let cfo_total = cfo_coarse.wrapping_add(cfo_fine);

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
    cfo_total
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
    for (dst, &next_s) in out[..400].as_chunks_mut::<5>().0.iter_mut().zip(sym.iter()) {
        let n_re = i32::from(next_s.re);
        let n_im = i32::from(next_s.im);
        let d_re = n_re - p_re;
        let d_im = n_im - p_im;
        // Exact incremental Q15 stepping: 1 multiply per component instead of 4.
        let s_re = d_re * 6_554;
        let s_im = d_im * 6_554;
        let mut a_re = s_re + 16_384;
        let mut a_im = s_im + 16_384;
        dst[0] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        a_re += s_re;
        a_im += s_im;
        dst[1] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        a_re += s_re;
        a_im += s_im;
        dst[2] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        a_re += s_re;
        a_im += s_im;
        dst[3] = pack_dac(p_re + (a_re >> 15), p_im + (a_im >> 15));
        dst[4] = pack_dac(n_re, n_im);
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

/// DRAM-resident bit-reversed `[i16; 128]` destination offsets (`bitrev(bin) * 2`) for
/// direct-to-PIE-IFFT 48-carrier OFDM symbol mapping.
#[unsafe(link_section = ".data")]
static OFDM_DATA_REV_I16_DRAM: [u8; 48] = {
    let mut offs = [0u8; 48];
    let mut i = 0usize;
    while i < 48 {
        let bin = OFDM_DATA_CARRIERS_64[i].1;
        let rev = bin.reverse_bits() >> 2;
        offs[i] = rev << 1;
        i += 1;
    }
    offs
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

/// PN9 whitening + `K=7` convolutional encoder + coprime bit-packed interleaver using
/// DRAM-resident `CONV_K7_LUT_DRAM` (runs from Flash I-cache to preserve IRAM/DRAM headroom).
pub(crate) fn ofdm_encode_interleave(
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

/// Fused IRAM OFDM data symbol modulator mapping 48 subcarriers + 4 pilots directly into
/// bit-reversed `Align16<[i16; 128]>` for 1-pass PIE 64-pt IFFT + CP render + 5x DAC.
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
    // Pre-scale by `<< 1` (`peak <= 8,848 <= BFP_LIMIT = 13,000`) and negate imaginary
    // parts in place for bit-exact PIE IFFT without intermediate `[Complex32; 64]` passes.
    let mut work = Align16([0i16; 128]);
    match mod_code {
        0 => {
            for (sc, &rev_off) in OFDM_DATA_REV_I16_DRAM.iter().enumerate() {
                let off = bit_base + (sc << 1);
                let ro = usize::from(rev_off);
                work.0[ro] = if bit(inter_bits, off) != 0 {
                    5_792
                } else {
                    -5_792
                };
                work.0[ro + 1] = if bit(inter_bits, off + 1) != 0 {
                    -5_792
                } else {
                    5_792
                };
            }
        }
        1 => {
            for (sc, &rev_off) in OFDM_DATA_REV_I16_DRAM.iter().enumerate() {
                let off = bit_base + (sc << 2);
                let ro = usize::from(rev_off);
                let r = (bit(inter_bits, off) << 1) | bit(inter_bits, off + 1);
                let i = (bit(inter_bits, off + 2) << 1) | bit(inter_bits, off + 3);
                work.0[ro] = PAM4_DRAM[r] << 1;
                work.0[ro + 1] = -(PAM4_DRAM[i] << 1);
            }
        }
        2 => {
            for (sc, &rev_off) in OFDM_DATA_REV_I16_DRAM.iter().enumerate() {
                let off = bit_base + sc * 6;
                let ro = usize::from(rev_off);
                let r = (bit(inter_bits, off) << 2)
                    | (bit(inter_bits, off + 1) << 1)
                    | bit(inter_bits, off + 2);
                let i = (bit(inter_bits, off + 3) << 2)
                    | (bit(inter_bits, off + 4) << 1)
                    | bit(inter_bits, off + 5);
                work.0[ro] = PAM8_DRAM[r] << 1;
                work.0[ro + 1] = -(PAM8_DRAM[i] << 1);
            }
        }
        _ => {
            for (sc, &rev_off) in OFDM_DATA_REV_I16_DRAM.iter().enumerate() {
                let off = bit_base + sc;
                let ro = usize::from(rev_off);
                work.0[ro] = if bit(inter_bits, off) != 0 {
                    8_192
                } else {
                    -8_192
                };
            }
        }
    }
    // Bit-reversed `[i16; 128]` indices of pilot bins {43, 57, 7, 21}:
    // rev6(43)=53 -> 106, rev6(57)=39 -> 78, rev6(7)=56 -> 112, rev6(21)=42 -> 84.
    work.0[106] = 8_192;
    work.0[78] = 8_192;
    work.0[112] = 8_192;
    work.0[84] = -8_192;

    // SAFETY: `work` is 16-byte aligned and initialized across 64 complex `i16` elements.
    let stage_shifts =
        unsafe { run_fft_stages_pie(work.0.as_mut_ptr(), 64, FFT_TWIDDLES_256_DRAM.0.as_ptr()) };

    let a = i32::from(amp);
    let (up_sh, down_sh) = if stage_shifts >= 1 {
        (u32::from(stage_shifts - 1).min(6), 0u32)
    } else {
        (0u32, 1u32)
    };
    let mut cur_sym = [sdr_core::Sample::ZERO; 80];
    let scale_sample = |idx: usize| -> sdr_core::Sample {
        let re_raw = (i32::from(work.0[idx << 1]) >> down_sh) << up_sh;
        let im_raw = ((-i32::from(work.0[(idx << 1) + 1])) >> down_sh) << up_sh;
        let re = ((re_raw * a + 65_536) >> 17).clamp(-240, 240) as i16;
        let im = ((im_raw * a + 65_536) >> 17).clamp(-240, 240) as i16;
        sdr_core::Sample::new(re, im)
    };
    for (i, slot) in cur_sym[..16].iter_mut().enumerate() {
        *slot = scale_sample(48 + i);
    }
    for (i, slot) in cur_sym[16..].iter_mut().enumerate() {
        *slot = scale_sample(i);
    }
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
