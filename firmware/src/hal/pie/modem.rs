//! IRAM-accelerated narrowband modem kernels: DDC NCO+LPF, quadrature FM demodulator,
//! strided FM p5/p95 threshold, DRAM-cached quarter-turn MSK DAC modulator, and MSK-4M slicer.

use core::sync::atomic::{AtomicBool, Ordering};

use sdr_core::{DspAccel, Sample};

use super::tables::{
    SIN256_DRAM, SyncCell, pie_ddc_shift_lpf4_iq10, pie_fm_demod_quad_iq10_d1,
    pie_fm_demod_quad_iq10_d2, pie_fm_demod_quad_iq10_d4, pie_msk4m_find_sync,
    pie_msk4m_slice_bytes,
};

struct MskWaveCache {
    key: u32,
    waves: [[u32; 40]; 8],
}

static MSK_CACHE_LOCK: AtomicBool = AtomicBool::new(false);
static MSK_CACHE: SyncCell<MskWaveCache> = SyncCell::new(MskWaveCache {
    key: 0,
    waves: [[0u32; 40]; 8],
});

/// IRAM ASM NCO frequency shift + 4-tap moving-average LPF for multi-channel SDR RX.
#[esp_hal::ram]
pub(crate) fn ddc_shift_lpf4_iram(
    words: &[u32],
    nco_step: i32,
    phase: &mut u32,
    lpf_state: &mut [(i16, i16); 3],
    out_iq10: &mut [u32],
) -> usize {
    let n = words.len().min(out_iq10.len());
    if n == 0 {
        return 0;
    }
    let pack = |s: (i16, i16)| -> i32 { ((i32::from(s.1)) << 16) | (i32::from(s.0) & 0xFFFF) };
    let mut state: [i32; 5] = [
        *phase as i32,
        nco_step,
        pack(lpf_state[0]),
        pack(lpf_state[1]),
        pack(lpf_state[2]),
    ];
    // SAFETY: `words` and `out_iq10` both have length `>= n`; `SIN256_DRAM` has 256 entries.
    unsafe {
        pie_ddc_shift_lpf4_iq10(
            words.as_ptr(),
            out_iq10.as_mut_ptr(),
            n as u32,
            SIN256_DRAM.as_ptr(),
            state.as_mut_ptr(),
        );
    }
    *phase = state[0] as u32;
    lpf_state[0] = (state[2] as i16, (state[2] >> 16) as i16);
    lpf_state[1] = (state[3] as i16, (state[3] >> 16) as i16);
    lpf_state[2] = (state[4] as i16, (state[4] >> 16) as i16);
    n
}

/// IRAM ASM quadrature cross-product FM demodulator (`decim = 1 / 2 / 4`).
#[esp_hal::ram]
pub(crate) fn fm_demod_quad_iq10_iram(words: &[u32], decim: usize, fm_out: &mut [i16]) -> usize {
    if decim == 0 {
        return 0;
    }
    let max_in = fm_out.len().saturating_add(1).saturating_mul(decim);
    let n = words.len().min(max_in);
    let nf = n / decim;
    if nf < 64 {
        return 0;
    }

    let step = (n >> 6).max(1);
    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut peak_abs = 1i32;
    let mut cnt = 0usize;
    let mut idx = 0usize;
    while cnt < 64 && idx < n {
        let s = Sample::from_esp_iq10(words[idx]);
        let re = i32::from(s.re);
        let im = i32::from(s.im);
        sum_i += re;
        sum_q += im;
        let a = re.abs().max(im.abs());
        if a > peak_abs {
            peak_abs = a;
        }
        idx += step;
        cnt += 1;
    }
    let mi = if cnt == 64 {
        sum_i >> 6
    } else {
        sum_i / (cnt.max(1) as i32)
    };
    let mq = if cnt == 64 {
        sum_q >> 6
    } else {
        sum_q / (cnt.max(1) as i32)
    };
    let ac_peak = (peak_abs + mi.abs().max(mq.abs())).max(4);
    let box_peak = (decim as u32).saturating_mul(ac_peak as u32);
    let cross_peak = box_peak.saturating_mul(box_peak);
    let mut sh = 0u32;
    while sh < 20 && (cross_peak >> sh) > 3_072 {
        sh += 1;
    }
    let dc_re = mi * (decim as i32);
    let dc_im = mq * (decim as i32);
    let n_out = nf - 1;

    match decim {
        1 => {
            // SAFETY: `words` has `>= n_out + 1` elements and `fm_out` has `>= n_out`.
            unsafe {
                pie_fm_demod_quad_iq10_d1(
                    words.as_ptr(),
                    fm_out.as_mut_ptr(),
                    n_out as u32,
                    dc_re,
                    dc_im,
                    sh,
                );
            }
            n_out
        }
        2 => {
            // SAFETY: `words` has `>= (n_out + 1) * 2` elements and `fm_out` has `>= n_out`.
            unsafe {
                pie_fm_demod_quad_iq10_d2(
                    words.as_ptr(),
                    fm_out.as_mut_ptr(),
                    n_out as u32,
                    dc_re,
                    dc_im,
                    sh,
                );
            }
            n_out
        }
        4 => {
            // SAFETY: `words` has `>= (n_out + 1) * 4` elements and `fm_out` has `>= n_out`.
            unsafe {
                pie_fm_demod_quad_iq10_d4(
                    words.as_ptr(),
                    fm_out.as_mut_ptr(),
                    n_out as u32,
                    dc_re,
                    dc_im,
                    sh,
                );
            }
            n_out
        }
        _ => sdr_core::dsp::fm_demod_quad_iq10(words, decim, fm_out),
    }
}

/// IRAM-resident strided 128-bin p5/p95 FM threshold.
#[esp_hal::ram]
pub(crate) fn fm_threshold_q12_iram(fm: &[i16]) -> i16 {
    let n = fm.len();
    if n == 0 {
        return 0;
    }
    let step = if n >= 2_048 {
        4
    } else if n >= 512 {
        2
    } else {
        1
    };
    let mut hist = [0u16; 128];
    let mut cnt = 0usize;
    let mut i = 0usize;
    while i < n {
        let v = i32::from(fm[i]);
        let bin = (((v + 4_096) >> 6).clamp(0, 127)) as usize;
        hist[bin] = hist[bin].saturating_add(1);
        cnt += 1;
        i += step;
    }
    let target_lo = (cnt / 20).max(1);
    let target_hi = cnt.saturating_sub(target_lo).max(target_lo);
    let mut acc = 0usize;
    let mut b_lo = 0i32;
    let mut b_hi = 127i32;
    let mut got_lo = false;
    for (b, &h) in hist.iter().enumerate() {
        acc += usize::from(h);
        if !got_lo && acc >= target_lo {
            b_lo = b as i32;
            got_lo = true;
        }
        if acc >= target_hi {
            b_hi = b as i32;
            break;
        }
    }
    let lo_val = (b_lo << 6) - 4_096 + 32;
    let hi_val = (b_hi << 6) - 4_096 + 32;
    ((lo_val + hi_val) >> 1) as i16
}

/// IRAM quarter-turn MSK (`h = 0.5`, `sps = 4/8/10/20/40`) DAC modulator with DRAM-cached
/// 8-waveform table so repeated TX bursts at the same `(sps, amp)` skip LUT rebuilds.
#[esp_hal::ram]
pub(crate) fn modulate_2fsk_bytes_dac_iq10_iram(
    bytes: &[u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    out: &mut [u32],
) -> usize {
    let is_qturn = matches!(sps, 4 | 8 | 10 | 20 | 40)
        && dphi.wrapping_mul(sps as u32).abs_diff(1u32 << 30) <= 64;
    if !is_qturn {
        return sdr_core::dsp::modulate_2fsk_bytes_dac_iq10(bytes, sps, dphi, amp, out);
    }
    let a = amp.clamp(1, 511) as u32;
    let key = ((sps as u32) << 16) | a;

    while MSK_CACHE_LOCK
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        core::hint::spin_loop();
    }
    // SAFETY: Protected by `MSK_CACHE_LOCK` spinlock across both cores.
    let cache = unsafe { &mut *MSK_CACHE.get() };
    if cache.key != key {
        let mut lut = [0u32; 64];
        let a_i32 = a as i32;
        for (idx, slot) in lut.iter_mut().enumerate() {
            let s_idx = idx << 2;
            let re = ((i32::from(SIN256_DRAM[(s_idx + 64) & 255]) * a_i32) >> 15) as i16;
            let im = ((i32::from(SIN256_DRAM[s_idx]) * a_i32) >> 15) as i16;
            *slot = Sample::new(re, im).to_esp_dac_iq10();
        }
        let neg_dphi = dphi.wrapping_neg();
        for q in 0..4usize {
            let base = (q as u32) << 30;
            for dir in 0..2usize {
                let step = if dir == 1 { dphi } else { neg_dphi };
                let mut ph = base;
                let wave = &mut cache.waves[(q << 1) | dir];
                for dst in &mut wave[..sps] {
                    ph = ph.wrapping_add(step);
                    *dst = lut[(ph >> 26) as usize];
                }
            }
        }
        cache.key = key;
    }

    let mut q = 0usize;
    let mut written = 0usize;
    'outer: for &byte in bytes {
        for bit_i in (0..8).rev() {
            let end = written + sps;
            if end > out.len() {
                break 'outer;
            }
            let dir = usize::from((byte >> bit_i) & 1);
            let src = &cache.waves[(q << 1) | dir][..sps];
            for (dst, &w) in out[written..end].iter_mut().zip(src) {
                *dst = w;
            }
            q = if dir == 1 { (q + 1) & 3 } else { (q + 3) & 3 };
            written = end;
        }
    }
    MSK_CACHE_LOCK.store(false, Ordering::Release);
    written
}

#[esp_hal::ram]
pub(crate) fn msk4m_find_sync_iram(
    fm: &[i16],
    ph: usize,
    start_bit: usize,
    max_bits: usize,
    thr4: i32,
    sync: u32,
) -> Option<(usize, u8)> {
    if start_bit + 40 > max_bits {
        return None;
    }
    let n_steps = max_bits - 39 - start_bit;
    let first_idx = ph + ((start_bit + 31) << 2);
    let last_idx = ph + ((max_bits - 9) << 2);
    if first_idx == 0 || last_idx + 1 >= fm.len() {
        return sdr_core::ScalarDsp.msk4m_find_sync(fm, ph, start_bit, max_bits, thr4, sync);
    }
    let fm_n = fm.len();
    let mut sh = 0u32;
    for b in start_bit..start_bit + 31 {
        let idx = ph + (b << 2);
        let cur = i32::from(fm[idx]);
        let prev = if idx > 0 { i32::from(fm[idx - 1]) } else { cur };
        let next = if idx + 1 < fm_n {
            i32::from(fm[idx + 1])
        } else {
            cur
        };
        sh = (sh << 1) | u32::from((prev + (cur << 1) + next) > thr4);
    }
    // SAFETY: `first_idx >= 1` and `last_idx + 1 < fm.len()`, so `prev_ptr[0..=4]`
    // stays strictly within `fm` across all `n_steps` stride-4 iterations.
    let hit = unsafe {
        pie_msk4m_find_sync(
            n_steps as u32,
            sh,
            thr4,
            sync,
            fm.as_ptr().add(first_idx - 1),
        )
    };
    if hit < 0 {
        None
    } else {
        let step = (hit as usize) >> 1;
        let inv_mask = if (hit & 1) != 0 { 0xFF } else { 0x00 };
        Some((start_bit + step, inv_mask))
    }
}

#[esp_hal::ram]
pub(crate) fn msk4m_slice_bytes_iram(
    fm: &[i16],
    start_idx: usize,
    thr4: i32,
    inv_mask: u8,
    out: &mut [u8],
) {
    if out.is_empty() {
        return;
    }
    let last_idx = start_idx + ((out.len() << 3) - 1) * 4;
    if start_idx == 0 || last_idx + 1 >= fm.len() {
        sdr_core::ScalarDsp.msk4m_slice_bytes(fm, start_idx, thr4, inv_mask, out);
        return;
    }
    // SAFETY: `start_idx >= 1` and `last_idx + 1 < fm.len()`, so all 8 stride-4
    // 3-tap windows per byte lie strictly within `fm`.
    unsafe {
        pie_msk4m_slice_bytes(
            fm.as_ptr().add(start_idx - 1),
            out.as_mut_ptr(),
            out.len() as u32,
            thr4,
            u32::from(inv_mask),
        );
    }
}

/// IRAM-resident DC-removed boxcar + 3-tap `[1, 2, 1]` complex pre-discriminator LPF +
/// quadrature FM discriminator with a zero-branch `decim == 1` fast path for `MSK-4M`.
#[allow(clippy::too_many_lines)]
#[esp_hal::ram]
pub(crate) fn fm_demod_quad_lpf3_iq10_iram(
    words: &[u32],
    decim: usize,
    fm_out: &mut [i16],
) -> usize {
    if decim == 0 {
        return 0;
    }
    let max_in = fm_out.len().saturating_add(3).saturating_mul(decim);
    let n = words.len().min(max_in);
    let nf = n / decim;
    if nf < 64 {
        return 0;
    }
    let step = (n >> 6).max(1);
    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut peak_abs = 1i32;
    let mut cnt = 0usize;
    let mut idx = 0usize;
    while cnt < 64 && idx < n {
        let w = words[idx];
        let re = ((w << 12) as i32) >> 22;
        let im = ((w << 22) as i32) >> 22;
        sum_i += re;
        sum_q += im;
        peak_abs = peak_abs.max(re.abs().max(im.abs()));
        idx += step;
        cnt += 1;
    }
    let d_i32 = decim as i32;
    let dc_re = (sum_i / (cnt.max(1) as i32)) * d_i32;
    let dc_im = (sum_q / (cnt.max(1) as i32)) * d_i32;

    let max_b = (peak_abs * d_i32).max(1);
    let mut sh = 0u32;
    let mut p = i64::from(max_b) * i64::from(max_b);
    while p > 2_048 && sh < 28 {
        p >>= 1;
        sh += 1;
    }

    if decim == 1 {
        let w0 = words[0];
        let w1 = words[1];
        let w2 = words[2];
        let mut b2_i = (((w0 << 12) as i32) >> 22) - dc_re;
        let mut b2_q = (((w0 << 22) as i32) >> 22) - dc_im;
        let mut b1_i = (((w1 << 12) as i32) >> 22) - dc_re;
        let mut b1_q = (((w1 << 22) as i32) >> 22) - dc_im;
        let b0_i = (((w2 << 12) as i32) >> 22) - dc_re;
        let b0_q = (((w2 << 22) as i32) >> 22) - dc_im;
        let mut prev_re = (b2_i + (b1_i << 1) + b0_i) >> 2;
        let mut prev_im = (b2_q + (b1_q << 1) + b0_q) >> 2;
        b2_i = b1_i;
        b2_q = b1_q;
        b1_i = b0_i;
        b1_q = b0_q;
        let out_n = (nf - 3).min(fm_out.len());
        for (dst, &w) in fm_out[..out_n].iter_mut().zip(&words[3..3 + out_n]) {
            let bi = (((w << 12) as i32) >> 22) - dc_re;
            let bq = (((w << 22) as i32) >> 22) - dc_im;
            let filt_re = (b2_i + (b1_i << 1) + bi) >> 2;
            let filt_im = (b2_q + (b1_q << 1) + bq) >> 2;
            let cross = filt_im * prev_re - filt_re * prev_im;
            *dst = (cross >> sh).clamp(-4096, 4096) as i16;
            prev_re = filt_re;
            prev_im = filt_im;
            b2_i = b1_i;
            b2_q = b1_q;
            b1_i = bi;
            b1_q = bq;
        }
        return out_n;
    }

    let mut b2_i = 0i32;
    let mut b2_q = 0i32;
    let mut b1_i = 0i32;
    let mut b1_q = 0i32;
    let mut prev_re = 0i32;
    let mut prev_im = 0i32;
    let mut fm_n = 0usize;
    for (k, chunk) in words[..nf * decim].chunks_exact(decim).enumerate() {
        let mut bi = -dc_re;
        let mut bq = -dc_im;
        for &w in chunk {
            bi += ((w << 12) as i32) >> 22;
            bq += ((w << 22) as i32) >> 22;
        }
        if k >= 2 {
            let filt_re = (b2_i + (b1_i << 1) + bi) >> 2;
            let filt_im = (b2_q + (b1_q << 1) + bq) >> 2;
            if k >= 3 && fm_n < fm_out.len() {
                let cross = filt_im * prev_re - filt_re * prev_im;
                fm_out[fm_n] = (cross >> sh).clamp(-4096, 4096) as i16;
                fm_n += 1;
            }
            prev_re = filt_re;
            prev_im = filt_im;
        }
        b2_i = b1_i;
        b2_q = b1_q;
        b1_i = bi;
        b1_q = bq;
    }
    fm_n
}
