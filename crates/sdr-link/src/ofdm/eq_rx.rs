//! OFDM channel estimation, zero-forcing equalization, 4-pilot phase/slope tracking,
//! soft LLR demapping, and Chase-Combining HARQ decoding.

use sdr_core::{CodeRate, Complex32, DspAccel, RxMeta, ViterbiScratch, power_to_db_q4};

use crate::frame::{
    BASE_HDR_LEN, CRC_LEN, LinkFrame, MAX_WIRE_LEN, decode_frame_into_with, pn9_xor_seeded,
};

use super::math::{atan2_u32, mod_inv, pick_interleave_stride, sig_crc6, sincos_q15};
use super::pilots_ltf::{DATA_CARRIERS, PILOT_BINS, PILOT_SIGNS, ltf_sign};
use super::qam::{Q12, QPSK_A, demap_pam4, demap_pam8, scale_csi_llr_fast};
use super::sync::rx8_sample;
use super::{NUM_LTF, OFDM_DATA_CARRIERS, OFDM_N, OFDM_SYM, OfdmMod, OfdmProfile, OfdmScratch};

/// Candidate timing & coarse CFO lock passed into [`try_decode_at_ltf0`].
#[derive(Clone, Copy)]
pub(crate) struct SyncLock {
    pub dc_i: i32,
    pub dc_q: i32,
    pub ltf0_start: usize,
    pub cfo_coarse: i32,
}

/// Precomputed per-subcarrier zero-forcing equalizer weights and CSI scales.
///
/// For each active bin `b`, `w[b] = conj(H[b]) * (2^(14 + w_shift) / |H[b]|^2)`
/// is computed once per packet so every subsequent data symbol equalizes with
/// one complex multiply and shift (zero per-symbol division).
struct PrecomputedEq {
    w: [Complex32; OFDM_N],
    w_shift: u8,
    csi_q8: [i32; OFDM_DATA_CARRIERS],
}

impl PrecomputedEq {
    fn from_channel(h: &[Complex32; OFDM_N]) -> Self {
        let mut h_peak = 1i32;
        let mut k = -26i8;
        while k <= 26 {
            if k != 0 {
                let bin = i32::from(k).rem_euclid(64) as usize;
                let hb = h[bin];
                h_peak = h_peak.max(hb.re.abs()).max(hb.im.abs());
            }
            k += 1;
        }

        let h_sh = (32u32.saturating_sub(h_peak.leading_zeros())).saturating_sub(11);
        let mut h2_sum = 0u32;
        for &(_, bin) in &DATA_CARRIERS {
            let hr = h[bin].re >> h_sh;
            let hi = h[bin].im >> h_sh;
            h2_sum = h2_sum.saturating_add((hr * hr + hi * hi) as u32);
        }
        let h2_avg = (h2_sum / (OFDM_DATA_CARRIERS as u32)).max(1);

        let w_shift = (30u32.saturating_sub(h_peak.leading_zeros())).clamp(1, 13) as u8;
        let num_sh = (14 + i32::from(w_shift) - (h_sh as i32)).max(1) as u32;
        let extra = num_sh.saturating_sub(19);
        let eff_sh = num_sh - extra;

        let mut w = [Complex32::ZERO; OFDM_N];
        let mut k = -26i8;
        while k <= 26 {
            if k != 0 {
                let bin = i32::from(k).rem_euclid(64) as usize;
                let hr = h[bin].re >> h_sh;
                let hi = h[bin].im >> h_sh;
                let h2 = ((hr * hr + hi * hi) >> extra).max(1);
                let wr = ((hr << eff_sh) / h2).clamp(-16_383, 16_383);
                let wi = (((-hi) << eff_sh) / h2).clamp(-16_383, 16_383);
                w[bin] = Complex32::new(wr, wi);
            }
            k += 1;
        }

        let mut csi_q8 = [256i32; OFDM_DATA_CARRIERS];
        for (i, &(_, bin)) in DATA_CARRIERS.iter().enumerate() {
            let hr = h[bin].re >> h_sh;
            let hi = h[bin].im >> h_sh;
            let h2 = (hr * hr + hi * hi) as u32;
            csi_q8[i] = ((h2.saturating_mul(256)) / h2_avg).clamp(32, 512) as i32;
        }

        Self { w, w_shift, csi_q8 }
    }
}

/// Estimates `(shift, cpe, slope_per_k)` from the 4 comb pilots of one 64-pt OFDM symbol:
/// - `cpe` tracks residual common phase error from carrier frequency offset drift.
/// - `slope_per_k` tracks linear phase slope across subcarriers from sampling-clock / timing offset.
fn estimate_pilots_phase(
    fft_sym: &[Complex32; OFDM_N],
    exp_y: u8,
    eq: &PrecomputedEq,
    exp_ltf: u8,
) -> (i32, i32, i32) {
    let shift = i32::from(eq.w_shift) - (i32::from(exp_y) - i32::from(exp_ltf));

    let eq_bin = |bin: usize| -> Complex32 {
        let y = fft_sym[bin];
        let wb = eq.w[bin];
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
        Complex32::new(sr.clamp(-32_767, 32_767), si.clamp(-32_767, 32_767))
    };

    let mut p = [Complex32::ZERO; 4];
    for i in 0..4 {
        let e = eq_bin(PILOT_BINS[i]);
        let sgn = PILOT_SIGNS[i];
        p[i] = Complex32::new(e.re * sgn, e.im * sgn);
    }
    let sum_re = i64::from(p[0].re) + i64::from(p[1].re) + i64::from(p[2].re) + i64::from(p[3].re);
    let sum_im = i64::from(p[0].im) + i64::from(p[1].im) + i64::from(p[2].im) + i64::from(p[3].im);
    let cpe = atan2_u32(sum_im, sum_re);

    let l_re = i64::from(p[0].re) + i64::from(p[1].re);
    let l_im = i64::from(p[0].im) + i64::from(p[1].im);
    let r_re = i64::from(p[2].re) + i64::from(p[3].re);
    let r_im = i64::from(p[2].im) + i64::from(p[3].im);
    let cross_re = r_re * l_re + r_im * l_im;
    let cross_im = r_im * l_re - r_re * l_im;
    // Left pilot pair center = -14, right pilot pair center = +14 -> span = 28 subcarriers.
    let slope_per_k = atan2_u32(cross_im, cross_re) / 28;
    (shift, cpe, slope_per_k)
}

fn equalize_symbol_with_pilots<A: DspAccel>(
    accel: A,
    fft_sym: &[Complex32; OFDM_N],
    exp_y: u8,
    eq: &PrecomputedEq,
    exp_ltf: u8,
    eq_data: &mut [Complex32; OFDM_DATA_CARRIERS],
) {
    let (shift, cpe, slope_per_k) = estimate_pilots_phase(fft_sym, exp_y, eq, exp_ltf);
    accel.ofdm_equalize_48(fft_sym, &eq.w, shift, cpe, slope_per_k, eq_data);
}

/// Refines CFO across a 2-symbol LTF lag (`160` samples) and coherently averages
/// all 4 LTF symbols in the time domain before running one 64-pt FFT to obtain `H[k]`.
fn estimate_fine_cfo_and_channel<
    const MAX_VITERBI_BITS: usize,
    const HARQ_BITS: usize,
    const MAX_WIRE: usize,
    A: DspAccel,
>(
    accel: A,
    words: &[u32],
    lock: SyncLock,
    scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
) -> (i32, u8, PrecomputedEq) {
    let mut pf_re = 0i32;
    let mut pf_im = 0i32;
    let step_u = lock.cfo_coarse as u32;
    let a_base = lock.ltf0_start;
    let b_base = lock.ltf0_start + 2 * OFDM_SYM;
    let mut ph_a = 0u32;
    let mut ph_b = ((2 * OFDM_SYM) as i32).wrapping_mul(lock.cfo_coarse) as u32;
    for n in 0..OFDM_N {
        let sa = rx8_sample(words, a_base + n, lock.dc_i, lock.dc_q);
        let (ca, sna) = sincos_q15(ph_a);
        let ar = (sa.re * ca + sa.im * sna + 16_384) >> 15;
        let ai = (sa.im * ca - sa.re * sna + 16_384) >> 15;

        let sb = rx8_sample(words, b_base + n, lock.dc_i, lock.dc_q);
        let (cb, snb) = sincos_q15(ph_b);
        let br = (sb.re * cb + sb.im * snb + 16_384) >> 15;
        let bi = (sb.im * cb - sb.re * snb + 16_384) >> 15;

        pf_re += ar * br + ai * bi;
        pf_im += ar * bi - ai * br;
        ph_a = ph_a.wrapping_add(step_u);
        ph_b = ph_b.wrapping_add(step_u);
    }
    let cfo_fine = atan2_u32(i64::from(pf_im), i64::from(pf_re)) / ((2 * OFDM_SYM) as i32);
    let cfo_total = lock.cfo_coarse.wrapping_add(cfo_fine);

    // By DFT linearity, coherently averaging the 4 identical LTF symbols in time and running
    // one 64-pt FFT yields the exact same 4x-averaged channel estimate `H[k]` as 4 FFTs.
    scratch.fft.fill(Complex32::ZERO);
    let cfo_step_u = cfo_total as u32;
    for s in 0..NUM_LTF {
        let sym_start = lock.ltf0_start + s * OFDM_SYM;
        let mut phase = ((s * OFDM_SYM) as i32).wrapping_mul(cfo_total) as u32;
        for (n, slot) in scratch.fft.iter_mut().enumerate() {
            let samp = rx8_sample(words, sym_start + n, lock.dc_i, lock.dc_q);
            let (c, sn) = sincos_q15(phase);
            slot.re += (samp.re * c + samp.im * sn + 1_024) >> 11;
            slot.im += (samp.im * c - samp.re * sn + 1_024) >> 11;
            phase = phase.wrapping_add(cfo_step_u);
        }
    }
    let exp_ltf = accel.fft_bfp(&mut scratch.fft);

    scratch.h.fill(Complex32::ZERO);
    let mut k = -26i8;
    while k <= 26 {
        if k != 0 {
            let bin = i32::from(k).rem_euclid(64) as usize;
            let sgn = ltf_sign(k);
            scratch.h[bin] = Complex32::new(scratch.fft[bin].re * sgn, scratch.fft[bin].im * sgn);
        }
        k += 1;
    }

    let eq = PrecomputedEq::from_channel(&scratch.h);
    (cfo_total, exp_ltf, eq)
}

/// Channel estimate + refined CFO returned by LTF processing.
struct ChannelEst {
    cfo_total: i32,
    exp_ltf: u8,
    eq: PrecomputedEq,
}

/// Equalizes and Viterbi-decodes the 18-bit BPSK `SIG` symbol (48 coded subcarriers),
/// verifying `net_id`-bound CRC-6 and the 6 terminating zero tail bits.
fn decode_sig<
    const MAX_VITERBI_BITS: usize,
    const HARQ_BITS: usize,
    const MAX_WIRE: usize,
    A: DspAccel,
>(
    accel: A,
    net_id: u16,
    words: &[u32],
    lock: SyncLock,
    ch: &ChannelEst,
    scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
) -> Option<(usize, u8, OfdmMod)> {
    let sig_start = lock.ltf0_start + NUM_LTF * OFDM_SYM;
    let exp_sig = accel.ofdm_derotate_and_fft64(
        words,
        sig_start,
        lock.ltf0_start,
        ch.cfo_total,
        lock.dc_i,
        lock.dc_q,
        &mut scratch.fft,
    );
    let mut eq_data = [Complex32::ZERO; OFDM_DATA_CARRIERS];
    equalize_symbol_with_pilots(
        accel,
        &scratch.fft,
        exp_sig,
        &ch.eq,
        ch.exp_ltf,
        &mut eq_data,
    );

    // 48 received BPSK LLRs + 12 known-zero tail continuation LLRs (state 0 -> 00) so standard
    // 3-byte `viterbi_decode_soft` decodes the exact 18 info bits + 6 tail zeros on PIE SIMD.
    let mut sig_llrs = [-120i8; 60];
    for i in 0..OFDM_DATA_CARRIERS {
        sig_llrs[i] = scale_csi_llr_fast(eq_data[i].re, ch.eq.csi_q8[i], 6);
    }

    let mut sig_out = [0u8; 3];
    accel.viterbi_decode_soft(
        &sig_llrs,
        CodeRate::R1_2,
        3,
        &mut scratch.viterbi,
        &mut sig_out,
    )?;
    if (sig_out[2] & 0x3F) != 0 {
        return None;
    }
    let wlen_u16 = u16::from(sig_out[0]) | (u16::from(sig_out[2] >> 6) << 8);
    let wlen = usize::from(wlen_u16);
    let sub_code = sig_out[1] >> 6;
    let got_crc6 = sig_out[1] & 0x3F;
    if !(BASE_HDR_LEN + CRC_LEN..=MAX_WIRE_LEN).contains(&wlen) || wlen > MAX_WIRE {
        return None;
    }
    let ofdm_mod = OfdmMod::from_sig(sub_code)?;
    if got_crc6 != sig_crc6(wlen_u16, sub_code, net_id) {
        return None;
    }
    Some((wlen, sub_code, ofdm_mod))
}

/// Demaps the first data symbol while accumulating exact Q12 constellation MER `(sig_sq, err_sq)`.
fn demap_sym0_with_mer(
    ofdm_mod: OfdmMod,
    eq_data: &[Complex32; OFDM_DATA_CARRIERS],
    csi_q8: &[i32; OFDM_DATA_CARRIERS],
    inv_stride: usize,
    n_coded: usize,
    deint_idx: &mut usize,
    llrs_flat: &mut [i8],
) -> (u64, u64) {
    let llr_sh = ofdm_mod.llr_shift();
    let mut err_sq_acc = 0u64;
    let mut sig_sq_acc = 0u64;
    let mut idx = *deint_idx;
    let mut push_llr = |v: i8| {
        llrs_flat[idx] = v;
        idx += inv_stride;
        if idx >= n_coded {
            idx -= n_coded;
        }
    };
    match ofdm_mod {
        OfdmMod::BpskR1_2 => {
            for sc_idx in 0..OFDM_DATA_CARRIERS {
                let e = eq_data[sc_idx];
                let csi = csi_q8[sc_idx];
                push_llr(scale_csi_llr_fast(e.re, csi, llr_sh));
                let ire = if e.re >= 0 { Q12 } else { -Q12 };
                let dr = e.re - ire;
                let di = e.im;
                err_sq_acc += u64::from((dr * dr + di * di) as u32);
                sig_sq_acc += u64::from((ire * ire) as u32);
            }
        }
        OfdmMod::QpskR1_2 => {
            for sc_idx in 0..OFDM_DATA_CARRIERS {
                let e = eq_data[sc_idx];
                let csi = csi_q8[sc_idx];
                push_llr(scale_csi_llr_fast(e.re, csi, llr_sh));
                push_llr(scale_csi_llr_fast(e.im, csi, llr_sh));
                let ire = if e.re >= 0 { QPSK_A } else { -QPSK_A };
                let iim = if e.im >= 0 { QPSK_A } else { -QPSK_A };
                let dr = e.re - ire;
                let di = e.im - iim;
                err_sq_acc += u64::from((dr * dr + di * di) as u32);
                sig_sq_acc += u64::from((ire * ire + iim * iim) as u32);
            }
        }
        OfdmMod::Qam16R1_2 => {
            for sc_idx in 0..OFDM_DATA_CARRIERS {
                let e = eq_data[sc_idx];
                let csi = csi_q8[sc_idx];
                let (l0, l1, ire) = demap_pam4(e.re);
                let (l2, l3, iim) = demap_pam4(e.im);
                push_llr(scale_csi_llr_fast(l0, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l1, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l2, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l3, csi, llr_sh));
                let dr = e.re - ire;
                let di = e.im - iim;
                err_sq_acc += u64::from((dr * dr + di * di) as u32);
                sig_sq_acc += u64::from((ire * ire + iim * iim) as u32);
            }
        }
        OfdmMod::Qam64R2_3 => {
            for sc_idx in 0..OFDM_DATA_CARRIERS {
                let e = eq_data[sc_idx];
                let csi = csi_q8[sc_idx];
                let (l0, l1, l2, ire) = demap_pam8(e.re);
                let (l3, l4, l5, iim) = demap_pam8(e.im);
                push_llr(scale_csi_llr_fast(l0, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l1, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l2, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l3, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l4, csi, llr_sh));
                push_llr(scale_csi_llr_fast(l5, csi, llr_sh));
                let dr = e.re - ire;
                let di = e.im - iim;
                err_sq_acc += u64::from((dr * dr + di * di) as u32);
                sig_sq_acc += u64::from((ire * ire + iim * iim) as u32);
            }
        }
    }
    *deint_idx = idx;
    (sig_sq_acc, err_sq_acc)
}

/// Runs Viterbi decode + CRC/CCM verification directly into `frame_out`, falling back
/// to soft-LLR Chase-Combining HARQ across retries of the same `(wlen, sub_code)` when
/// `HARQ_BITS * 2 >= raw_coded`.
#[allow(clippy::too_many_arguments)]
fn decode_with_chase_harq<
    const MAX_VITERBI_BITS: usize,
    const HARQ_BITS: usize,
    const MAX_WIRE: usize,
    A: DspAccel,
>(
    accel: A,
    profile: OfdmProfile,
    rate: CodeRate,
    wlen: usize,
    sub_code: u8,
    raw_coded: usize,
    scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
    frame_out: &mut LinkFrame,
) -> bool {
    let try_viterbi_and_auth = |llrs: &[i8],
                                viterbi: &mut ViterbiScratch,
                                wire: &mut [u8; MAX_WIRE],
                                out: &mut LinkFrame|
     -> bool {
        if accel
            .viterbi_decode_soft(llrs, rate, wlen, viterbi, &mut wire[..wlen])
            .is_none()
        {
            return false;
        }
        pn9_xor_seeded(profile.net_id, &mut wire[..wlen]);
        let Ok((hdr, _)) =
            decode_frame_into_with(accel, &wire[..wlen], profile.key.as_ref(), &mut out.payload)
        else {
            return false;
        };
        if hdr.net_id != profile.net_id {
            return false;
        }
        out.hdr = hdr;
        true
    };

    let decoded = {
        let llrs_flat = scratch.llrs.as_flattened();
        try_viterbi_and_auth(
            &llrs_flat[..raw_coded],
            &mut scratch.viterbi,
            &mut scratch.wire,
            frame_out,
        )
    };
    if decoded {
        return true;
    }

    if raw_coded > HARQ_BITS * 2 {
        return false;
    }

    if scratch.harq_valid
        && usize::from(scratch.harq_wlen) == wlen
        && scratch.harq_sub_code == sub_code
    {
        let inc = scratch.llrs.as_flattened();
        let acc = scratch.harq_llrs.as_flattened_mut();
        accel.chase_combine_llrs_i8(&mut acc[..raw_coded], &inc[..raw_coded]);
        let combined = scratch.harq_llrs.as_flattened();
        if try_viterbi_and_auth(
            &combined[..raw_coded],
            &mut scratch.viterbi,
            &mut scratch.wire,
            frame_out,
        ) {
            scratch.harq_valid = false;
            scratch.harq_combines = scratch.harq_combines.wrapping_add(1);
            return true;
        }
        return false;
    }

    let inc = scratch.llrs.as_flattened();
    let acc = scratch.harq_llrs.as_flattened_mut();
    acc[..raw_coded].copy_from_slice(&inc[..raw_coded]);
    scratch.harq_wlen = wlen as u16;
    scratch.harq_sub_code = sub_code;
    scratch.harq_valid = true;
    false
}

/// Attempts to decode an OFDM burst directly into `frame_out` given a candidate `SyncLock`.
/// Returns `Err(true)` if `SIG` passed CRC-6 but data Viterbi/CRC-16/CCM failed.
pub(crate) fn try_decode_at_ltf0<
    const MAX_VITERBI_BITS: usize,
    const HARQ_BITS: usize,
    const MAX_WIRE: usize,
    A: DspAccel,
>(
    accel: A,
    profile: OfdmProfile,
    words: &[u32],
    lock: SyncLock,
    scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
    frame_out: &mut LinkFrame,
) -> Result<RxMeta, bool> {
    try_decode_at_ltf0_inner::<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE, A, false>(
        accel,
        profile,
        words,
        lock,
        scratch,
        frame_out,
        |_| {},
    )
}

/// Diagnostic variant of [`try_decode_at_ltf0`] that invokes `on_eq_sym` with each
/// equalized 48-subcarrier data symbol (Q12 complex coordinates) for constellation analysis.
pub(crate) fn try_decode_at_ltf0_observe<
    const MAX_VITERBI_BITS: usize,
    const HARQ_BITS: usize,
    const MAX_WIRE: usize,
    A: DspAccel,
>(
    accel: A,
    profile: OfdmProfile,
    words: &[u32],
    lock: SyncLock,
    scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
    frame_out: &mut LinkFrame,
    on_eq_sym: impl FnMut(&[Complex32; OFDM_DATA_CARRIERS]),
) -> Result<RxMeta, bool> {
    try_decode_at_ltf0_inner::<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE, A, true>(
        accel, profile, words, lock, scratch, frame_out, on_eq_sym,
    )
}

fn try_decode_at_ltf0_inner<
    const MAX_VITERBI_BITS: usize,
    const HARQ_BITS: usize,
    const MAX_WIRE: usize,
    A: DspAccel,
    const OBSERVE: bool,
>(
    accel: A,
    profile: OfdmProfile,
    words: &[u32],
    lock: SyncLock,
    scratch: &mut OfdmScratch<MAX_VITERBI_BITS, HARQ_BITS, MAX_WIRE>,
    frame_out: &mut LinkFrame,
    mut on_eq_sym: impl FnMut(&[Complex32; OFDM_DATA_CARRIERS]),
) -> Result<RxMeta, bool> {
    let n8 = words.len() / 2;
    if lock.ltf0_start + 5 * OFDM_SYM + OFDM_N > n8 {
        return Err(false);
    }

    let (cfo_total, exp_ltf, eq) = estimate_fine_cfo_and_channel(accel, words, lock, scratch);
    let ch = ChannelEst {
        cfo_total,
        exp_ltf,
        eq,
    };
    let (wlen, sub_code, ofdm_mod) =
        decode_sig(accel, profile.net_id, words, lock, &ch, scratch).ok_or(false)?;
    let eq = &ch.eq;

    let rate = ofdm_mod.code_rate();
    let raw_coded = rate.coded_len(wlen * 8);
    let bps = ofdm_mod.bits_per_sym();
    let n_data_syms = raw_coded.div_ceil(bps);
    let n_coded = n_data_syms * bps;
    let data_base = lock.ltf0_start + (NUM_LTF + 1) * OFDM_SYM;
    if wlen > MAX_WIRE
        || n_coded > MAX_VITERBI_BITS * 2
        || data_base + (n_data_syms - 1) * OFDM_SYM + OFDM_N > n8
    {
        return Err(true);
    }

    let stride = pick_interleave_stride(n_coded);
    let inv_stride = mod_inv(stride, n_coded);
    let mut eq_data = [Complex32::ZERO; OFDM_DATA_CARRIERS];
    let mut sig_sq_acc = 1u64;
    let mut err_sq_acc = 1u64;
    {
        let llrs_flat = scratch.llrs.as_flattened_mut();
        let mut deint_idx = 0usize;
        for sym in 0..n_data_syms {
            let sym_start = data_base + sym * OFDM_SYM;
            let exp_y = accel.ofdm_derotate_and_fft64(
                words,
                sym_start,
                lock.ltf0_start,
                cfo_total,
                lock.dc_i,
                lock.dc_q,
                &mut scratch.fft,
            );
            if !OBSERVE && sym > 0 {
                let (shift, cpe, slope_per_k) =
                    estimate_pilots_phase(&scratch.fft, exp_y, eq, exp_ltf);
                accel.ofdm_eq_and_demap_symbol(
                    &scratch.fft,
                    &eq.w,
                    &eq.csi_q8,
                    shift,
                    cpe,
                    slope_per_k,
                    ofdm_mod as u8,
                    inv_stride,
                    n_coded,
                    &mut deint_idx,
                    llrs_flat,
                );
                continue;
            }
            equalize_symbol_with_pilots(accel, &scratch.fft, exp_y, eq, exp_ltf, &mut eq_data);
            if OBSERVE {
                on_eq_sym(&eq_data);
            }
            let (s_sq, e_sq) = demap_sym0_with_mer(
                ofdm_mod,
                &eq_data,
                &eq.csi_q8,
                inv_stride,
                n_coded,
                &mut deint_idx,
                llrs_flat,
            );
            if sym == 0 {
                sig_sq_acc = s_sq;
                err_sq_acc = e_sq;
            } else {
                sig_sq_acc = sig_sq_acc.saturating_add(s_sq);
                err_sq_acc = err_sq_acc.saturating_add(e_sq);
            }
        }
    }

    if !decode_with_chase_harq(
        accel, profile, rate, wlen, sub_code, raw_coded, scratch, frame_out,
    ) {
        return Err(true);
    }

    let mer_q4 = (power_to_db_q4(sig_sq_acc.max(1), 0) - power_to_db_q4(err_sq_acc.max(1), 0))
        .clamp(-160, 800);
    let cfo_khz = ((i64::from(cfo_total) * 8_000) >> 32) as i16;
    Ok(RxMeta {
        rssi_dbm: 0,
        snr_db_q4: mer_q4,
        cfo_khz,
        timestamp: sdr_core::SampleTime(0),
    })
}
