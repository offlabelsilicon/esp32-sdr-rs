//! 128-bit PIE SIMD Radix-2 block-floating-point FFT/IFFT (`N = 64..=1024`),
//! fused CSS dechirp+FFT+peak search, and fused 256-pt Zadoff-Chu matched filter.

use core::mem::MaybeUninit;

use sdr_core::{Complex32, DspAccel, Sample};

use super::tables::{
    Align16, BITREV_BYTES_64, BITREV_BYTES_128, BITREV_BYTES_256, BITREV_BYTES_512,
    BITREV_BYTES_1024, FFT_S1_TWIDDLES, FFT_TWIDDLES_256_DRAM, FFT_TWIDDLES_1024,
    pie_c32_pack_bitrev_s16, pie_c32_peak, pie_dechirp_s16_peak, pie_fft_s0_s16, pie_fft_s1_s16,
    pie_fft_stage_s16, pie_rshift_s16, pie_s16_bitrev_scale, pie_s16_unpack_c32,
    pie_s16_unpack_mag_peak,
};

/// Maximum per-stage amplitude before BFP right-shift (`2.414 * 13,000 = 31,382 < 32,767`,
/// preventing any signed 16-bit butterfly saturation).
pub(crate) const BFP_LIMIT: u32 = 13_000;

/// Chooses `(shift, pre_rshift, up_lshift)` so Stage 0 input sits in `[6,500..=13,000]`.
#[inline]
fn choose_input_shift(peak: u32) -> (i32, u8, u8) {
    let mut pre_rshift = 0u8;
    let mut up_lshift = 0u8;
    let shift: i32 = if peak > BFP_LIMIT {
        let mut v = peak;
        while v > BFP_LIMIT && pre_rshift < 17 {
            v >>= 1;
            pre_rshift += 1;
        }
        i32::from(pre_rshift)
    } else {
        let mut v = peak;
        while v <= (BFP_LIMIT / 2) && up_lshift < 12 {
            v <<= 1;
            up_lshift += 1;
        }
        -i32::from(up_lshift)
    };
    (shift, pre_rshift, up_lshift)
}

/// Runs all `log2(n)` Radix-2 128-bit PIE BFP FFT stages in-place on bit-reversed
/// `[i16; 2 * n]` and returns the total BFP right-shift exponent applied.
///
/// # Safety
/// - `work_ptr` must be 16-byte aligned and valid for `2 * n` initialized `i16` elements.
/// - `n` must be a power of two in `64..=1024`.
/// - `twiddles_ptr` must point to a 16-byte-aligned twiddle table covering `half = 4..n/2`
///   (`FFT_TWIDDLES_256_DRAM` for `n <= 256`, `FFT_TWIDDLES_1024` for `n <= 1024`).
#[esp_hal::ram]
pub(crate) unsafe fn run_fft_stages_pie(
    work_ptr: *mut i16,
    n: usize,
    twiddles_ptr: *const i16,
) -> u8 {
    let n_u32 = n as u32;
    let mut stage_shifts = 0u8;

    // SAFETY: Caller guarantees `work_ptr` is 16-byte aligned for `2 * n` initialized `i16`s.
    let mut st_peak = unsafe { pie_fft_s0_s16(work_ptr, n_u32) };
    if st_peak > BFP_LIMIT {
        let (scale, sh) = if st_peak > BFP_LIMIT * 2 {
            (8_192u32, 2u8)
        } else {
            (16_384u32, 1u8)
        };
        // SAFETY: Same valid aligned `work_ptr` buffer of length `2 * n`.
        unsafe { pie_rshift_s16(work_ptr, n_u32, scale) };
        stage_shifts = stage_shifts.saturating_add(sh);
    }

    // SAFETY: `FFT_S1_TWIDDLES` is 16-byte aligned with 8 Q15 constants in DRAM.
    st_peak = unsafe { pie_fft_s1_s16(work_ptr, n_u32, FFT_S1_TWIDDLES.0.as_ptr()) };

    let mut half = 4usize;
    while half < n {
        if st_peak > BFP_LIMIT {
            let (scale, sh) = if st_peak > BFP_LIMIT * 2 {
                (8_192u32, 2u8)
            } else {
                (16_384u32, 1u8)
            };
            // SAFETY: Same valid aligned `work_ptr` buffer of length `2 * n`.
            unsafe { pie_rshift_s16(work_ptr, n_u32, scale) };
            stage_shifts = stage_shifts.saturating_add(sh);
        }
        let tw_off = (half - 4) << 1;
        // SAFETY: Caller guarantees `twiddles_ptr` covers `half = 4..n/2` at offset `(half - 4) * 2`.
        st_peak =
            unsafe { pie_fft_stage_s16(work_ptr, n_u32, half as u32, twiddles_ptr.add(tw_off)) };
        half <<= 1;
    }
    stage_shifts
}

/// IRAM-resident 128-bit PIE SIMD Radix-2 BFP FFT / unscaled IFFT core (`N = 64..=1024`).
#[esp_hal::ram]
fn fft_bfp_pie_work(
    buf: &mut [Complex32],
    work_ptr: *mut i16,
    rev_bytes: *const u16,
    tw_ptr: *const i16,
    inverse: bool,
) -> u8 {
    let n = buf.len();
    let n_u32 = n as u32;
    let buf_ptr = buf.as_mut_ptr().cast::<i32>();

    // SAFETY: `Complex32` is `#[repr(C)] { re: i32, im: i32 }` (`2 * n` `i32`s).
    let peak = unsafe { pie_c32_peak(buf_ptr, n_u32) };
    if peak == 0 {
        return 0;
    }

    let (shift, pre_rshift, up_lshift) = choose_input_shift(peak);
    let inv_u32 = u32::from(inverse);
    // SAFETY: `work_ptr` is 16-byte aligned for `2 * n` `i16`s; `rev_bytes` has `n` valid offsets.
    unsafe {
        pie_c32_pack_bitrev_s16(buf_ptr, work_ptr, n_u32, rev_bytes, shift, inv_u32);
    }

    // SAFETY: `work_ptr` was just initialized across all `2 * n` elements and `tw_ptr` covers `n`.
    let stage_shifts = unsafe { run_fft_stages_pie(work_ptr, n, tw_ptr) };

    let total_rshift = pre_rshift.saturating_add(stage_shifts);
    if total_rshift >= up_lshift {
        // SAFETY: `work_ptr` and `buf_ptr` both hold `n` complex elements.
        unsafe {
            pie_s16_unpack_c32(work_ptr, buf_ptr, n_u32, 0, inv_u32);
        }
        total_rshift - up_lshift
    } else {
        let down = u32::from(up_lshift - total_rshift);
        // SAFETY: `work_ptr` and `buf_ptr` both hold `n` complex elements.
        unsafe {
            pie_s16_unpack_c32(work_ptr, buf_ptr, n_u32, down, inv_u32);
        }
        0
    }
}

/// Dedicated 64-pt PIE IFFT (avoids pulling `512/1024`-pt DRAM twiddle tables into callers
/// that only ever transform 64-subcarrier OFDM symbols).
#[inline]
pub(crate) fn ifft64_bfp_pie(buf: &mut [Complex32; 64]) -> u8 {
    let mut work = Align16(MaybeUninit::<[i16; 128]>::uninit());
    fft_bfp_pie_work(
        buf,
        work.0.as_mut_ptr().cast::<i16>(),
        BITREV_BYTES_64.as_ptr(),
        FFT_TWIDDLES_256_DRAM.0.as_ptr(),
        true,
    )
}

/// Dispatches power-of-two `N in {64, 128, 256, 512, 1024}` to PIE SIMD, falling back
/// to `sdr_core` for smaller sizes. Kept `#[inline]` so callers with statically-sized
/// `[Complex32; 64]`/`[Complex32; 256]` buffers dead-code-eliminate the 5 KiB 512/1024-pt
/// DRAM tables while `fft_bfp_pie_work` remains in IRAM.
#[inline]
pub(crate) fn fft_dispatch(buf: &mut [Complex32], inverse: bool) -> u8 {
    match buf.len() {
        64 => {
            let mut work = Align16(MaybeUninit::<[i16; 128]>::uninit());
            fft_bfp_pie_work(
                buf,
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_64.as_ptr(),
                FFT_TWIDDLES_256_DRAM.0.as_ptr(),
                inverse,
            )
        }
        128 => {
            let mut work = Align16(MaybeUninit::<[i16; 256]>::uninit());
            fft_bfp_pie_work(
                buf,
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_128.as_ptr(),
                FFT_TWIDDLES_256_DRAM.0.as_ptr(),
                inverse,
            )
        }
        256 => {
            let mut work = Align16(MaybeUninit::<[i16; 512]>::uninit());
            fft_bfp_pie_work(
                buf,
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_256.as_ptr(),
                FFT_TWIDDLES_256_DRAM.0.as_ptr(),
                inverse,
            )
        }
        512 => {
            let mut work = Align16(MaybeUninit::<[i16; 1024]>::uninit());
            fft_bfp_pie_work(
                buf,
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_512.as_ptr(),
                FFT_TWIDDLES_1024.0.as_ptr(),
                inverse,
            )
        }
        1024 => {
            let mut work = Align16(MaybeUninit::<[i16; 2048]>::uninit());
            fft_bfp_pie_work(
                buf,
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_1024.as_ptr(),
                FFT_TWIDDLES_1024.0.as_ptr(),
                inverse,
            )
        }
        _ => {
            if inverse {
                sdr_core::ifft_bfp_unscaled(buf)
            } else {
                sdr_core::fft_bfp(buf)
            }
        }
    }
}

/// Fused IRAM PIE CSS dechirp + BFP FFT + squared-magnitude peak search (`N = 128..=1024`).
#[esp_hal::ram]
fn dechirp_fft_peak_work(
    chips: &[Sample],
    ref_chirp: &[Sample],
    buf: &mut [Complex32],
    lin_ptr: *mut i16,
    work_ptr: *mut i16,
    rev_bytes: *const u16,
) -> (u8, usize, u64, u64) {
    let n = buf.len();
    let n_u32 = n as u32;

    // SAFETY: `Sample` is `#[repr(C)] { re: i16, im: i16 }`; `lin_ptr` holds `2 * n` `i16`s.
    let peak = unsafe {
        pie_dechirp_s16_peak(
            chips.as_ptr().cast::<i16>(),
            ref_chirp.as_ptr().cast::<i16>(),
            lin_ptr,
            n_u32,
        )
    };
    if peak == 0 {
        buf.fill(Complex32::ZERO);
        return (0, 0, 0, 0);
    }

    let (shift, pre_rshift, up_lshift) = choose_input_shift(peak);
    // SAFETY: `lin_ptr` was fully written above; `work_ptr` is 16-byte aligned for `2 * n` `i16`s.
    unsafe {
        pie_s16_bitrev_scale(lin_ptr, work_ptr, n_u32, rev_bytes, shift);
    }

    let tw_ptr = if n <= 256 {
        FFT_TWIDDLES_256_DRAM.0.as_ptr()
    } else {
        FFT_TWIDDLES_1024.0.as_ptr()
    };
    // SAFETY: `work_ptr` is initialized across `2 * n` elements and `tw_ptr` covers `n`.
    let stage_shifts = unsafe { run_fft_stages_pie(work_ptr, n, tw_ptr) };

    let total_rshift = pre_rshift.saturating_add(stage_shifts);
    let (exp, down) = if total_rshift >= up_lshift {
        (total_rshift - up_lshift, 0u32)
    } else {
        (0u8, u32::from(up_lshift - total_rshift))
    };
    let mut stats = [0u32; 4];
    // SAFETY: `work_ptr` and `buf` both hold `n` complex values; `stats` holds 4 `u32` slots.
    unsafe {
        pie_s16_unpack_mag_peak(
            work_ptr,
            buf.as_mut_ptr().cast::<i32>(),
            n_u32,
            down,
            stats.as_mut_ptr(),
        );
    }
    let peak_bin = stats[0] as usize;
    let peak_mag = u64::from(stats[1]);
    let total_mag = u64::from(stats[2]) | (u64::from(stats[3]) << 32);
    (exp, peak_bin, peak_mag, total_mag)
}

#[esp_hal::ram]
pub(crate) fn dechirp_fft_peak_dispatch(
    chips: &[Sample],
    ref_chirp: &[Sample],
    buf: &mut [Complex32],
) -> (u8, usize, u64, u64) {
    let m = buf.len().min(chips.len()).min(ref_chirp.len());
    match m {
        128 => {
            let mut lin = Align16(MaybeUninit::<[i16; 256]>::uninit());
            let mut work = Align16(MaybeUninit::<[i16; 256]>::uninit());
            dechirp_fft_peak_work(
                &chips[..128],
                &ref_chirp[..128],
                &mut buf[..128],
                lin.0.as_mut_ptr().cast::<i16>(),
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_128.as_ptr(),
            )
        }
        256 => {
            let mut lin = Align16(MaybeUninit::<[i16; 512]>::uninit());
            let mut work = Align16(MaybeUninit::<[i16; 512]>::uninit());
            dechirp_fft_peak_work(
                &chips[..256],
                &ref_chirp[..256],
                &mut buf[..256],
                lin.0.as_mut_ptr().cast::<i16>(),
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_256.as_ptr(),
            )
        }
        512 => {
            let mut lin = Align16(MaybeUninit::<[i16; 1024]>::uninit());
            let mut work = Align16(MaybeUninit::<[i16; 1024]>::uninit());
            dechirp_fft_peak_work(
                &chips[..512],
                &ref_chirp[..512],
                &mut buf[..512],
                lin.0.as_mut_ptr().cast::<i16>(),
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_512.as_ptr(),
            )
        }
        1024 => {
            let mut lin = Align16(MaybeUninit::<[i16; 2048]>::uninit());
            let mut work = Align16(MaybeUninit::<[i16; 2048]>::uninit());
            dechirp_fft_peak_work(
                &chips[..1024],
                &ref_chirp[..1024],
                &mut buf[..1024],
                lin.0.as_mut_ptr().cast::<i16>(),
                work.0.as_mut_ptr().cast::<i16>(),
                BITREV_BYTES_1024.as_ptr(),
            )
        }
        _ => sdr_core::ScalarDsp.dechirp_and_fft_peak_bfp(chips, ref_chirp, buf),
    }
}

/// Fused IRAM PIE 256-pt `iq10` Zadoff-Chu matched-filter correlation (`~105 us`):
/// direct `iq10` -> bit-reversed `i16` -> PIE `fft256` -> fused Q15 multiply + conjugate +
/// bit-reverse -> PIE `ifft256` -> IRAM `pie_s16_unpack_mag_peak`.
#[esp_hal::ram]
pub(crate) fn correlate_fft256_iq10_pie(
    words_256: &[u32; 256],
    dc_i: i32,
    dc_q: i32,
    conj_fft_q15: &[Sample; 256],
    cir_out: &mut [Complex32; 256],
) -> (u8, usize, u64, u64) {
    let mut work1 = Align16(MaybeUninit::<[i16; 512]>::uninit());
    let mut work2 = Align16(MaybeUninit::<[i16; 512]>::uninit());
    let w1 = work1.0.as_mut_ptr().cast::<i16>();
    let w2 = work2.0.as_mut_ptr().cast::<i16>();

    // 1. Unpack iq10 + DC subtract (`<< 4`, `|x| <= 16,384`) bit-reversed into `w1`.
    let mut peak = 0u32;
    for i in 0..256usize {
        let s = Sample::from_esp_iq10(words_256[i]);
        let re = ((i32::from(s.re) - dc_i) << 4).clamp(-32_767, 32_767);
        let im = ((i32::from(s.im) - dc_q) << 4).clamp(-32_767, 32_767);
        let a = re.unsigned_abs().max(im.unsigned_abs());
        if a > peak {
            peak = a;
        }
        let dst_off = usize::from(BITREV_BYTES_256[i]) >> 1;
        // SAFETY: `dst_off` is even and `< 512`; `w1` has 512 `i16` slots.
        unsafe {
            *w1.add(dst_off) = re as i16;
            *w1.add(dst_off + 1) = im as i16;
        }
    }
    if peak == 0 {
        cir_out.fill(Complex32::ZERO);
        return (0, 0, 0, 0);
    }
    let mut exp_f = 0u8;
    if peak > BFP_LIMIT {
        // SAFETY: `w1` is 16-byte aligned and fully initialized across all 512 `i16`s.
        unsafe { pie_rshift_s16(w1, 256, 16_384) };
        exp_f = 1;
    }

    // 2. Forward 256-pt PIE FFT in-place.
    // SAFETY: `w1` is 16-byte aligned with 512 initialized `i16`s; `FFT_TWIDDLES_256_DRAM` covers `256`.
    exp_f = exp_f
        .saturating_add(unsafe { run_fft_stages_pie(w1, 256, FFT_TWIDDLES_256_DRAM.0.as_ptr()) });

    // 3. Fused Q15 matched-filter multiply + conjugate (for IFFT) + bit-reversal into `w2`.
    let mut pk2 = 0u32;
    for i in 0..256usize {
        // SAFETY: `(i << 1) + 1 < 512` and `w1` is initialized.
        let (xr, xi) = unsafe { (i32::from(*w1.add(i << 1)), i32::from(*w1.add((i << 1) + 1))) };
        let h = conj_fft_q15[i];
        let hr = i32::from(h.re);
        let hi = i32::from(h.im);
        let pr = ((xr * hr - xi * hi + 16_384) >> 15).clamp(-32_767, 32_767);
        // Conjugate so forward FFT computes unscaled `IFFT(X * H) = conj(FFT(conj(X * H)))`.
        let pi = (-((xr * hi + xi * hr + 16_384) >> 15)).clamp(-32_767, 32_767);
        let a = pr.unsigned_abs().max(pi.unsigned_abs());
        if a > pk2 {
            pk2 = a;
        }
        let dst_off = usize::from(BITREV_BYTES_256[i]) >> 1;
        // SAFETY: `dst_off` is even and `< 512`; `w2` has 512 `i16` slots.
        unsafe {
            *w2.add(dst_off) = pr as i16;
            *w2.add(dst_off + 1) = pi as i16;
        }
    }
    let mut exp_i = 0u8;
    if pk2 > BFP_LIMIT {
        // SAFETY: `w2` is 16-byte aligned and fully initialized across all 512 `i16`s.
        unsafe { pie_rshift_s16(w2, 256, 16_384) };
        exp_i = 1;
    }

    // 4. Inverse 256-pt PIE FFT in-place.
    // SAFETY: `w2` is 16-byte aligned with 512 initialized `i16`s; `FFT_TWIDDLES_256_DRAM` covers `256`.
    exp_i = exp_i
        .saturating_add(unsafe { run_fft_stages_pie(w2, 256, FFT_TWIDDLES_256_DRAM.0.as_ptr()) });

    // 5. Unpack `w2 -> cir_out` + find `(peak_bin, peak_mag_sq, total_mag_sq)` in IRAM ASM,
    //    then negate imaginary part to complete `conj(...)`.
    let mut stats = [0u32; 4];
    // SAFETY: `w2` and `cir_out` both hold 256 complex elements; `stats` has 4 `u32`s.
    unsafe {
        pie_s16_unpack_mag_peak(
            w2,
            cir_out.as_mut_ptr().cast::<i32>(),
            256,
            0,
            stats.as_mut_ptr(),
        );
    }
    for c in cir_out.iter_mut() {
        c.im = -c.im;
    }

    let peak_bin = stats[0] as usize;
    let peak_mag = u64::from(stats[1]);
    let total_mag = u64::from(stats[2]) | (u64::from(stats[3]) << 32);
    let total_exp = exp_f.saturating_add(exp_i).saturating_sub(4);
    (total_exp, peak_bin, peak_mag, total_mag)
}
