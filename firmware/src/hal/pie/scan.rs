//! Fused 256-pt `iq10` Hann-windowed PIE power spectrum block and dual-core
//! parallel 2×256-pt RTSA worker (`scan_rtsa` binary).

use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use sdr_core::{Complex32, DspAccel, Sample};

use super::fft::run_fft_stages_pie;
use super::tables::{
    Align16, BITREV_BYTES_256, FFT_TWIDDLES_256_DRAM, HANN256_Q14_PAIRS, IQ10_RX_MASKS, SyncCell,
    pie_iq10_unpack_hann_256_s16, pie_s16_acc_mag_sq_u64, pie_s16_bitrev_scale,
};

/// Fused IRAM 128-bit PIE 4-wide `iq10` unpack + Hann window + direct-`i16` 256-pt BFP FFT +
/// power accumulation (`~55 us` per 256-sample block).
#[esp_hal::ram]
pub(crate) fn fft256_power_iq10_pie(words_256: &[u32; 256], bin_acc: &mut [u64; 256]) {
    if !(words_256.as_ptr() as usize).is_multiple_of(16) {
        let mut tmp = [Complex32::ZERO; 256];
        sdr_core::ScalarDsp.fft256_power_iq10_block(words_256, &mut tmp, bin_acc);
        return;
    }

    // Fast 32-sample strided DC estimate packed as `(dc_q << 6) << 16 | (dc_i << 6)`.
    let mut si = 0i32;
    let mut sq = 0i32;
    let mut i = 0usize;
    while i < 256 {
        let s = Sample::from_esp_iq10(words_256[i]);
        si += i32::from(s.re);
        sq += i32::from(s.im);
        i += 8;
    }
    let dc_re_q15 = ((si + 16) >> 5) << 6;
    let dc_im_q15 = ((sq + 16) >> 5) << 6;
    let dc_packed = ((dc_im_q15 as u32) << 16) | ((dc_re_q15 as u32) & 0xFFFF);

    let mut lin = Align16(MaybeUninit::<[i16; 512]>::uninit());
    let mut work = Align16(MaybeUninit::<[i16; 512]>::uninit());
    let lin_ptr = lin.0.as_mut_ptr().cast::<i16>();
    let work_ptr = work.0.as_mut_ptr().cast::<i16>();

    // SAFETY: All pointers are 16-byte aligned with exact `256`-complex capacity.
    unsafe {
        pie_iq10_unpack_hann_256_s16(
            words_256.as_ptr(),
            lin_ptr,
            HANN256_Q14_PAIRS.0.as_ptr(),
            IQ10_RX_MASKS.0.as_ptr(),
            dc_packed,
        );
        pie_s16_bitrev_scale(lin_ptr, work_ptr, 256, BITREV_BYTES_256.as_ptr(), 1);
    }

    // SAFETY: `work_ptr` is initialized across 512 `i16`s; `FFT_TWIDDLES_256_DRAM` covers `256`.
    let stage_shifts =
        unsafe { run_fft_stages_pie(work_ptr, 256, FFT_TWIDDLES_256_DRAM.0.as_ptr()) };

    let shift_bits = u32::from(stage_shifts).saturating_mul(2).min(24);
    // SAFETY: `work_ptr` has 256 complex `i16` pairs and `bin_acc` has 256 `u64` accumulators.
    unsafe {
        pie_s16_acc_mag_sq_u64(work_ptr, bin_acc.as_mut_ptr(), 256, shift_bits);
    }
}

static SCAN_JOB_SEQ: AtomicU32 = AtomicU32::new(0);
static SCAN_DONE_SEQ: AtomicU32 = AtomicU32::new(0);
static SCAN_BLK1_PTR: AtomicUsize = AtomicUsize::new(0);
static SCAN_ACC1: SyncCell<[u64; 256]> = SyncCell::new([0u64; 256]);

/// Core 1 worker loop for dual-core parallel 2×256-pt PIE FFTs in `scan_rtsa`.
///
/// Accumulates directly into `SCAN_ACC1` with zero per-sweep clearing or cross-core merging;
/// Core 0 harvests and resets `SCAN_ACC1` once per second via [`harvest_dual_fft256_acc`].
#[esp_hal::ram]
pub fn run_dual_fft256_worker_loop() -> ! {
    let mut last = 0u32;
    loop {
        let seq = SCAN_JOB_SEQ.load(Ordering::Acquire);
        if seq == last {
            core::hint::spin_loop();
            continue;
        }
        last = seq;
        let ptr = SCAN_BLK1_PTR.load(Ordering::Relaxed) as *const [u32; 256];
        // SAFETY: Core 0 keeps `words_512[256..512]` live in `BANK1` until `SCAN_DONE_SEQ == seq`
        // and only reads/resets `SCAN_ACC1` while Core 1 is idle between jobs.
        unsafe {
            let acc1 = &mut *SCAN_ACC1.get();
            fft256_power_iq10_pie(&*ptr, acc1);
        }
        SCAN_DONE_SEQ.store(seq, Ordering::Release);
    }
}

/// Executes two 256-pt `80 MS/s` PIE FFTs simultaneously across Core 0 and Core 1.
#[esp_hal::ram]
pub fn fft256_power_dual_core_512(words_512: &[u32], job_seq: &mut u32, acc0: &mut [u64; 256]) {
    if words_512.len() < 512 {
        return;
    }
    let Ok(blk0) = <&[u32; 256]>::try_from(&words_512[0..256]) else {
        return;
    };
    let seq = job_seq.wrapping_add(1);
    *job_seq = seq;
    SCAN_BLK1_PTR.store(words_512[256..512].as_ptr() as usize, Ordering::Relaxed);
    SCAN_JOB_SEQ.store(seq, Ordering::Release);

    fft256_power_iq10_pie(blk0, acc0);

    while SCAN_DONE_SEQ.load(Ordering::Acquire) != seq {
        core::hint::spin_loop();
    }
}

/// Harvests Core 0 + Core 1 accumulated 256-bin power once per second into `out` and resets both.
pub fn harvest_dual_fft256_acc(acc0: &mut [u64; 256], out: &mut [u64; 256]) {
    // SAFETY: Called by Core 0 only while Core 1 is idle between jobs (`SCAN_DONE_SEQ == job_seq`).
    let acc1 = unsafe { &mut *SCAN_ACC1.get() };
    for k in 0..256usize {
        out[k] = acc0[k].saturating_add(acc1[k]);
        acc0[k] = 0;
        acc1[k] = 0;
    }
}
