//! 16-byte-aligned DRAM/rodata lookup tables and `extern "C"` declarations for
//! `ESP32-S3` 128-bit PIE SIMD IRAM kernels (`src/hal/pie_kernels.S`).

use core::cell::UnsafeCell;

use sdr_core::SIN256_Q15;

/// 16-byte aligned wrapper for `ESP32-S3` 128-bit PIE vector loads/stores.
#[repr(C, align(16))]
pub(crate) struct Align16<T>(pub(crate) T);

/// Minimal `Sync` cell wrapper replacing `static mut` for spinlock- or handshake-guarded
/// internal HAL caches. Callers must enforce mutual exclusion externally.
pub(crate) struct SyncCell<T>(UnsafeCell<T>);

// SAFETY: Access to the inner `T` is strictly serialized by an explicit atomic spinlock
// or Release/Acquire dual-core handshake at every call site in `hal::pie`.
unsafe impl<T> Sync for SyncCell<T> {}

impl<T> SyncCell<T> {
    pub(crate) const fn new(val: T) -> Self {
        Self(UnsafeCell::new(val))
    }

    #[inline]
    pub(crate) const fn get(&self) -> *mut T {
        self.0.get()
    }
}

/// Stage-1 constant forward twiddles: `[1, -j, 1, -j]` in Q15 (in 1-cycle DRAM).
#[unsafe(link_section = ".data.pie_s1")]
pub(crate) static FFT_S1_TWIDDLES: Align16<[i16; 8]> =
    Align16([32_767, 0, 0, -32_767, 32_767, 0, 0, -32_767]);

/// Pre-scaled bit-reversal destination byte offsets (`bitrev(i) * 4`) for `N` (`64..=1024`).
const fn build_bitrev_bytes<const N: usize>(bits: u32) -> [u16; N] {
    let mut out = [0u16; N];
    let mut i = 0usize;
    while i < N {
        let rev = (i as u16).reverse_bits() >> (16 - bits);
        out[i] = rev << 2;
        i += 1;
    }
    out
}

#[unsafe(link_section = ".data.pie_bitrev64")]
pub(crate) static BITREV_BYTES_64: [u16; 64] = build_bitrev_bytes::<64>(6);
pub(crate) static BITREV_BYTES_128: [u16; 128] = build_bitrev_bytes::<128>(7);
#[unsafe(link_section = ".data.pie_bitrev256")]
pub(crate) static BITREV_BYTES_256: [u16; 256] = build_bitrev_bytes::<256>(8);
#[unsafe(link_section = ".data.pie_bitrev512")]
pub(crate) static BITREV_BYTES_512: [u16; 512] = build_bitrev_bytes::<512>(9);
#[unsafe(link_section = ".data.pie_bitrev1024")]
pub(crate) static BITREV_BYTES_1024: [u16; 1024] = build_bitrev_bytes::<1024>(10);

/// Linearly interpolated Q15 sine for `phase_1024 in 0..1024` (matches `sdr_core::fft`).
const fn sin1024_q15(phase_1024: usize) -> i16 {
    let p = phase_1024 & 1023;
    let base = p >> 2;
    let frac = (p & 3) as i32;
    if frac == 0 {
        SIN256_Q15[base]
    } else {
        let s0 = SIN256_Q15[base] as i32;
        let s1 = SIN256_Q15[(base + 1) & 255] as i32;
        ((s0 * (4 - frac) + s1 * frac + 2) >> 2) as i16
    }
}

/// Compact 1-cycle DRAM twiddle table for `half = 4, 8, 16, 32, 64, 128` (`1,008` bytes),
/// eliminating dual-core SPI Flash cache contention during 64-pt and 256-pt PIE FFTs.
const fn build_fft_twiddles_256() -> [i16; 504] {
    let mut out = [0i16; 504];
    let mut half = 4usize;
    while half <= 128 {
        let base_off = (half - 4) * 2;
        let stride_1024 = 512 / half;
        let mut j = 0usize;
        while j < half {
            let phase = (j * stride_1024) & 1023;
            let wr = sin1024_q15((phase + 256) & 1023);
            let wi = -sin1024_q15(phase);
            out[base_off + j * 2] = wr;
            out[base_off + j * 2 + 1] = wi;
            j += 1;
        }
        half <<= 1;
    }
    out
}

#[unsafe(link_section = ".data.pie_tw256")]
pub(crate) static FFT_TWIDDLES_256_DRAM: Align16<[i16; 504]> = Align16(build_fft_twiddles_256());

/// Contiguous 16-byte-aligned forward twiddle table for `half = 4, 8, 16, 32, 64, 128, 256, 512`
/// (`1,020` complex Q15 pairs = `4,080` bytes in `.rodata`).
const fn build_fft_twiddles_1024() -> [i16; 2040] {
    let mut out = [0i16; 2040];
    let mut half = 4usize;
    while half <= 512 {
        let base_off = (half - 4) * 2;
        let stride_1024 = 512 / half;
        let mut j = 0usize;
        while j < half {
            let phase = (j * stride_1024) & 1023;
            let wr = sin1024_q15((phase + 256) & 1023);
            let wi = -sin1024_q15(phase);
            out[base_off + j * 2] = wr;
            out[base_off + j * 2 + 1] = wi;
            j += 1;
        }
        half <<= 1;
    }
    out
}

#[unsafe(link_section = ".data.pie_tw1024")]
pub(crate) static FFT_TWIDDLES_1024: Align16<[i16; 2040]> = Align16(build_fft_twiddles_1024());

/// Generator polynomials `G0 = 0o171`, `G1 = 0o133` butterfly sign masks (`0` = `+1`, `-1` = `-1`).
const fn build_viterbi_tables() -> [i16; 80] {
    let mut out = [0i16; 80];
    out[0] = 1;
    out[1] = 2;
    out[2] = 4;
    out[3] = 8;
    out[4] = 16;
    out[5] = 32;
    out[6] = 64;
    out[7] = 128;
    out[8] = 256;
    out[9] = 512;
    out[10] = 1024;
    out[11] = 2048;
    out[12] = 4096;
    out[13] = 8192;
    out[14] = 16384;
    out[15] = i16::MIN; // 0x8000

    let mut k = 0usize;
    while k < 32 {
        let reg = (k << 1) as u8;
        let b0 = (reg & 0o171).count_ones() & 1;
        let b1 = (reg & 0o133).count_ones() & 1;
        out[16 + k] = if b0 != 0 { 0 } else { -1 };
        out[48 + k] = if b1 != 0 { 0 } else { -1 };
        k += 1;
    }
    out
}

pub(crate) static VITERBI_TABLES: Align16<[i16; 80]> = Align16(build_viterbi_tables());

/// 80-byte 16-wide `i8` Viterbi table in DRAM (`.data`) for 1-cycle zero-miss PIE loads.
const fn build_viterbi_i8_tables() -> [i8; 80] {
    let mut out = [0i8; 80];
    let masks: [u8; 16] = [
        0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40,
        0x80,
    ];
    let mut i = 0usize;
    while i < 16 {
        out[i] = masks[i] as i8;
        i += 1;
    }
    let mut k = 0usize;
    while k < 16 {
        let reg0 = (k << 1) as u8;
        out[16 + k] = if ((reg0 & 0o171).count_ones() & 1) != 0 {
            0
        } else {
            -1
        };
        out[32 + k] = if ((reg0 & 0o133).count_ones() & 1) != 0 {
            0
        } else {
            -1
        };
        let reg1 = ((k + 16) << 1) as u8;
        out[48 + k] = if ((reg1 & 0o171).count_ones() & 1) != 0 {
            0
        } else {
            -1
        };
        out[64 + k] = if ((reg1 & 0o133).count_ones() & 1) != 0 {
            0
        } else {
            -1
        };
        k += 1;
    }
    out
}

#[unsafe(link_section = ".data.pie_vit_i8")]
pub(crate) static VITERBI_I8_TABLES: Align16<[i8; 80]> = Align16(build_viterbi_i8_tables());

/// 16-byte-aligned RX `iq10` bit masks (`[I_mask; 4]`, `[Q_mask; 4]`) in DRAM.
#[unsafe(link_section = ".data.pie_iq10_masks")]
pub(crate) static IQ10_RX_MASKS: Align16<[u32; 8]> = Align16([
    0x000F_FC00,
    0x000F_FC00,
    0x000F_FC00,
    0x000F_FC00,
    0x0000_03FF,
    0x0000_03FF,
    0x0000_03FF,
    0x0000_03FF,
]);

/// Compile-time 256-entry duplicated `[w, w]` Q14 Hann window (`0..=16384`) for 4-wide PIE `ee.vmul.s16`.
const fn build_hann256_q14_pairs() -> [i16; 512] {
    let mut out = [0i16; 512];
    let mut i = 0usize;
    while i < 256 {
        let cos_q15 = SIN256_Q15[(i + 64) & 255] as i32;
        let w = ((32_768 - cos_q15) >> 2) as i16;
        out[i * 2] = w;
        out[i * 2 + 1] = w;
        i += 1;
    }
    out
}

#[unsafe(link_section = ".data.pie_hann256")]
pub(crate) static HANN256_Q14_PAIRS: Align16<[i16; 512]> = Align16(build_hann256_q14_pairs());

#[unsafe(link_section = ".data.pie_sin256")]
pub(crate) static SIN256_DRAM: [i16; 256] = SIN256_Q15;

unsafe extern "C" {
    pub(crate) fn pie_viterbi_k7_run_s16(
        l_pairs: *const i16,
        steps: u32,
        surv_out: *mut u64,
        pm_buf: *mut i16,
        tables: *const i16,
    );
    pub(crate) fn pie_viterbi_k7_i8_run(
        l_pairs: *const i8,
        steps: u32,
        surv_out: *mut u64,
        pm_buf: *mut i8,
        tables: *const i8,
    );
    pub(crate) fn pie_viterbi_k7_i8_run_r23(
        llrs_r23: *const i8,
        pairs: u32,
        surv_out: *mut u64,
        pm_buf: *mut i8,
        tables: *const i8,
    );
    pub(crate) fn pie_rshift_clamp15_s8_inplace(buf: *mut i8, n_vecs16: u32, sh: u32);
    pub(crate) fn pie_demap_qam64_s16(
        x96: *const i16,
        csi96: *const i16,
        out_l0: *mut i8,
        out_l1: *mut i8,
        out_l2: *mut i8,
    );
    pub(crate) fn pie_demap_qam16_s16(
        x96: *const i16,
        csi96: *const i16,
        out_l0: *mut i8,
        out_l1: *mut i8,
    );
    pub(crate) fn pie_scatter_qam64_llrs(
        l0: *const i8,
        l1: *const i8,
        l2: *const i8,
        dst: *mut i8,
        params3: *const u32,
    ) -> u32;
    pub(crate) fn pie_scatter_qam16_llrs(
        l0: *const i8,
        l1: *const i8,
        dst: *mut i8,
        idx: u32,
        inv_stride: u32,
        n_coded: u32,
    ) -> u32;
    pub(crate) fn pie_ofdm_interp5x_dac_iq10(
        prev_re: i32,
        prev_im: i32,
        sym80: *const i16,
        out400: *mut u32,
    );
    pub(crate) fn pie_cmul_vec_s16(
        a: *const i16,
        b: *const i16,
        out: *mut i16,
        n_vecs4: u32,
        sar: u32,
    );
    pub(crate) fn pie_fm_demod_quad_iq10_d1(
        words: *const u32,
        out: *mut i16,
        n_out: u32,
        dc_re: i32,
        dc_im: i32,
        sh: u32,
    );
    pub(crate) fn pie_fm_demod_quad_iq10_d2(
        words: *const u32,
        out: *mut i16,
        n_out: u32,
        dc_re: i32,
        dc_im: i32,
        sh: u32,
    );
    pub(crate) fn pie_fm_demod_quad_iq10_d4(
        words: *const u32,
        out: *mut i16,
        n_out: u32,
        dc_re: i32,
        dc_im: i32,
        sh: u32,
    );
    pub(crate) fn pie_ofdm_unpack_derotate_bitrev_64_s16(
        words_128: *const u32,
        out_work: *mut i16,
        rev_bytes: *const u16,
        sin256_q15: *const i16,
        params_4: *const i32,
    ) -> u32;
    pub(crate) fn pie_ddc_shift_lpf4_iq10(
        words: *const u32,
        out_iq10: *mut u32,
        n: u32,
        sin256_q15: *const i16,
        state_5: *mut i32,
    );
    pub(crate) fn pie_fm_demod_quad_lpf3_iq10_d1(
        words: *const u32,
        out: *mut i16,
        n_out: u32,
        dc_re: i32,
        dc_im: i32,
        sh: u32,
    );
    pub(crate) fn pie_msk4m_find_sync(
        n_steps: u32,
        sh_init: u32,
        thr4: i32,
        sync: u32,
        prev_ptr: *const i16,
    ) -> i32;
    pub(crate) fn pie_msk4m_slice_bytes(
        prev_ptr: *const i16,
        out: *mut u8,
        n_bytes: u32,
        thr4: i32,
        inv_mask: u32,
    );
    pub(crate) fn pie_rshift_s16(buf: *mut i16, n_complex: u32, scale_q15: u32);
    pub(crate) fn pie_fft_s0_s16(buf: *mut i16, n_complex: u32) -> u32;
    pub(crate) fn pie_fft_s1_s16(buf: *mut i16, n_complex: u32, s1_tw: *const i16) -> u32;
    pub(crate) fn pie_fft_stage_s16(
        buf: *mut i16,
        n_complex: u32,
        half: u32,
        tw: *const i16,
    ) -> u32;
    pub(crate) fn pie_c32_peak(buf: *const i32, n_complex: u32) -> u32;
    pub(crate) fn pie_c32_pack_bitrev_s16(
        src: *const i32,
        dst: *mut i16,
        n_complex: u32,
        rev_bytes: *const u16,
        shift: i32,
        inverse: u32,
    );
    pub(crate) fn pie_s16_unpack_c32(
        src: *const i16,
        dst: *mut i32,
        n_complex: u32,
        down_shift: u32,
        inverse: u32,
    );
    pub(crate) fn pie_vadds_s8_aligned(acc: *mut i8, inc: *const i8, n_vecs16: u32);
    pub(crate) fn pie_viterbi_tb_emit_bytes(
        surv_last: *const u64,
        state: u32,
        converge_steps: u32,
        emit_bytes: u32,
        out_end: *mut u8,
    ) -> u32;
    pub(crate) fn pie_max_abs_s8_aligned(src: *const i8, n_vecs16: u32) -> u32;
    pub(crate) fn pie_atan2_q32(y: i32, x: i32, atan_tbl16: *const i32) -> i32;
    pub(crate) fn pie_dechirp_s16_peak(
        chips: *const i16,
        ref_chirp: *const i16,
        out_lin: *mut i16,
        n_complex: u32,
    ) -> u32;
    pub(crate) fn pie_s16_bitrev_scale(
        src: *const i16,
        dst: *mut i16,
        n_complex: u32,
        rev_bytes: *const u16,
        shift: i32,
    );
    pub(crate) fn pie_s16_unpack_mag_peak(
        src: *const i16,
        dst_c32: *mut i32,
        n_complex: u32,
        down_shift: u32,
        out_stats: *mut u32,
    );
    pub(crate) fn pie_iq10_unpack_hann_256_s16(
        words: *const u32,
        out_lin: *mut i16,
        hann_q14: *const i16,
        masks: *const u32,
        dc_q15: u32,
    );
    pub(crate) fn pie_s16_acc_mag_sq_u64(
        buf: *const i16,
        bin_acc: *mut u64,
        n_complex: u32,
        shift_bits: u32,
    );
}
