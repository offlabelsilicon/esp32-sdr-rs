/*
 * ESP32-S3 128-bit PIE SIMD IRAM DSP Kernels (`esp32-sdr-rs`, Layer-2 HAL).
 *
 * Placed in `.rwtext` (IRAM) so Core 0 and Core 1 execute with zero SPI Flash
 * ICache contention. All vector buffers MUST be 16-byte aligned.
 */

    .section .rwtext,"ax",@progbits
    .align 4

/*
 * void pie_viterbi_k7_run_s16(
 *     const i16 *l_pairs,  // a2: `steps * 2` x i16 ([l0, l1] per trellis step)
 *     u32        steps,    // a3: number of trellis steps (`data_bits + 6`)
 *     u64       *surv_out, // a4: `steps` x u64 survivor bitmasks
 *     i16       *pm_buf,   // a5: 128 x i16 (16-byte aligned: pm_a[0..64], pm_b[64..128])
 *     const i16 *tables    // a6: 16-byte aligned: bitmasks[16] | sgn0[32] | sgn1[32]
 * );
 *
 * Entire K=7 64-state trellis runs in ONE IRAM call with zero per-bit FFI overhead:
 * - q6/q7 keep bit-pack masks resident across chunks (or reloaded from `tables`)
 * - 4 x 8-wide 128-bit PIE SIMD passes per bit using `ee.vadds/vsubs/vmax/vcmp/vzip`
 * - Inline 128-bit PIE renormalization every 16 steps!
 */
    .global pie_viterbi_k7_run_s16
    .type   pie_viterbi_k7_run_s16,@function
pie_viterbi_k7_run_s16:
    entry   a1, 64
    /* Stack layout (16-byte aligned at a1 + 16):
     *   a1+0 : saved a4 (surv_out)
     *   a1+4 : saved a6 (tables)
     *   a1+8 : step counter (0..steps)
     *   a1+12: steps limit
     *   a1+16..a1+48: unused / scratch
     */
    s32i.n  a6, a1, 4
    movi.n  a8, 0
    s32i.n  a8, a1, 8               /* step = 0 */
    s32i.n  a3, a1, 12              /* limit = steps */

    /* a13 = cur_pm = pm_buf, a14 = nxt_pm = pm_buf + 128 bytes */
    mov.n   a13, a5
    addi    a14, a5, 128

.Lv_step_loop:
    l32i.n  a8, a1, 8
    l32i.n  a9, a1, 12
    bgeu    a8, a9, .Lv_done

    /* Broadcast l0 -> q6, l1 -> q7; advance a2 by 4 bytes (2 x i16) */
    ee.vldbc.16.ip q6, a2, 2
    ee.vldbc.16.ip q7, a2, 2

    /* Pointers for this step:
     * a5 = cur_lo, a7 = cur_hi, a15 = nxt_out
     * a3 = sgn0_ptr (tables + 32), a6 = sgn1_ptr (tables + 96)
     */
    mov.n   a5, a13
    addi    a7, a13, 64
    mov.n   a15, a14
    l32i.n  a10, a1, 4              /* tables base */
    addi    a3, a10, 32             /* sgn0 */
    addi    a6, a10, 96             /* sgn1 */

    /* Each chunk computes bm[k..k+8] using resident q6=l0, q7=l1, runs 8-wide ACS,
     * and reloads mask_lo/hi into free q0/q1 for branchless 16-bit survivor packing.
     */

    /* ========== Chunk 0: butterflies 0..8 -> states 0..16 (surv_lo[15:0]) ========== */
    ee.vld.128.ip q0, a3, 16        /* sgn0[0..8] */
    ee.vld.128.ip q1, a6, 16        /* sgn1[0..8] */
    ee.xorq       q2, q6, q0
    ee.vsubs.s16  q2, q2, q0        /* ±l0 */
    ee.xorq       q3, q7, q1
    ee.vsubs.s16  q3, q3, q1        /* ±l1 */
    ee.vadds.s16  q2, q2, q3        /* q2 = bm[0..8] */
    ee.vld.128.ip q0, a5, 16        /* pm_lo[0..8] */
    ee.vld.128.ip q1, a7, 16        /* pm_hi[0..8] */
    ee.vadds.s16  q3, q0, q2        /* c0_p0 */
    ee.vsubs.s16  q4, q1, q2        /* c0_p1 */
    ee.vmax.s16   q5, q3, q4        /* out_even */
    ee.vcmp.gt.s16 q3, q4, q3       /* surv_even */
    ee.vsubs.s16  q0, q0, q2        /* c1_p0 */
    ee.vadds.s16  q1, q1, q2        /* c1_p1 */
    ee.vmax.s16   q4, q0, q1        /* out_odd */
    ee.vcmp.gt.s16 q2, q1, q0       /* surv_odd */
    ee.vzip.16    q5, q4
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q4, a15, 16
    ee.vzip.16    q3, q2
    ee.vld.128.ip q0, a10, 16       /* mask_lo (q0 free!) */
    ee.vld.128.ip q1, a10, -16      /* mask_hi (q1 free, a10 restored!) */
    ee.andq       q3, q3, q0
    ee.andq       q2, q2, q1
    ee.orq        q3, q3, q2
    ee.movi.32.a  q3, a8, 0
    ee.movi.32.a  q3, a9, 1
    ee.movi.32.a  q3, a11, 2
    ee.movi.32.a  q3, a12, 3
    or            a8, a8, a9
    or            a11, a11, a12
    or            a8, a8, a11
    srli          a9, a8, 16
    or            a8, a8, a9
    extui         a8, a8, 0, 16
    s32i.n        a8, a1, 16        /* save surv_lo[15:0] */

    /* ========== Chunk 1: butterflies 8..16 -> states 16..32 (surv_lo[31:16]) ========== */
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a6, 16
    ee.xorq       q2, q6, q0
    ee.vsubs.s16  q2, q2, q0
    ee.xorq       q3, q7, q1
    ee.vsubs.s16  q3, q3, q1
    ee.vadds.s16  q2, q2, q3
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a7, 16
    ee.vadds.s16  q3, q0, q2
    ee.vsubs.s16  q4, q1, q2
    ee.vmax.s16   q5, q3, q4
    ee.vcmp.gt.s16 q3, q4, q3
    ee.vsubs.s16  q0, q0, q2
    ee.vadds.s16  q1, q1, q2
    ee.vmax.s16   q4, q0, q1
    ee.vcmp.gt.s16 q2, q1, q0
    ee.vzip.16    q5, q4
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q4, a15, 16
    ee.vzip.16    q3, q2
    ee.vld.128.ip q0, a10, 16
    ee.vld.128.ip q1, a10, -16
    ee.andq       q3, q3, q0
    ee.andq       q2, q2, q1
    ee.orq        q3, q3, q2
    ee.movi.32.a  q3, a8, 0
    ee.movi.32.a  q3, a9, 1
    ee.movi.32.a  q3, a11, 2
    ee.movi.32.a  q3, a12, 3
    or            a8, a8, a9
    or            a11, a11, a12
    or            a8, a8, a11
    srli          a9, a8, 16
    or            a8, a8, a9
    slli          a8, a8, 16
    l32i.n        a9, a1, 16
    or            a8, a8, a9
    s32i.n        a8, a4, 0         /* surv_out->lo = surv_lo */

    /* ========== Chunk 2: butterflies 16..24 -> states 32..48 (surv_hi[15:0]) ========== */
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a6, 16
    ee.xorq       q2, q6, q0
    ee.vsubs.s16  q2, q2, q0
    ee.xorq       q3, q7, q1
    ee.vsubs.s16  q3, q3, q1
    ee.vadds.s16  q2, q2, q3
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a7, 16
    ee.vadds.s16  q3, q0, q2
    ee.vsubs.s16  q4, q1, q2
    ee.vmax.s16   q5, q3, q4
    ee.vcmp.gt.s16 q3, q4, q3
    ee.vsubs.s16  q0, q0, q2
    ee.vadds.s16  q1, q1, q2
    ee.vmax.s16   q4, q0, q1
    ee.vcmp.gt.s16 q2, q1, q0
    ee.vzip.16    q5, q4
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q4, a15, 16
    ee.vzip.16    q3, q2
    ee.vld.128.ip q0, a10, 16
    ee.vld.128.ip q1, a10, -16
    ee.andq       q3, q3, q0
    ee.andq       q2, q2, q1
    ee.orq        q3, q3, q2
    ee.movi.32.a  q3, a8, 0
    ee.movi.32.a  q3, a9, 1
    ee.movi.32.a  q3, a11, 2
    ee.movi.32.a  q3, a12, 3
    or            a8, a8, a9
    or            a11, a11, a12
    or            a8, a8, a11
    srli          a9, a8, 16
    or            a8, a8, a9
    extui         a8, a8, 0, 16
    s32i.n        a8, a1, 16

    /* ========== Chunk 3: butterflies 24..32 -> states 48..64 (surv_hi[31:16]) ========== */
    ee.vld.128.ip q0, a3, 16
    ee.vld.128.ip q1, a6, 16
    ee.xorq       q2, q6, q0
    ee.vsubs.s16  q2, q2, q0
    ee.xorq       q3, q7, q1
    ee.vsubs.s16  q3, q3, q1
    ee.vadds.s16  q2, q2, q3
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a7, 16
    ee.vadds.s16  q3, q0, q2
    ee.vsubs.s16  q4, q1, q2
    ee.vmax.s16   q5, q3, q4
    ee.vcmp.gt.s16 q3, q4, q3
    ee.vsubs.s16  q0, q0, q2
    ee.vadds.s16  q1, q1, q2
    ee.vmax.s16   q4, q0, q1
    ee.vcmp.gt.s16 q2, q1, q0
    ee.vzip.16    q5, q4
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q4, a15, 16
    ee.vzip.16    q3, q2
    ee.vld.128.ip q0, a10, 16
    ee.vld.128.ip q1, a10, -16
    ee.andq       q3, q3, q0
    ee.andq       q2, q2, q1
    ee.orq        q3, q3, q2
    ee.movi.32.a  q3, a8, 0
    ee.movi.32.a  q3, a9, 1
    ee.movi.32.a  q3, a11, 2
    ee.movi.32.a  q3, a12, 3
    or            a8, a8, a9
    or            a11, a11, a12
    or            a8, a8, a11
    srli          a9, a8, 16
    or            a8, a8, a9
    slli          a8, a8, 16
    l32i.n        a9, a1, 16
    or            a8, a8, a9
    s32i.n        a8, a4, 4         /* surv_out->hi = surv_hi */
    addi.n        a4, a4, 8         /* surv_out++ */

    /* Swap cur_pm (a13) <-> nxt_pm (a14) */
    mov.n         a8, a13
    mov.n         a13, a14
    mov.n         a14, a8

    /* Advance step counter; renormalize every 16 steps (`(step_next & 15) == 0`). */
    l32i.n        a8, a1, 8
    addi.n        a8, a8, 1
    s32i.n        a8, a1, 8
    extui         a9, a8, 0, 4
    bnez.n        a9, .Lv_step_loop

    /* Inline 128-bit PIE renormalization: subtract cur_pm[0] from all 64 i16s in 16 cycles! */
    mov.n         a5, a13
    ee.vldbc.16   q7, a5
    movi.n        a9, 8
    loopnez       a9, .Lv_renorm_end
    ee.vld.128.ip q0, a5, 0
    ee.vsubs.s16  q0, q0, q7
    ee.vst.128.ip q0, a5, 16
.Lv_renorm_end:
    j             .Lv_step_loop

.Lv_done:
    retw.n
    .size   pie_viterbi_k7_run_s16, .-pie_viterbi_k7_run_s16

/*
 * Helper macro: reduce max(|q6|, |q7|) across all 8 i16 lanes into a2 (0..=32767).
 * Clobbers q0, q6, q7, a8, a9, a10, a11.
 */
.macro PIE_REDUCE_PEAK_A2
    ee.zero.q     q0
    ee.vsubs.s16  q7, q0, q7        /* saturating -q7 (handles -32768 -> +32767) */
    ee.vmax.s16   q6, q6, q7        /* 8 non-negative i16 peaks in 0..=32767 */
    ee.movi.32.a  q6, a8, 0
    ee.movi.32.a  q6, a9, 1
    ee.movi.32.a  q6, a10, 2
    ee.movi.32.a  q6, a11, 3
    extui         a2, a8, 0, 16
    srli          a8, a8, 16
    max           a2, a2, a8
    extui         a8, a9, 0, 16
    srli          a9, a9, 16
    max           a2, a2, a8
    max           a2, a2, a9
    extui         a8, a10, 0, 16
    srli          a10, a10, 16
    max           a2, a2, a8
    max           a2, a2, a10
    extui         a8, a11, 0, 16
    srli          a11, a11, 16
    max           a2, a2, a8
    max           a2, a2, a11
.endm

/*
 * void pie_rshift_s16(i16 *buf, u32 n_complex, u32 scale_q15)
 * Scales `n_complex` interleaved complex i16 pairs in-place by `scale_q15 >> 15`
 * (e.g. 16384 for >>1, 8192 for >>2) at 0.75 cycles/complex sample!
 */
    .align 4
    .global pie_rshift_s16
    .type   pie_rshift_s16,@function
pie_rshift_s16:
    entry         a1, 32
    s16i          a4, a1, 0
    movi.n        a5, 15
    wsr.sar       a5
    ee.vldbc.16   q1, a1
    srli          a3, a3, 2         /* n_complex / 4 vectors */
    loopnez       a3, .Lrsh_end
    ee.vld.128.ip q0, a2, 0
    ee.vmul.s16   q0, q0, q1
    ee.vst.128.ip q0, a2, 16
.Lrsh_end:
    retw.n
    .size   pie_rshift_s16, .-pie_rshift_s16

/*
 * u32 pie_fft_s0_s16(i16 *buf, u32 n_complex)
 * Radix-2 DIT Stage 0 (`half = 1`, twiddle = 1): 8 complex samples / 12 cycles.
 * Returns peak |re|, |im| after Stage 0 (0..=32767) for exact BFP tracking.
 */
    .align 4
    .global pie_fft_s0_s16
    .type   pie_fft_s0_s16,@function
pie_fft_s0_s16:
    entry         a1, 32
    ee.zero.q     q6
    ee.zero.q     q7
    mov.n         a4, a2            /* write ptr */
    mov.n         a5, a2            /* read ptr */
    srli          a3, a3, 3         /* n_complex / 8 */
    loopnez       a3, .Ls0_end
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a5, 16
    ee.vunzip.32  q0, q1
    ee.vadds.s16  q2, q0, q1
    ee.vsubs.s16  q3, q0, q1
    ee.vzip.32    q2, q3
    ee.vst.128.ip q2, a4, 16
    ee.vst.128.ip q3, a4, 16
    ee.vmax.s16   q6, q6, q2
    ee.vmin.s16   q7, q7, q2
    ee.vmax.s16   q6, q6, q3
    ee.vmin.s16   q7, q7, q3
.Ls0_end:
    PIE_REDUCE_PEAK_A2
    retw.n
    .size   pie_fft_s0_s16, .-pie_fft_s0_s16

/*
 * u32 pie_fft_s1_s16(i16 *buf, u32 n_complex, const i16 *s1_tw)
 * Radix-2 DIT Stage 1 (`half = 2`, twiddles = {1, -j}): 8 complex samples / 16 cycles.
 * Returns peak |re|, |im| after Stage 1 (0..=32767) for exact BFP tracking.
 */
    .align 4
    .global pie_fft_s1_s16
    .type   pie_fft_s1_s16,@function
pie_fft_s1_s16:
    entry         a1, 32
    movi.n        a5, 15
    wsr.sar       a5
    ee.vld.128.ip q5, a4, 0         /* constant twiddles [32767,0, 0,-32767, 32767,0, 0,-32767] */
    ee.zero.q     q6
    ee.zero.q     q7
    mov.n         a5, a2            /* read ptr */
    mov.n         a6, a2            /* write ptr */
    srli          a3, a3, 3         /* n_complex / 8 */
    loopnez       a3, .Ls1_end
    ee.vld.l.64.ip q0, a5, 8        /* q0.lo = [c0, c1] */
    ee.vld.l.64.ip q1, a5, 8        /* q1.lo = [c2, c3] */
    ee.vld.h.64.ip q0, a5, 8        /* q0.hi = [c4, c5] */
    ee.vld.h.64.ip q1, a5, 8        /* q1.hi = [c6, c7] */
    ee.cmul.s16    q2, q1, q5, 0
    ee.cmul.s16    q2, q1, q5, 1
    ee.vadds.s16   q3, q0, q2
    ee.vsubs.s16   q4, q0, q2
    ee.vst.l.64.ip q3, a6, 8
    ee.vst.l.64.ip q4, a6, 8
    ee.vst.h.64.ip q3, a6, 8
    ee.vst.h.64.ip q4, a6, 8
    ee.vmax.s16    q6, q6, q3
    ee.vmin.s16    q7, q7, q3
    ee.vmax.s16    q6, q6, q4
    ee.vmin.s16    q7, q7, q4
.Ls1_end:
    PIE_REDUCE_PEAK_A2
    retw.n
    .size   pie_fft_s1_s16, .-pie_fft_s1_s16

/*
 * u32 pie_fft_stage_s16(i16 *buf, u32 n_complex, u32 half, const i16 *tw)
 * Radix-2 DIT Stage (`half >= 4`, power of 2): 4 complex butterflies / 13 cycles!
 * Returns peak |re|, |im| across the entire buffer for exact BFP tracking.
 */
    .align 4
    .global pie_fft_stage_s16
    .type   pie_fft_stage_s16,@function
pie_fft_stage_s16:
    entry         a1, 32
    movi.n        a6, 15
    wsr.sar       a6
    ee.zero.q     q6
    ee.zero.q     q7
    slli          a6, a4, 2         /* half * 4 bytes (distance u -> v) */
    srli          a7, a4, 2         /* half / 4 vector butterflies per block */
    slli          a12, a3, 2        /* n_complex * 4 bytes */
    add           a12, a2, a12      /* end_ptr = buf + n_complex * 4 */
    mov.n         a8, a2            /* u_ptr = buf */
    add           a9, a2, a6        /* v_ptr = buf + half * 4 */

.Lfs_blk:
    bgeu          a8, a12, .Lfs_done
    mov.n         a10, a5           /* w_ptr = tw */
    loopnez       a7, .Lfs_in_end
    ee.vld.128.ip q0, a8, 0         /* u[0..3] */
    ee.vld.128.ip q1, a9, 0         /* v[0..3] */
    ee.vld.128.ip q2, a10, 16       /* tw[0..3] */
    ee.cmul.s16   q3, q1, q2, 0
    ee.cmul.s16   q3, q1, q2, 1
    ee.vadds.s16  q4, q0, q3
    ee.vsubs.s16  q5, q0, q3
    ee.vst.128.ip q4, a8, 16
    ee.vst.128.ip q5, a9, 16
    ee.vmax.s16   q6, q6, q4
    ee.vmin.s16   q7, q7, q4
    ee.vmax.s16   q6, q6, q5
    ee.vmin.s16   q7, q7, q5
.Lfs_in_end:
    mov.n         a8, a9            /* u_ptr = next block start */
    add           a9, a9, a6        /* v_ptr = u_ptr + half * 4 */
    j             .Lfs_blk

.Lfs_done:
    PIE_REDUCE_PEAK_A2
    retw.n
    .size   pie_fft_stage_s16, .-pie_fft_stage_s16

/*
 * u32 pie_c32_peak(const i32 *buf, u32 n_complex)
 * Scans `n_complex` Complex32 pairs for max(|re|, |im|) in 7 cycles/sample (zero branches!).
 */
    .align 4
    .global pie_c32_peak
    .type   pie_c32_peak,@function
pie_c32_peak:
    entry         a1, 32
    movi.n        a6, 0
    loopnez       a3, .Lpk_end
    l32i.n        a4, a2, 0
    l32i.n        a5, a2, 4
    addi.n        a2, a2, 8
    abs           a4, a4
    abs           a5, a5
    max           a6, a6, a4
    max           a6, a6, a5
.Lpk_end:
    mov.n         a2, a6
    retw.n
    .size   pie_c32_peak, .-pie_c32_peak

/*
 * void pie_c32_pack_bitrev_s16(
 *     const i32 *src,        // a2: n_complex x Complex32
 *     i16       *dst,        // a3: n_complex x [re, im] (i16)
 *     u32        n_complex,  // a4: N (64..1024)
 *     const u16 *rev_bytes,  // a5: N x u16 pre-scaled destination byte offsets (rev * 4)
 *     i32        shift,      // a6: >0 = right-shift, <0 = left-shift (-shift), 0 = none
 *     u32        inverse     // a7: 0 = forward, 1 = conjugate im
 * );
 * Fused bit-reversal + shift + Complex32->i16 pack in ~10 cycles/sample (zero inner branches!).
 */
    .align 4
    .global pie_c32_pack_bitrev_s16
    .type   pie_c32_pack_bitrev_s16,@function
pie_c32_pack_bitrev_s16:
    entry         a1, 32
    bnez.n        a7, .Lpk_inv
    bltz          a6, .Lpk_fwd_lsh

    /* Forward, right-shift (includes shift == 0) */
    ssr           a6
    loopnez       a4, .Lpk_fr_end
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    addi.n        a2, a2, 8
    l16ui         a10, a5, 0
    addi.n        a5, a5, 2
    sra           a8, a8
    sra           a9, a9
    add.n         a10, a3, a10
    s16i          a8, a10, 0
    s16i          a9, a10, 2
.Lpk_fr_end:
    retw.n

.Lpk_fwd_lsh:
    neg           a6, a6
    ssl           a6
    loopnez       a4, .Lpk_fl_end
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    addi.n        a2, a2, 8
    l16ui         a10, a5, 0
    addi.n        a5, a5, 2
    sll           a8, a8
    sll           a9, a9
    add.n         a10, a3, a10
    s16i          a8, a10, 0
    s16i          a9, a10, 2
.Lpk_fl_end:
    retw.n

.Lpk_inv:
    bltz          a6, .Lpk_inv_lsh
    ssr           a6
    loopnez       a4, .Lpk_ir_end
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    addi.n        a2, a2, 8
    l16ui         a10, a5, 0
    addi.n        a5, a5, 2
    sra           a8, a8
    sra           a9, a9
    neg           a9, a9
    add.n         a10, a3, a10
    s16i          a8, a10, 0
    s16i          a9, a10, 2
.Lpk_ir_end:
    retw.n

.Lpk_inv_lsh:
    neg           a6, a6
    ssl           a6
    loopnez       a4, .Lpk_il_end
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    addi.n        a2, a2, 8
    l16ui         a10, a5, 0
    addi.n        a5, a5, 2
    sll           a8, a8
    sll           a9, a9
    neg           a9, a9
    add.n         a10, a3, a10
    s16i          a8, a10, 0
    s16i          a9, a10, 2
.Lpk_il_end:
    retw.n
    .size   pie_c32_pack_bitrev_s16, .-pie_c32_pack_bitrev_s16

/*
 * void pie_s16_unpack_c32(
 *     const i16 *src,        // a2: n_complex x [re, im] (i16)
 *     i32       *dst,        // a3: n_complex x Complex32
 *     u32        n_complex,  // a4
 *     u32        down_shift, // a5: >= 0 right-shift with rounding
 *     u32        inverse     // a6: 0 = forward, 1 = conjugate im
 * );
 * Fast-path (down_shift == 0, inverse == 0): 6 cycles/complex sample!
 */
    .align 4
    .global pie_s16_unpack_c32
    .type   pie_s16_unpack_c32,@function
pie_s16_unpack_c32:
    entry         a1, 32
    bnez.n        a6, .Lup_inv
    bnez.n        a5, .Lup_fwd_sh

    loopnez       a4, .Lup_f0_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    s32i.n        a8, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
.Lup_f0_end:
    retw.n

.Lup_fwd_sh:
    addi.n        a7, a5, -1
    movi.n        a10, 1
    ssl           a7
    sll           a10, a10          /* round = 1 << (down_shift - 1) */
    ssr           a5
    loopnez       a4, .Lup_fs_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    add.n         a8, a8, a10
    add.n         a9, a9, a10
    sra           a8, a8
    sra           a9, a9
    s32i.n        a8, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
.Lup_fs_end:
    retw.n

.Lup_inv:
    bnez.n        a5, .Lup_inv_sh
    loopnez       a4, .Lup_i0_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    neg           a9, a9
    s32i.n        a8, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
.Lup_i0_end:
    retw.n

.Lup_inv_sh:
    addi.n        a7, a5, -1
    movi.n        a10, 1
    ssl           a7
    sll           a10, a10
    ssr           a5
    loopnez       a4, .Lup_is_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    neg           a9, a9
    add.n         a8, a8, a10
    add.n         a9, a9, a10
    sra           a8, a8
    sra           a9, a9
    s32i.n        a8, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
.Lup_is_end:
    retw.n
    .size   pie_s16_unpack_c32, .-pie_s16_unpack_c32

/*
 * void pie_vadds_s8_aligned(i8 *acc, const i8 *inc, u32 n_vecs16)
 * 128-bit PIE saturating Chase-Combining HARQ LLR addition: 16 i8 LLRs / 3 cycles!
 * Both `acc` and `inc` MUST be 16-byte aligned; `n_vecs16 >= 1`.
 */
    .align 4
    .global pie_vadds_s8_aligned
    .type   pie_vadds_s8_aligned,@function
pie_vadds_s8_aligned:
    entry         a1, 32
    loopnez       a4, .Lva8_end
    ee.vld.128.ip q0, a2, 0
    ee.vld.128.ip q1, a3, 16
    ee.vadds.s8   q0, q0, q1
    ee.vst.128.ip q0, a2, 16
.Lva8_end:
    retw.n
    .size   pie_vadds_s8_aligned, .-pie_vadds_s8_aligned

/*
 * u32 pie_dechirp_s16_peak(
 *     const i16 *chips,      // a2: n_complex x [re, im] (i16)
 *     const i16 *ref_chirp,  // a3: n_complex x [re, im] (i16 Q15)
 *     i16       *out_lin,    // a4: n_complex x [re, im] (i16, linear order, 16-byte aligned)
 *     u32        n_complex   // a5: N (64..=1024)
 * );
 * Computes `out[i] = (chips[i] * ref_chirp[i] + 16384) >> 15` in IRAM and returns peak |re|,|im|.
 * Uses 32-bit hardware multiplies (zero branches, ~10 cycles/sample -> 21 us for SF9 M=512!).
 */
    .align 4
    .global pie_dechirp_s16_peak
    .type   pie_dechirp_s16_peak,@function
pie_dechirp_s16_peak:
    entry         a1, 32
    movi.n        a6, 0             /* peak = 0 */
    movi          a12, 16384        /* rounding bias */
    loopnez       a5, .Ldc_end
    l16si         a7, a2, 0         /* xr */
    l16si         a8, a2, 2         /* xi */
    addi.n        a2, a2, 4
    l16si         a9, a3, 0         /* cr */
    l16si         a10, a3, 2        /* ci */
    addi.n        a3, a3, 4
    mull          a11, a7, a9       /* xr * cr */
    mull          a13, a8, a10      /* xi * ci */
    sub           a11, a11, a13
    add.n         a11, a11, a12
    srai          a11, a11, 15      /* re */
    mull          a14, a7, a10      /* xr * ci */
    mull          a15, a8, a9       /* xi * cr */
    add.n         a14, a14, a15
    add.n         a14, a14, a12
    srai          a14, a14, 15      /* im */
    s16i          a11, a4, 0
    s16i          a14, a4, 2
    addi.n        a4, a4, 4
    abs           a11, a11
    abs           a14, a14
    max           a6, a6, a11
    max           a6, a6, a14
.Ldc_end:
    mov.n         a2, a6
    retw.n
    .size   pie_dechirp_s16_peak, .-pie_dechirp_s16_peak

/*
 * void pie_s16_bitrev_scale(
 *     const i16 *src,        // a2: n_complex x [re, im] (i16 linear)
 *     i16       *dst,        // a3: n_complex x [re, im] (i16 bit-reversed, 16-byte aligned)
 *     u32        n_complex,  // a4
 *     const u16 *rev_bytes,  // a5: n_complex x u16 byte offsets (rev * 4)
 *     i32        shift       // a6: >0 = right-shift, <0 = left-shift (-shift), 0 = copy
 * );
 */
    .align 4
    .global pie_s16_bitrev_scale
    .type   pie_s16_bitrev_scale,@function
pie_s16_bitrev_scale:
    entry         a1, 32
    bltz          a6, .Lsbr_lsh
    ssr           a6
    loopnez       a4, .Lsbr_r_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    l16ui         a10, a5, 0
    addi.n        a5, a5, 2
    sra           a8, a8
    sra           a9, a9
    add.n         a10, a3, a10
    s16i          a8, a10, 0
    s16i          a9, a10, 2
.Lsbr_r_end:
    retw.n

.Lsbr_lsh:
    neg           a6, a6
    ssl           a6
    loopnez       a4, .Lsbr_l_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    l16ui         a10, a5, 0
    addi.n        a5, a5, 2
    sll           a8, a8
    sll           a9, a9
    add.n         a10, a3, a10
    s16i          a8, a10, 0
    s16i          a9, a10, 2
.Lsbr_l_end:
    retw.n
    .size   pie_s16_bitrev_scale, .-pie_s16_bitrev_scale

/*
 * void pie_s16_unpack_mag_peak(
 *     const i16 *src,        // a2: n_complex x [re, im] (i16)
 *     i32       *dst_c32,    // a3: n_complex x Complex32
 *     u32        n_complex,  // a4
 *     u32        down_shift, // a5: >= 0 right-shift with rounding
 *     u32       *out_stats   // a6: [peak_bin, peak_mag_u32, total_lo_u32, total_hi_u32]
 * );
 * Unpacks i16 -> Complex32 AND computes exact `re^2 + im^2` peak & 64-bit total energy
 * using pure 32-bit `mull` in IRAM (~10 cycles/sample -> 21 us for SF9 M=512!).
 */
    .align 4
    .global pie_s16_unpack_mag_peak
    .type   pie_s16_unpack_mag_peak,@function
pie_s16_unpack_mag_peak:
    entry         a1, 32
    movi.n        a7, 0             /* peak_bin */
    movi.n        a11, 0            /* peak_mag (u32, fits since 2 * 32767^2 < 2^31) */
    movi.n        a12, 0            /* total_lo */
    movi.n        a13, 0            /* total_hi */
    movi.n        a14, 0            /* bin index k */
    bnez.n        a5, .Lmp_sh

    loopnez       a4, .Lmp_0_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    s32i.n        a8, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
    mull          a8, a8, a8
    mull          a9, a9, a9
    add.n         a8, a8, a9        /* mag_sq (u32 <= 2,147,352,578) */
    add.n         a15, a12, a8
    bgeu          a15, a12, .Lmp_0_nc
    addi.n        a13, a13, 1       /* carry to total_hi */
.Lmp_0_nc:
    mov.n         a12, a15
    bgeu          a11, a8, .Lmp_0_np
    mov.n         a11, a8
    mov.n         a7, a14
.Lmp_0_np:
    addi.n        a14, a14, 1
.Lmp_0_end:
    j             .Lmp_done

.Lmp_sh:
    addi.n        a10, a5, -1
    movi.n        a15, 1
    ssl           a10
    sll           a15, a15          /* round = 1 << (down_shift - 1) */
    s32i.n        a15, a1, 0        /* save round on stack */
    ssr           a5
    loopnez       a4, .Lmp_s_end
    l16si         a8, a2, 0
    l16si         a9, a2, 2
    addi.n        a2, a2, 4
    l32i.n        a10, a1, 0
    add.n         a8, a8, a10
    add.n         a9, a9, a10
    sra           a8, a8
    sra           a9, a9
    s32i.n        a8, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
    mull          a8, a8, a8
    mull          a9, a9, a9
    add.n         a8, a8, a9
    add.n         a15, a12, a8
    bgeu          a15, a12, .Lmp_s_nc
    addi.n        a13, a13, 1
.Lmp_s_nc:
    mov.n         a12, a15
    bgeu          a11, a8, .Lmp_s_np
    mov.n         a11, a8
    mov.n         a7, a14
.Lmp_s_np:
    addi.n        a14, a14, 1
.Lmp_s_end:

.Lmp_done:
    s32i.n        a7, a6, 0         /* peak_bin */
    s32i.n        a11, a6, 4        /* peak_mag */
    s32i.n        a12, a6, 8        /* total_lo */
    s32i.n        a13, a6, 12       /* total_hi */
    retw.n
    .size   pie_s16_unpack_mag_peak, .-pie_s16_unpack_mag_peak

/*
 * void pie_viterbi_k7_i8_run(
 *     const i8  *l_pairs,  // a2: `steps * 2` x i8 ([l0, l1] pre-scaled to [-15..+15])
 *     u32        steps,    // a3: number of trellis steps (`data_bits + 6`)
 *     u64       *surv_out, // a4: `steps` x u64 survivor bitmasks
 *     i8        *pm_buf,   // a5: 128 x i8 (16-byte aligned: pm_a[0..64], pm_b[64..128])
 *     const i8  *tables    // a6: 80 x i8 in DRAM (.data): mask16 | sgn0[0..16] | sgn1[0..16] | sgn0[16..32] | sgn1[16..32]
 * );
 *
 * 16-wide i8 saturating K=7 64-state soft-decision Viterbi decoder for ESP32-S3 PIE:
 * - Processes 16 butterflies per PIE instruction (`ee.vadds.s8/vsubs.s8/vmax.s8/vcmp.gt.s8/vzip.8`)
 * - Entire 64-state trellis completes in two 16-wide chunks per bit
 * - Register-only global-max renormalization every 4 steps prevents path-metric saturation
 * - Tables reside in DRAM (`.data`) for 1-cycle zero-miss vector loads
 */
    .align 4
    .global pie_viterbi_k7_i8_run
    .type   pie_viterbi_k7_i8_run,@function
pie_viterbi_k7_i8_run:
    entry         a1, 32
    mov.n         a10, a6           /* tables ptr (register-resident!) */
    movi.n        a8, 0             /* step = 0 (register-resident!) */
    mov.n         a9, a3            /* steps limit (register-resident!) */

    mov.n         a13, a5           /* cur_pm = pm_buf + 0 */
    addi          a14, a5, 64       /* nxt_pm = pm_buf + 64 */

.Lv8_loop:
    bgeu          a8, a9, .Lv8_done

    /* Broadcast 16x l0 -> q6, 16x l1 -> q7; advance a2 by 2 bytes */
    ee.vldbc.8.ip q6, a2, 1
    ee.vldbc.8.ip q7, a2, 1

    mov.n         a5, a13           /* cur_lo = cur_pm + 0 */
    addi          a7, a13, 32       /* cur_hi = cur_pm + 32 */
    mov.n         a15, a14          /* nxt_out = nxt_pm */
    addi          a3, a10, 16       /* sgn table ptr */

    /* ========== Chunk 0: butterflies 0..16 -> states 0..32 (stall-free schedule!) ========== */
    ee.vld.128.ip q0, a3, 16        /* sgn0[0..16] */
    ee.vld.128.ip q1, a3, 16        /* sgn1[0..16] */
    ee.xorq       q2, q6, q0
    ee.xorq       q3, q7, q1
    ee.vsubs.s8   q2, q2, q0        /* ±l0 */
    ee.vsubs.s8   q3, q3, q1        /* ±l1 */
    ee.vld.128.ip q0, a5, 16        /* preload pm_lo[0..16] */
    ee.vld.128.ip q1, a7, 16        /* preload pm_hi[0..16] */
    ee.vadds.s8   q2, q2, q3        /* q2 = bm[0..16] */

    ee.vadds.s8   q3, q0, q2        /* c0_p0 */
    ee.vsubs.s8   q4, q1, q2        /* c0_p1 */
    ee.vsubs.s8   q0, q0, q2        /* c1_p0 */
    ee.vadds.s8   q1, q1, q2        /* c1_p1 */
    ee.vmax.s8    q5, q3, q4        /* out_even */
    ee.vmax.s8    q2, q0, q1        /* out_odd */
    ee.vcmp.gt.s8 q3, q4, q3        /* surv_even */
    ee.vcmp.gt.s8 q4, q1, q0        /* surv_odd */
    ee.vzip.8     q5, q2            /* interleave metrics */
    ee.vzip.8     q3, q4            /* interleave surv[0..16], surv[16..32] */
    ee.vld.128.ip q0, a10, 0        /* MASK_A */
    ee.vst.128.ip q5, a15, 16       /* nxt[0..16] */
    ee.vst.128.ip q2, a15, 16       /* nxt[16..32] */

    /* Interleave Chunk 0 7-op survivor pack with Chunk 1 bm + pm loads (ZERO RAW stalls!) */
    ee.vld.128.ip q1, a3, 16        /* Chunk 1 sgn0[16..32] */
    ee.vld.128.ip q5, a3, 16        /* Chunk 1 sgn1[16..32] */
    ee.andq       q3, q3, q0        /* mask surv[0..16] */
    ee.andq       q4, q4, q0        /* mask surv[16..32] */
    ee.xorq       q2, q6, q1        /* Chunk 1 ±l0 start */
    ee.vunzip.8   q3, q4            /* pack stage 1 */
    ee.xorq       q0, q7, q5        /* Chunk 1 ±l1 start */
    ee.orq        q3, q3, q4        /* pack stage 1 or */
    ee.vsubs.s8   q2, q2, q1        /* Chunk 1 ±l0 finish */
    ee.vunzip.8   q3, q4            /* pack stage 2 */
    ee.vsubs.s8   q0, q0, q5        /* Chunk 1 ±l1 finish */
    ee.orq        q3, q3, q4        /* pack stage 2 or */
    ee.vadds.s8   q2, q2, q0        /* Chunk 1 bm[16..32] READY in q2! */
    ee.vunzip.8   q3, q4            /* pack stage 3 */
    ee.vld.128.ip q0, a5, 16        /* Chunk 1 pm_lo[16..32] */
    ee.orq        q3, q3, q4        /* pack stage 3 or -> surv_lo READY! */
    ee.vld.128.ip q1, a7, 16        /* Chunk 1 pm_hi[16..32] */
    ee.movi.32.a  q3, a6, 0

    /* ========== Chunk 1: butterflies 16..32 -> states 32..64 (bm=q2, pm=q0/q1!) ========== */
    ee.vadds.s8   q3, q0, q2        /* c0_p0 */
    ee.vsubs.s8   q4, q1, q2        /* c0_p1 */
    s32i.n        a6, a4, 0         /* store surv_out->lo while ACS runs */
    ee.vsubs.s8   q0, q0, q2        /* c1_p0 */
    ee.vadds.s8   q1, q1, q2        /* c1_p1 */
    ee.vmax.s8    q5, q3, q4        /* out_even */
    ee.vmax.s8    q2, q0, q1        /* out_odd */
    ee.vcmp.gt.s8 q3, q4, q3        /* surv_even */
    ee.vcmp.gt.s8 q4, q1, q0        /* surv_odd */
    ee.vzip.8     q5, q2            /* interleave metrics */
    ee.vzip.8     q3, q4            /* interleave surv[32..48], surv[48..64] */
    ee.vld.128.ip q0, a10, 0        /* MASK_A */
    ee.vst.128.ip q5, a15, 16       /* nxt[32..48] */
    ee.vst.128.ip q2, a15, 16       /* nxt[48..64] */

    ee.andq       q3, q3, q0
    ee.andq       q4, q4, q0
    /* Swap cur_pm (a13) <-> nxt_pm (a14) & bump step while packing surv_hi! */
    mov.n         a11, a13
    mov.n         a13, a14
    mov.n         a14, a11
    ee.vunzip.8   q3, q4
    addi.n        a8, a8, 1
    ee.orq        q3, q3, q4
    extui         a11, a8, 0, 2
    ee.vunzip.8   q3, q4
    ee.orq        q3, q3, q4
    ee.vunzip.8   q3, q4
    ee.orq        q3, q3, q4
    ee.movi.32.a  q3, a6, 0
    s32i.n        a6, a4, 4         /* surv_out->hi */
    addi.n        a4, a4, 8

    bnez.n        a11, .Lv8_loop

    /* Exact global-max renorm across all 64 i8 states every 4 steps (4*30=120<127)! */
    mov.n         a5, a13
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a5, 16
    ee.vld.128.ip q2, a5, 16
    ee.vld.128.ip q3, a5, -48       /* a5 restored to cur_pm! */
    ee.vmax.s8    q4, q0, q1
    ee.vmax.s8    q5, q2, q3
    ee.vmax.s8    q4, q4, q5        /* 16 lane maxes */
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5        /* 8 lane maxes (replicated x2) */
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5        /* 4 lane maxes (replicated x4) */
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5        /* 2 lane maxes (replicated x8) */
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5        /* ALL 16 lanes == exact global max! */
    ee.vsubs.s8   q0, q0, q4
    ee.vsubs.s8   q1, q1, q4
    ee.vsubs.s8   q2, q2, q4
    ee.vsubs.s8   q3, q3, q4
    ee.vst.128.ip q0, a5, 16
    ee.vst.128.ip q1, a5, 16
    ee.vst.128.ip q2, a5, 16
    ee.vst.128.ip q3, a5, 16
    j             .Lv8_loop

.Lv8_done:
    retw.n
    .size   pie_viterbi_k7_i8_run, .-pie_viterbi_k7_i8_run

/*
 * u32 pie_viterbi_tb_emit_bytes(
 *     const u64 *surv_last,      // a2: &survivors[hist_len - 1] (walks backwards by 8 B/step)
 *     u32        state,          // a3: initial Viterbi state (0..63)
 *     u32        converge_steps, // a4: traceback convergence steps before emitting
 *     u32        emit_bytes,     // a5: whole bytes to emit (8 steps per byte, backwards)
 *     u8        *out_end         // a6: one-past-end output byte pointer (writes out_end[-1], ...)
 * );
 * Zero-branch IRAM ASM K=7 Viterbi traceback (~10 cycles/step vs ~30 cycles/step scalar Rust).
 */
    .align 4
    .global pie_viterbi_tb_emit_bytes
    .type   pie_viterbi_tb_emit_bytes,@function
pie_viterbi_tb_emit_bytes:
    entry         a1, 32
    beqz.n        a4, .Lvtb_emit_check
    loopnez       a4, .Lvtb_emit_check
    extui         a8, a3, 5, 1
    addx4         a8, a8, a2
    l32i.n        a8, a8, 0
    ssr           a3
    srl           a8, a8
    extui         a8, a8, 0, 1
    srli          a3, a3, 1
    slli          a8, a8, 5
    or            a3, a3, a8
    addi          a2, a2, -8
.Lvtb_emit_check:
    beqz.n        a5, .Lvtb_done
.Lvtb_byte_loop:
    movi.n        a10, 0
    movi.n        a11, 8
    loopnez       a11, .Lvtb_store_byte
    extui         a9, a3, 0, 1
    srli          a10, a10, 1
    slli          a9, a9, 7
    or            a10, a10, a9
    extui         a8, a3, 5, 1
    addx4         a8, a8, a2
    l32i.n        a8, a8, 0
    ssr           a3
    srl           a8, a8
    extui         a8, a8, 0, 1
    srli          a3, a3, 1
    slli          a8, a8, 5
    or            a3, a3, a8
    addi          a2, a2, -8
.Lvtb_store_byte:
    addi          a6, a6, -1
    s8i           a10, a6, 0
    addi          a5, a5, -1
    bnez.n        a5, .Lvtb_byte_loop
.Lvtb_done:
    mov.n         a2, a3
    retw.n
    .size   pie_viterbi_tb_emit_bytes, .-pie_viterbi_tb_emit_bytes

/*
 * u32 pie_max_abs_s8_aligned(const i8 *src, u32 n_vecs16);
 * 16-wide 128-bit PIE SIMD max(|src[i]|) scan over `n_vecs16 * 16` aligned i8s (~3 cycles/16 B).
 */
    .align 4
    .global pie_max_abs_s8_aligned
    .type   pie_max_abs_s8_aligned,@function
pie_max_abs_s8_aligned:
    entry         a1, 32
    beqz.n        a3, .Lmas_zero
    ee.vld.128.ip q0, a2, 16
    ee.orq        q1, q0, q0
    addi          a3, a3, -1
    beqz.n        a3, .Lmas_reduce
    loopnez       a3, .Lmas_reduce
    ee.vld.128.ip q2, a2, 16
    ee.vmax.s8    q0, q0, q2
    ee.vmin.s8    q1, q1, q2
.Lmas_reduce:
    ee.orq        q2, q0, q0
    ee.vunzip.8   q0, q2
    ee.vmax.s8    q0, q0, q2
    ee.orq        q2, q0, q0
    ee.vunzip.8   q0, q2
    ee.vmax.s8    q0, q0, q2
    ee.orq        q2, q0, q0
    ee.vunzip.8   q0, q2
    ee.vmax.s8    q0, q0, q2
    ee.orq        q2, q0, q0
    ee.vunzip.8   q0, q2
    ee.vmax.s8    q0, q0, q2
    ee.movi.32.a  q0, a4, 0
    sext          a4, a4, 7

    ee.orq        q2, q1, q1
    ee.vunzip.8   q1, q2
    ee.vmin.s8    q1, q1, q2
    ee.orq        q2, q1, q1
    ee.vunzip.8   q1, q2
    ee.vmin.s8    q1, q1, q2
    ee.orq        q2, q1, q1
    ee.vunzip.8   q1, q2
    ee.vmin.s8    q1, q1, q2
    ee.orq        q2, q1, q1
    ee.vunzip.8   q1, q2
    ee.vmin.s8    q1, q1, q2
    ee.movi.32.a  q1, a5, 0
    sext          a5, a5, 7

    abs           a4, a4
    abs           a5, a5
    max           a2, a4, a5
    retw.n
.Lmas_zero:
    movi.n        a2, 0
    retw.n
    .size   pie_max_abs_s8_aligned, .-pie_max_abs_s8_aligned

/*
 * i32 pie_atan2_q32(i32 y, i32 x, const i32 *atan_tbl16);
 * Branchless 16-iteration CORDIC atan2(y, x) in IRAM (~90 bytes vs 1,770 B unrolled Rust).
 * Precondition: |x|, |y| <= 2^28 so CORDIC growth (< 1.65x) never overflows signed i32.
 */
    .align 4
    .global pie_atan2_q32
    .type   pie_atan2_q32,@function
pie_atan2_q32:
    entry         a1, 32
    movi.n        a5, 0             /* ang = 0 */
    bgez          a3, .Latan_loop_prep
    bltz          a2, .Latan_q3
    mov.n         a6, a2
    neg           a2, a3
    mov.n         a3, a6
    movi.n        a5, 1
    slli          a5, a5, 30
    j             .Latan_loop_prep
.Latan_q3:
    neg           a6, a2
    mov.n         a2, a3
    mov.n         a3, a6
    movi.n        a5, -1
    slli          a5, a5, 30
.Latan_loop_prep:
    movi.n        a7, 0             /* i = 0 */
    movi          a8, 16
    loopnez       a8, .Latan_done
    ssr           a7
    sra           a9, a3            /* dx = x >> i */
    sra           a10, a2           /* dy = y >> i */
    l32i.n        a11, a4, 0        /* step_ang = tbl[i] */
    neg           a6, a2            /* a6 < 0 iff y > 0 */
    add           a12, a3, a10
    sub           a3, a3, a10
    movltz        a3, a12, a6
    sub           a12, a2, a9
    add           a2, a2, a9
    movltz        a2, a12, a6
    add           a12, a5, a11
    sub           a5, a5, a11
    movltz        a5, a12, a6
    addi.n        a4, a4, 4
    addi.n        a7, a7, 1
.Latan_done:
    mov.n         a2, a5
    retw.n
    .size   pie_atan2_q32, .-pie_atan2_q32

/*
 * void pie_cmul_vec_s16(const i16 *a, const i16 *b, i16 *out, u32 n_vecs4, u32 sar)
 * 128-bit PIE vectorized complex multiplication (`out[i] = (a[i] * b[i]) >> sar`):
 * 4 complex Q15 multiplies / 5 cycles! Used for 48-carrier OFDM ZF equalization (12 vecs = 0.25 us!).
 */
    .align 4
    .global pie_cmul_vec_s16
    .type   pie_cmul_vec_s16,@function
pie_cmul_vec_s16:
    entry         a1, 32
    wsr.sar       a6
    loopnez       a5, .Lcmv_end
    ee.vld.128.ip q0, a2, 16
    ee.vld.128.ip q1, a3, 16
    ee.cmul.s16   q2, q0, q1, 0
    ee.cmul.s16   q2, q0, q1, 1
    ee.vst.128.ip q2, a4, 16
.Lcmv_end:
    retw.n
    .size   pie_cmul_vec_s16, .-pie_cmul_vec_s16

/*
 * void pie_fm_demod_quad_iq10_d1(
 *     const u32 *words, // a2: `n_out + 1` packed Espressif iq10 words `(I << 10) | Q`
 *     i16       *out,   // a3: `n_out` Q12 FM discriminator outputs
 *     u32        n_out, // a4: number of FM samples (`nf - 1`)
 *     i32        dc_re, // a5: DC I offset
 *     i32        dc_im, // a6: DC Q offset
 *     u32        sh     // a7: right-shift for auto-gain normalization (`|out| <= 6144 < 32767`)
 * );
 * 2x-unrolled zero-overhead hardware-loop IRAM quadrature FM discriminator (~10 cycles/sample).
 */
    .align 4
    .global pie_fm_demod_quad_iq10_d1
    .type   pie_fm_demod_quad_iq10_d1,@function
pie_fm_demod_quad_iq10_d1:
    entry         a1, 32
    ssr           a7
    l32i.n        a9, a2, 0
    addi.n        a2, a2, 4
    sext          a14, a9, 9        /* prev_q = sign_ext_10(w[0] & 0x3FF) */
    srli          a13, a9, 10
    sext          a13, a13, 9       /* prev_i = sign_ext_10((w[0] >> 10) & 0x3FF) */
    sub           a13, a13, a5      /* prev_i -= dc_re */
    sub           a14, a14, a6      /* prev_q -= dc_im */

    srli          a15, a4, 1        /* pairs = n_out / 2 */
    beqz.n        a15, .Lfmd1_tail
    loopnez       a15, .Lfmd1_tail
    l32i.n        a9, a2, 0         /* w0 */
    l32i.n        a8, a2, 4         /* w1 */
    addi.n        a2, a2, 8
    sext          a10, a9, 9        /* bq0 */
    srli          a9, a9, 10
    sext          a9, a9, 9         /* bi0 */
    sub           a9, a9, a5
    sub           a10, a10, a6
    mull          a11, a10, a13     /* bq0 * prev_i */
    mull          a12, a9, a14      /* bi0 * prev_q */
    sext          a14, a8, 9        /* bq1 (overlaps mull latency) */
    srli          a13, a8, 10
    sext          a13, a13, 9       /* bi1 */
    sub           a11, a11, a12
    sra           a11, a11
    s16i          a11, a3, 0        /* out[0] */
    sub           a13, a13, a5
    sub           a14, a14, a6
    mull          a11, a14, a9      /* bq1 * bi0 */
    mull          a12, a13, a10     /* bi1 * bq0 */
    sub           a11, a11, a12
    sra           a11, a11
    s16i          a11, a3, 2        /* out[1] */
    addi.n        a3, a3, 4
.Lfmd1_tail:
    bbci          a4, 0, .Lfmd1_done
    l32i.n        a9, a2, 0
    sext          a10, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    sub           a9, a9, a5
    sub           a10, a10, a6
    mull          a11, a10, a13
    mull          a12, a9, a14
    sub           a11, a11, a12
    sra           a11, a11
    s16i          a11, a3, 0
.Lfmd1_done:
    retw.n
    .size   pie_fm_demod_quad_iq10_d1, .-pie_fm_demod_quad_iq10_d1

/*
 * void pie_fm_demod_quad_lpf3_iq10_d1(
 *     const u32 *words, // a2: `n_out + 3` packed Espressif iq10 words `(I << 10) | Q`
 *     i16       *out,   // a3: `n_out` Q12 FM discriminator outputs
 *     u32        n_out, // a4: number of FM samples (`nf - 3`)
 *     i32        dc_re, // a5: DC I offset
 *     i32        dc_im, // a6: DC Q offset
 *     u32        sh     // a7: right-shift for auto-gain normalization (`|out| <= 6144 < 32767`)
 * );
 * Zero-overhead hardware-loop IRAM 3-tap `[1, 2, 1]/4` pre-discriminator complex LPF +
 * quadrature FM discriminator for `MSK-4M` (`decim == 1`, ~25 cycles/sample, zero register spills).
 */
    .align 4
    .global pie_fm_demod_quad_lpf3_iq10_d1
    .type   pie_fm_demod_quad_lpf3_iq10_d1,@function
pie_fm_demod_quad_lpf3_iq10_d1:
    entry         a1, 32
    beqz.n        a4, .Lfmlpf_done
    ssr           a7
    l32i.n        a13, a2, 0        /* w0 -> b2_i (a7), b2_q (a8) */
    sext          a8, a13, 9
    srli          a7, a13, 10
    sext          a7, a7, 9
    sub           a7, a7, a5
    sub           a8, a8, a6

    l32i.n        a13, a2, 4        /* w1 -> b1_i (a9), b1_q (a10) */
    sext          a10, a13, 9
    srli          a9, a13, 10
    sext          a9, a9, 9
    sub           a9, a9, a5
    sub           a10, a10, a6

    l32i.n        a13, a2, 8        /* w2 -> b0_i (a13), b0_q (a14) */
    addi.n        a2, a2, 12
    sext          a14, a13, 9
    srli          a13, a13, 10
    sext          a13, a13, 9
    sub           a13, a13, a5
    sub           a14, a14, a6
    addx2         a11, a9, a7       /* 2*b1_i + b2_i */
    add.n         a11, a11, a13     /* + b0_i */
    srai          a11, a11, 2       /* prev_re */
    addx2         a12, a10, a8      /* 2*b1_q + b2_q */
    add.n         a12, a12, a14     /* + b0_q */
    srai          a12, a12, 2       /* prev_im */
    mov.n         a7, a9            /* b2_i = b1_i */
    mov.n         a8, a10           /* b2_q = b1_q */
    mov.n         a9, a13           /* b1_i = b0_i */
    mov.n         a10, a14          /* b1_q = b0_q */

    loopnez       a4, .Lfmlpf_done
    l32i.n        a13, a2, 0
    addi.n        a2, a2, 4
    sext          a14, a13, 9
    srli          a13, a13, 10
    sext          a13, a13, 9
    sub           a13, a13, a5      /* bi */
    sub           a14, a14, a6      /* bq */
    addx2         a15, a9, a7       /* 2*b1_i + b2_i */
    add.n         a15, a15, a13     /* + bi */
    srai          a15, a15, 2       /* filt_re */
    addx2         a4, a10, a8       /* 2*b1_q + b2_q (a4 free inside loopnez) */
    add.n         a4, a4, a14       /* + bq */
    srai          a4, a4, 2         /* filt_im */
    mov.n         a7, a9
    mov.n         a8, a10
    mov.n         a9, a13
    mov.n         a10, a14
    mull          a13, a4, a11      /* filt_im * prev_re */
    mull          a14, a15, a12     /* filt_re * prev_im */
    mov.n         a11, a15          /* prev_re = filt_re (hides mull latency) */
    mov.n         a12, a4           /* prev_im = filt_im */
    sub           a13, a13, a14     /* cross */
    sra           a13, a13          /* cross >> sh */
    s16i          a13, a3, 0
    addi.n        a3, a3, 2
.Lfmlpf_done:
    retw.n
    .size   pie_fm_demod_quad_lpf3_iq10_d1, .-pie_fm_demod_quad_lpf3_iq10_d1

/*
 * i32 pie_msk4m_find_sync(
 *     u32        n_steps,  // a2: number of shift positions to test
 *     u32        sh_init,  // a3: initial 31-bit shift register
 *     i32        thr4,     // a4: 4 * thr
 *     u32        sync,     // a5: 32-bit sync word
 *     const i16 *prev_ptr  // a6: &fm[ph + (start_bit + 31) * 4 - 1]
 * );
 * Branchless 3-tap matched-filter (`fm[i-1] + 2*fm[i] + fm[i+1] > thr4`) IRAM sync scanner.
 * Returns `(step << 1) | inv_flag` on <= 1 bit match, or `-1` if not found.
 */
    .align 4
    .global pie_msk4m_find_sync
    .type   pie_msk4m_find_sync,@function
pie_msk4m_find_sync:
    entry         a1, 32
    beqz.n        a2, .Lms_none
    movi.n        a7, -1
    xor           a7, a5, a7        /* inv_sync = !sync */
    movi.n        a8, 0             /* step = 0 */

    loopnez       a2, .Lms_none
    l16si         a9, a6, 0         /* prev */
    l16si         a10, a6, 2        /* cur */
    l16si         a11, a6, 4        /* next */
    addi.n        a6, a6, 8         /* stride = 4 i16s */
    addx2         a10, a10, a9      /* 2*cur + prev */
    add.n         a10, a10, a11     /* sum = prev + 2*cur + next */
    sub           a10, a4, a10      /* thr4 - sum (< 0 iff sum > thr4) */
    srli          a10, a10, 31      /* bit = (sum > thr4) */
    slli          a3, a3, 1
    or            a3, a3, a10       /* sh = (sh << 1) | bit */

    xor           a9, a3, a5
    addi.n        a10, a9, -1
    and           a9, a9, a10
    beqz.n        a9, .Lms_hit0

    xor           a9, a3, a7
    addi.n        a10, a9, -1
    and           a9, a9, a10
    beqz.n        a9, .Lms_hit1

    addi.n        a8, a8, 1
.Lms_none:
    movi.n        a2, -1
    retw.n
.Lms_hit0:
    slli          a2, a8, 1
    retw.n
.Lms_hit1:
    slli          a2, a8, 1
    addi.n        a2, a2, 1
    retw.n
    .size   pie_msk4m_find_sync, .-pie_msk4m_find_sync

/*
 * void pie_msk4m_slice_bytes(
 *     const i16 *prev_ptr, // a2: &fm[start_idx - 1]
 *     u8        *out,      // a3: output buffer
 *     u32        n_bytes,  // a4: byte count
 *     i32        thr4,     // a5: 4 * thr
 *     u32        inv_mask  // a6: 0x00 or 0xFF
 * );
 * Unrolled branchless 8-bit/byte 3-tap MF IRAM byte slicer (~68 cycles/byte).
 */
    .align 4
    .global pie_msk4m_slice_bytes
    .type   pie_msk4m_slice_bytes,@function
pie_msk4m_slice_bytes:
    entry         a1, 32
    beqz.n        a4, .Lmsb_done
    loopnez       a4, .Lmsb_done
    /* bit 7 (MSB) */
    l16si         a9, a2, 0
    l16si         a10, a2, 2
    l16si         a11, a2, 4
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a7, a10, 31
    /* bit 6 */
    l16si         a9, a2, 8
    l16si         a10, a2, 10
    l16si         a11, a2, 12
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10
    /* bit 5 */
    l16si         a9, a2, 16
    l16si         a10, a2, 18
    l16si         a11, a2, 20
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10
    /* bit 4 */
    l16si         a9, a2, 24
    l16si         a10, a2, 26
    l16si         a11, a2, 28
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10
    /* bit 3 */
    l16si         a9, a2, 32
    l16si         a10, a2, 34
    l16si         a11, a2, 36
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10
    /* bit 2 */
    l16si         a9, a2, 40
    l16si         a10, a2, 42
    l16si         a11, a2, 44
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10
    /* bit 1 */
    l16si         a9, a2, 48
    l16si         a10, a2, 50
    l16si         a11, a2, 52
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10
    /* bit 0 (LSB) */
    l16si         a9, a2, 56
    l16si         a10, a2, 58
    l16si         a11, a2, 60
    addx2         a10, a10, a9
    add.n         a10, a10, a11
    sub           a10, a5, a10
    srli          a10, a10, 31
    addx2         a7, a7, a10

    xor           a7, a7, a6
    s8i           a7, a3, 0
    addi.n        a2, a2, 64
    addi.n        a3, a3, 1
.Lmsb_done:
    retw.n
    .size   pie_msk4m_slice_bytes, .-pie_msk4m_slice_bytes

/*
 * u32 pie_read_ccount(void)
 * Reads the 240.000 MHz crystal-locked Xtensa LX7 CPU cycle counter (`4.167 ns`/cycle).
 */
    .align 4
    .global pie_read_ccount
    .type   pie_read_ccount,@function
pie_read_ccount:
    entry         a1, 32
    rsr.ccount    a2
    retw.n
    .size   pie_read_ccount, .-pie_read_ccount

/*
 * u32 pie_flip_mem_and_read_idx(volatile u32 *mem_reg, u32 next_mem, const volatile u32 *idx_reg)
 * Atomically flips `MEMORY_USE` and reads `DUMP_WRITE_INDEX` with interrupts masked (`~40 ns`)
 * so concurrent UART/timer ISRs can never preempt mid-flip and drop IQ samples.
 */
    .align 4
    .global pie_flip_mem_and_read_idx
    .type   pie_flip_mem_and_read_idx,@function
pie_flip_mem_and_read_idx:
    entry         a1, 32
    rsil          a5, 15
    s32i.n        a3, a2, 0
    memw
    l32i.n        a2, a4, 0
    wsr.ps        a5
    rsync
    retw.n
    .size   pie_flip_mem_and_read_idx, .-pie_flip_mem_and_read_idx

/*
 * u32 pie_trigger_at_ccount(u32 wait_en, u32 target_cc, volatile u32 *reg, u32 go, u32 go_trig)
 * Cycle-exact IRAM hardware trigger: arms `reg = go`, spins in a 3-cycle CCOUNT loop if
 * `wait_en != 0`, captures exact `CCOUNT`, strobes `go_trig`, and clears back to `go`.
 */
/*
 * u32 pie_trigger_at_ccount(
 *     u32  wait_en,    // a2: 0 = fire immediately, non-zero = wait until target_cc
 *     u32  target_cc,  // a3: 240 MHz CCOUNT target cycle
 *     u32 *reg,        // a4: MMIO CONTROL / TX_CONTROL register pointer
 *     u32  go,         // a5: register value without TRIGGER bit
 *     u32  go_trig     // a6: register value with TRIGGER bit set
 * );
 *
 * Uses a computed-jump 64-instruction `nop.n` sled for the final 1..=60 cycles so
 * the MMIO trigger lands on the exact single 240 MHz CPU cycle (4.17 ns precision,
 * eliminating spin-loop quantization jitter for radar ToF and synchronous capture).
 */
    .align 4
    .global pie_trigger_at_ccount
    .type   pie_trigger_at_ccount,@function
pie_trigger_at_ccount:
    entry         a1, 32
    beqz.n        a2, .Ltcc_fire
    movi.n        a8, 60
    movi.n        a9, 0
.Ltcc_wait:
    rsr.ccount    a7
    sub           a7, a3, a7        /* a7 = remaining cycles (signed) */
    blt           a8, a7, .Ltcc_wait
    bge           a9, a7, .Ltcc_fire /* already at or past target_cc (a7 <= 0) */
    movi          a8, .Ltcc_sled_end
    slli          a7, a7, 1         /* each nop.n is 2 bytes = 1 cycle */
    sub           a8, a8, a7
    jx            a8
    .begin no-transform
    .rept 64
    nop.n
    .endr
    .end no-transform
.Ltcc_sled_end:
.Ltcc_fire:
    rsr.ccount    a2
    s32i.n        a5, a4, 0
    s32i.n        a6, a4, 0
    s32i.n        a5, a4, 0
    retw.n
    .size   pie_trigger_at_ccount, .-pie_trigger_at_ccount

/*
 * void pie_iq10_unpack_hann_256_s16(
 *     const u32 *words,     // a2: 256 packed RX iq10 words `(I_10 << 10) | Q_10` (16-byte aligned)
 *     i16       *out_lin,   // a3: 256 x [re, im] i16 output (16-byte aligned, |out| <= 16384)
 *     const i16 *hann_q14,  // a4: 256 x [w, w] Q14 Hann weights in [0..16384] (16-byte aligned)
 *     const u32 *masks,     // a5: [I_mask[4] = 0x000FFC00, Q_mask[4] = 0x000003FF] (16-byte aligned)
 *     u32        dc_q15     // a6: packed `(dc_q << 6) << 16 | ((dc_i << 6) & 0xFFFF)`
 * );
 *
 * 128-bit PIE 4-wide RX iq10 unpack + DC removal + Hann windowing:
 *   I_q15 = (w & 0x000FFC00) >> 4   -> signed I_10 << 6 in lo16
 *   Q_q15 = (w & 0x000003FF) << 22  -> signed Q_10 << 6 in hi16
 *   out   = ((iq_q15 - dc_q15) * hann_q14) >> 15
 * Processes 4 complex samples in 13 cycles (~3.25 cycles/sample -> 3.5 us for 256 samples!).
 */
    .align 4
    .global pie_iq10_unpack_hann_256_s16
    .type   pie_iq10_unpack_hann_256_s16,@function
pie_iq10_unpack_hann_256_s16:
    entry         a1, 32
    ee.vld.128.ip q6, a5, 16        /* q6 = [0x000FFC00; 4] (I mask) */
    ee.vld.128.ip q7, a5, 0         /* q7 = [0x000003FF; 4] (Q mask) */
    ee.movi.32.q  q5, a6, 0
    ee.movi.32.q  q5, a6, 1
    ee.movi.32.q  q5, a6, 2
    ee.movi.32.q  q5, a6, 3         /* q5 = [dc_q15; 4] */
    movi.n        a7, 64            /* 256 / 4 = 64 128-bit vectors */
    loopnez       a7, .Liqh_end
    ee.vld.128.ip q0, a2, 16        /* 4 packed iq10 words */
    ee.vld.128.ip q3, a4, 16        /* 4 pairs of Q14 Hann weights */
    ee.andq       q1, q0, q6        /* I in [19:10] */
    ee.andq       q2, q0, q7        /* Q in [9:0] */
    ssai          4
    ee.vsr.32     q1, q1            /* I_q15 in [15:6] */
    ssai          22
    ee.vsl.32     q2, q2            /* Q_q15 in [31:22] */
    ee.orq        q0, q1, q2        /* 4 interleaved [I_q15, Q_q15] */
    ee.vsubs.s16  q0, q0, q5        /* DC subtract */
    ssai          15
    ee.vmul.s16   q0, q0, q3        /* Hann window (Q15 * Q14 >> 15 -> |out| <= 16384) */
    ee.vst.128.ip q0, a3, 16
.Liqh_end:
    retw.n
    .size   pie_iq10_unpack_hann_256_s16, .-pie_iq10_unpack_hann_256_s16

/*
 * void pie_s16_acc_mag_sq_u64(
 *     const i16 *buf,        // a2: n_complex x [re, im] (i16)
 *     u64       *bin_acc,    // a3: n_complex x u64 power accumulators
 *     u32        n_complex,  // a4
 *     u32        shift_bits  // a5: left-shift (2 * bfp_exp, 0..=24)
 * );
 * IRAM power accumulator: `bin_acc[k] += (u64)(re*re + im*im) << shift_bits` (~11 cycles/bin).
 */
    .align 4
    .global pie_s16_acc_mag_sq_u64
    .type   pie_s16_acc_mag_sq_u64,@function
pie_s16_acc_mag_sq_u64:
    entry         a1, 32
    bnez.n        a5, .Lam_sh
    loopnez       a4, .Lam_0_end
    l16si         a6, a2, 0
    l16si         a7, a2, 2
    addi.n        a2, a2, 4
    mull          a6, a6, a6
    mull          a7, a7, a7
    add.n         a6, a6, a7        /* p_lo (u32 <= 2*32767^2 < 2^31) */
    l32i.n        a8, a3, 0         /* acc_lo */
    l32i.n        a9, a3, 4         /* acc_hi */
    add.n         a10, a8, a6
    bgeu          a10, a8, .Lam_0_nc
    addi.n        a9, a9, 1
.Lam_0_nc:
    s32i.n        a10, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
.Lam_0_end:
    retw.n

.Lam_sh:
    movi.n        a11, 32
    sub           a11, a11, a5      /* rshift = 32 - shift_bits */
    loopnez       a4, .Lam_s_end
    l16si         a6, a2, 0
    l16si         a7, a2, 2
    addi.n        a2, a2, 4
    mull          a6, a6, a6
    mull          a7, a7, a7
    add.n         a6, a6, a7        /* p (u32) */
    ssl           a5
    sll           a12, a6           /* p_lo = p << shift_bits */
    ssr           a11
    srl           a13, a6           /* p_hi = p >> (32 - shift_bits) */
    l32i.n        a8, a3, 0
    l32i.n        a9, a3, 4
    add.n         a10, a8, a12
    add.n         a9, a9, a13
    bgeu          a10, a8, .Lam_s_nc
    addi.n        a9, a9, 1
.Lam_s_nc:
    s32i.n        a10, a3, 0
    s32i.n        a9, a3, 4
    addi.n        a3, a3, 8
.Lam_s_end:
    retw.n
    .size   pie_s16_acc_mag_sq_u64, .-pie_s16_acc_mag_sq_u64

/*
 * void pie_fm_demod_quad_iq10_d2(
 *     const u32 *words, // a2: `(n_out + 1) * 2` packed Espressif iq10 words
 *     i16       *out,   // a3: `n_out` Q12 FM discriminator outputs
 *     u32        n_out, // a4: number of FM samples (`nf - 1`)
 *     i32        dc_re, // a5: 2 * DC I offset
 *     i32        dc_im, // a6: 2 * DC Q offset
 *     u32        sh     // a7: right-shift for auto-gain normalization
 * );
 * Zero-overhead hardware-loop IRAM decim=2 boxcar quadrature FM demod (~17 cycles/out).
 */
    .align 4
    .global pie_fm_demod_quad_iq10_d2
    .type   pie_fm_demod_quad_iq10_d2,@function
pie_fm_demod_quad_iq10_d2:
    entry         a1, 32
    beqz.n        a4, .Lfmd2_done
    ssr           a7
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    addi.n        a2, a2, 8
    sext          a14, a8, 9
    srli          a13, a8, 10
    sext          a13, a13, 9
    sext          a11, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    add.n         a13, a13, a9
    sub           a13, a13, a5      /* prev_i */
    add.n         a14, a14, a11
    sub           a14, a14, a6      /* prev_q */

    loopnez       a4, .Lfmd2_done
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    addi.n        a2, a2, 8
    sext          a10, a8, 9
    srli          a8, a8, 10
    sext          a8, a8, 9
    sext          a11, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    add.n         a8, a8, a9
    sub           a8, a8, a5        /* bi */
    add.n         a10, a10, a11
    sub           a10, a10, a6      /* bq */
    mull          a11, a10, a13     /* bq * prev_i */
    mull          a12, a8, a14      /* bi * prev_q */
    mov.n         a13, a8
    mov.n         a14, a10
    sub           a11, a11, a12
    sra           a11, a11
    s16i          a11, a3, 0
    addi.n        a3, a3, 2
.Lfmd2_done:
    retw.n
    .size   pie_fm_demod_quad_iq10_d2, .-pie_fm_demod_quad_iq10_d2

/*
 * void pie_fm_demod_quad_iq10_d4(
 *     const u32 *words, // a2: `(n_out + 1) * 4` packed Espressif iq10 words
 *     i16       *out,   // a3: `n_out` Q12 FM discriminator outputs
 *     u32        n_out, // a4: number of FM samples (`nf - 1`)
 *     i32        dc_re, // a5: 4 * DC I offset
 *     i32        dc_im, // a6: 4 * DC Q offset
 *     u32        sh     // a7: right-shift for auto-gain normalization
 * );
 * Zero-overhead hardware-loop IRAM decim=4 boxcar quadrature FM demod (~27 cycles/out).
 */
    .align 4
    .global pie_fm_demod_quad_iq10_d4
    .type   pie_fm_demod_quad_iq10_d4,@function
pie_fm_demod_quad_iq10_d4:
    entry         a1, 32
    beqz.n        a4, .Lfmd4_done
    ssr           a7
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    sext          a14, a8, 9
    srli          a13, a8, 10
    sext          a13, a13, 9
    sext          a11, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    add.n         a13, a13, a9
    add.n         a14, a14, a11
    l32i.n        a8, a2, 8
    l32i.n        a9, a2, 12
    addi.n        a2, a2, 16
    sext          a11, a8, 9
    srli          a8, a8, 10
    sext          a8, a8, 9
    add.n         a13, a13, a8
    add.n         a14, a14, a11
    sext          a11, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    add.n         a13, a13, a9
    sub           a13, a13, a5      /* prev_i */
    add.n         a14, a14, a11
    sub           a14, a14, a6      /* prev_q */

    loopnez       a4, .Lfmd4_done
    l32i.n        a8, a2, 0
    l32i.n        a9, a2, 4
    sext          a10, a8, 9
    srli          a8, a8, 10
    sext          a8, a8, 9
    sext          a11, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    add.n         a8, a8, a9
    add.n         a10, a10, a11
    l32i.n        a12, a2, 8
    l32i.n        a9, a2, 12
    addi.n        a2, a2, 16
    sext          a11, a12, 9
    srli          a12, a12, 10
    sext          a12, a12, 9
    add.n         a8, a8, a12
    add.n         a10, a10, a11
    sext          a11, a9, 9
    srli          a9, a9, 10
    sext          a9, a9, 9
    add.n         a8, a8, a9
    sub           a8, a8, a5        /* bi */
    add.n         a10, a10, a11
    sub           a10, a10, a6      /* bq */
    mull          a11, a10, a13     /* bq * prev_i */
    mull          a12, a8, a14      /* bi * prev_q */
    mov.n         a13, a8
    mov.n         a14, a10
    sub           a11, a11, a12
    sra           a11, a11
    s16i          a11, a3, 0
    addi.n        a3, a3, 2
.Lfmd4_done:
    retw.n
    .size   pie_fm_demod_quad_iq10_d4, .-pie_fm_demod_quad_iq10_d4

/*
 * u32 pie_ofdm_unpack_derotate_bitrev_64_s16(
 *     const u32 *words_128,   // a2: 128 packed RX iq10 words (64 x 2-sample boxcar)
 *     i16       *out_work,    // a3: [i16; 128] bit-reversed FFT Stage-0 input (16B aligned)
 *     const u16 *rev_bytes,   // a4: 64 x bit-reversed byte offsets (`0..252`)
 *     const i16 *sin256_q15,  // a5: 256-entry Q15 sine table in DRAM
 *     const i32 *params_4     // a6: [phase_init + 0x00800000, cfo_step, dc_i, dc_q]
 * );
 * Fuses 2x boxcar iq10 unpack + DC subtract + CFO derotation + bit-reversal straight into
 * `i16` FFT work memory in ~5.9 us (zero Complex32 roundtrip!). Returns peak `max(|re|,|im|)`.
 */
    .align 4
    .global pie_ofdm_unpack_derotate_bitrev_64_s16
    .type   pie_ofdm_unpack_derotate_bitrev_64_s16,@function
pie_ofdm_unpack_derotate_bitrev_64_s16:
    entry         a1, 32
    l32i.n        a7, a6, 0         /* phase (pre-rounded by +0x00800000) */
    l32i.n        a8, a6, 4         /* cfo_step */
    movi.n        a15, 0            /* peak */
    movi          a9, 64
    loopnez       a9, .Lodf_end
    l32i.n        a9, a2, 0         /* w0 */
    l32i.n        a10, a2, 4        /* w1 */
    addi.n        a2, a2, 8
    sext          a11, a9, 9        /* s0.im */
    srli          a9, a9, 10
    sext          a9, a9, 9         /* s0.re */
    sext          a12, a10, 9       /* s1.im */
    srli          a10, a10, 10
    sext          a10, a10, 9       /* s1.re */
    add.n         a9, a9, a10       /* s0.re + s1.re */
    add.n         a11, a11, a12     /* s0.im + s1.im */
    l32i.n        a10, a6, 8        /* dc_i */
    l32i.n        a12, a6, 12       /* dc_q */
    sub           a9, a9, a10       /* sr */
    sub           a11, a11, a12     /* si */

    srli          a10, a7, 24       /* idx = 0..255 */
    add.n         a7, a7, a8        /* phase += cfo_step */
    addx2         a12, a10, a5
    l16si         a12, a12, 0       /* sn = sin256[idx] */
    addi          a10, a10, 64
    extui         a10, a10, 0, 8
    addx2         a10, a10, a5
    l16si         a10, a10, 0       /* c = sin256[(idx + 64) & 255] */

    mull          a13, a9, a10      /* sr * c */
    mull          a14, a11, a12     /* si * sn */
    add.n         a13, a13, a14     /* sr*c + si*sn */
    mull          a14, a11, a10     /* si * c */
    mull          a9, a9, a12       /* sr * sn */
    sub           a14, a14, a9      /* si*c - sr*sn */

    movi          a10, 1024
    add.n         a13, a13, a10
    add.n         a14, a14, a10
    srai          a13, a13, 11
    srai          a14, a14, 11
    clamps        a13, a13, 15
    clamps        a14, a14, 15

    l16ui         a9, a4, 0         /* bitrev byte offset */
    addi.n        a4, a4, 2
    add.n         a9, a3, a9
    s16i          a13, a9, 0
    s16i          a14, a9, 2

    abs           a13, a13
    abs           a14, a14
    max           a13, a13, a14
    max           a15, a15, a13
.Lodf_end:
    mov.n         a2, a15
    retw.n
    .size   pie_ofdm_unpack_derotate_bitrev_64_s16, .-pie_ofdm_unpack_derotate_bitrev_64_s16

/*
 * void pie_ddc_shift_lpf4_iq10(
 *     const u32 *words,      // a2: input packed RX iq10 words
 *     u32       *out_iq10,   // a3: output packed iq10 words
 *     u32        n,          // a4: sample count
 *     const i16 *sin256_q15, // a5: 256-entry Q15 sine table in DRAM
 *     i32       *state_5     // a6: [phase, nco_step, s1_pack, s2_pack, s3_pack] (updated in-place)
 * );
 * IRAM zero-overhead-loop NCO frequency shift + 4-tap moving-average LPF (~22 cycles/sample).
 */
    .align 4
    .global pie_ddc_shift_lpf4_iq10
    .type   pie_ddc_shift_lpf4_iq10,@function
pie_ddc_shift_lpf4_iq10:
    entry         a1, 32
    beqz.n        a4, .Lddc_done
    l32i.n        a7, a6, 0         /* phase */
    l32i.n        a8, a6, 4         /* nco_step */
    l32i.n        a13, a6, 8        /* s1 = (im << 16) | (re & 0xFFFF) */
    l32i.n        a14, a6, 12       /* s2 */
    l32i.n        a15, a6, 16       /* s3 */

    /* `loopnez` latches `LCOUNT = a4 - 1` into the hardware special register before entering
     * the body, so `a4` is free to be reused as a scratch register inside the loop. */
    loopnez       a4, .Lddc_save
    l32i.n        a9, a2, 0
    sext          a11, a9, 9        /* s.im */
    srli          a9, a9, 10
    sext          a9, a9, 9         /* s.re */

    srli          a10, a7, 24       /* idx = phase >> 24 */
    add.n         a7, a7, a8        /* phase += nco_step */
    addx2         a12, a10, a5
    l16si         a12, a12, 0       /* sn */
    addi          a10, a10, 64
    extui         a10, a10, 0, 8
    addx2         a10, a10, a5
    l16si         a10, a10, 0       /* c */

    /* Mix by exp(-j*ph): mr = (re*c + im*sn + 16384) >> 15, mi = (im*c - re*sn + 16384) >> 15 */
    mull          a9, a9, a10       /* re * c */
    mull          a10, a11, a10     /* im * c */
    l32i.n        a4, a2, 0         /* reload w for original re (1-cycle hit) */
    addi.n        a2, a2, 4
    srli          a4, a4, 10
    sext          a4, a4, 9         /* re */
    mull          a11, a11, a12     /* im * sn */
    mull          a12, a4, a12      /* re * sn */
    add.n         a9, a9, a11       /* re*c + im*sn */
    sub           a10, a10, a12     /* im*c - re*sn */
    movi.n        a4, 1
    slli          a4, a4, 14        /* 16384 */
    add.n         a9, a9, a4
    add.n         a10, a10, a4
    srai          a9, a9, 15        /* mr */
    srai          a10, a10, 15      /* mi */

    /* 4-tap moving average: ar = (mr + s1.re + s2.re + s3.re + 2) >> 2 */
    sext          a11, a13, 15
    sext          a12, a14, 15
    add.n         a11, a11, a12
    sext          a12, a15, 15
    add.n         a11, a11, a12
    add.n         a11, a11, a9
    addi.n        a11, a11, 2
    srai          a11, a11, 2
    clamps        a11, a11, 9       /* clamp [-512, 511] */

    /* ai = (mi + s1.im + s2.im + s3.im + 2) >> 2 */
    srai          a4, a13, 16
    srai          a12, a14, 16
    add.n         a4, a4, a12
    srai          a12, a15, 16
    add.n         a4, a4, a12
    add.n         a4, a4, a10
    addi.n        a4, a4, 2
    srai          a4, a4, 2
    clamps        a4, a4, 9         /* clamp [-512, 511] */

    /* Shift delay line: s3 = s2, s2 = s1, s1 = (mi << 16) | (mr & 0xFFFF) */
    mov.n         a15, a14
    mov.n         a14, a13
    slli          a10, a10, 16
    extui         a9, a9, 0, 16
    or            a13, a10, a9

    /* Pack iq10: ((ar & 0x3FF) << 10) | (ai & 0x3FF) */
    extui         a11, a11, 0, 10
    slli          a11, a11, 10
    extui         a4, a4, 0, 10
    or            a11, a11, a4
    s32i.n        a11, a3, 0
    addi.n        a3, a3, 4
.Lddc_save:
    s32i.n        a7, a6, 0
    s32i.n        a13, a6, 8
    s32i.n        a14, a6, 12
    s32i.n        a15, a6, 16
.Lddc_done:
    retw.n
    .size   pie_ddc_shift_lpf4_iq10, .-pie_ddc_shift_lpf4_iq10

/*
 * void pie_demap_qam64_s16(
 *     const i16 *x96,      // a2: 16-byte aligned 96 x i16 equalized [re0, im0, ..., re47, im47]
 *     const i16 *csi96,    // a3: 16-byte aligned 96 x i16 duplicated [csi0, csi0, ..., csi47, csi47]
 *     i8        *out_l0,   // a4: 8-byte aligned 96 x i8 bit-0 LLRs
 *     i8        *out_l1,   // a5: 8-byte aligned 96 x i8 bit-1 LLRs
 *     i8        *out_l2    // a6: 8-byte aligned 96 x i8 bit-2 LLRs
 * );
 * Branchless 128-bit PIE SIMD Max-Log-MAP 64-QAM soft-LLR demapper (S = 632, SAR = 12):
 *   |l0| = u + max(u - 2S, 0) + max(u - 4S, 0) + max(u - 6S, 0),  l0 = sgn(x) * |l0|
 *   l1   = (4S - u) + max(2S - u, 0) + min(6S - u, 0)
 *   l2   = 2S - |4S - u|
 * Processes all 48 subcarriers (96 I/Q -> 288 soft LLRs) in ~2.4 us with zero branches.
 */
    .align 4
    .global pie_demap_qam64_s16
    .type   pie_demap_qam64_s16,@function
pie_demap_qam64_s16:
    entry         a1, 32
    movi          a7, 1264          /* 2S */
    s16i          a7, a1, 0
    movi          a7, 2528          /* 4S */
    s16i          a7, a1, 2
    movi          a7, 3792          /* 6S */
    s16i          a7, a1, 4
    movi          a7, 127
    s16i          a7, a1, 6
    movi          a7, -127
    s16i          a7, a1, 8

    movi.n        a8, 12
    wsr.sar       a8                /* (l * csi) >> 12 */
    mov.n         a9, a1            /* &2S */
    addi.n        a10, a1, 2        /* &4S */
    addi.n        a11, a1, 4        /* &6S */
    addi.n        a12, a1, 6        /* &+127 */
    addi.n        a13, a1, 8        /* &-127 */
    ee.zero.q     q7

    movi.n        a7, 12            /* 12 vectors x 8 i16 = 96 components */
    loopnez       a7, .Ldm64_done
    ee.vld.128.ip q0, a2, 16        /* x */
    ee.vld.128.ip q1, a3, 16        /* csi */
    ee.vsubs.s16  q2, q7, q0        /* -x */
    ee.vmax.s16   q2, q0, q2        /* u = |x| */
    ee.vcmp.gt.s16 q3, q7, q0       /* neg_mask = (0 > x) */

    /* l0 */
    ee.vldbc.16   q4, a9            /* 2S */
    ee.vsubs.s16  q5, q2, q4        /* u - 2S */
    ee.vmax.s16   q5, q5, q7        /* max(u - 2S, 0) */
    ee.vadds.s16  q6, q2, q5
    ee.vldbc.16   q4, a10           /* 4S */
    ee.vsubs.s16  q0, q4, q2        /* q0 = 4S - u (reused for l1 & l2) */
    ee.vsubs.s16  q5, q2, q4        /* u - 4S */
    ee.vmax.s16   q5, q5, q7        /* max(u - 4S, 0) */
    ee.vadds.s16  q6, q6, q5
    ee.vldbc.16   q4, a11           /* 6S */
    ee.vsubs.s16  q5, q2, q4        /* u - 6S */
    ee.vmax.s16   q5, q5, q7        /* max(u - 6S, 0) */
    ee.vadds.s16  q6, q6, q5        /* |l0| */
    ee.xorq       q6, q6, q3
    ee.vsubs.s16  q6, q6, q3        /* l0 = sgn(x) * |l0| */
    ee.vmul.s16   q6, q6, q1
    ee.vldbc.16   q4, a12           /* +127 */
    ee.vmin.s16   q6, q6, q4
    ee.vldbc.16   q4, a13           /* -127 */
    ee.vmax.s16   q6, q6, q4
    ee.vunzip.8   q6, q5
    ee.vst.l.64.ip q6, a4, 8

    /* l1 = (4S - u) + max(2S - u, 0) + min(6S - u, 0) */
    ee.vldbc.16   q4, a9            /* 2S */
    ee.vsubs.s16  q5, q4, q2        /* 2S - u */
    ee.vmax.s16   q5, q5, q7        /* max(2S - u, 0) */
    ee.vadds.s16  q6, q0, q5
    ee.vldbc.16   q4, a11           /* 6S */
    ee.vsubs.s16  q5, q4, q2        /* 6S - u */
    ee.vmin.s16   q5, q5, q7        /* min(6S - u, 0) */
    ee.vadds.s16  q6, q6, q5        /* l1 */
    ee.vmul.s16   q6, q6, q1
    ee.vldbc.16   q4, a12           /* +127 */
    ee.vmin.s16   q6, q6, q4
    ee.vldbc.16   q4, a13           /* -127 */
    ee.vmax.s16   q6, q6, q4
    ee.vunzip.8   q6, q5
    ee.vst.l.64.ip q6, a5, 8

    /* l2 = 2S - |4S - u| */
    ee.vsubs.s16  q5, q7, q0        /* -(4S - u) */
    ee.vmax.s16   q5, q0, q5        /* |4S - u| */
    ee.vldbc.16   q4, a9            /* 2S */
    ee.vsubs.s16  q6, q4, q5        /* l2 */
    ee.vmul.s16   q6, q6, q1
    ee.vldbc.16   q4, a12           /* +127 */
    ee.vmin.s16   q6, q6, q4
    ee.vldbc.16   q4, a13           /* -127 */
    ee.vmax.s16   q6, q6, q4
    ee.vunzip.8   q6, q5
    ee.vst.l.64.ip q6, a6, 8
.Ldm64_done:
    retw.n
    .size   pie_demap_qam64_s16, .-pie_demap_qam64_s16

/*
 * void pie_demap_qam16_s16(
 *     const i16 *x96,      // a2: 16-byte aligned 96 x i16
 *     const i16 *csi96,    // a3: 16-byte aligned 96 x i16
 *     i8        *out_l0,   // a4: 8-byte aligned 96 x i8
 *     i8        *out_l1    // a5: 8-byte aligned 96 x i8
 * );
 * Branchless 128-bit PIE SIMD Max-Log-MAP 16-QAM soft-LLR demapper (2S = 2590, SAR = 13).
 */
    .align 4
    .global pie_demap_qam16_s16
    .type   pie_demap_qam16_s16,@function
pie_demap_qam16_s16:
    entry         a1, 32
    movi          a7, 2590          /* 2S */
    s16i          a7, a1, 0
    movi          a7, 127
    s16i          a7, a1, 2
    movi          a7, -127
    s16i          a7, a1, 4

    movi.n        a8, 13
    wsr.sar       a8                /* (l * csi) >> 13 */
    ee.vldbc.16   q4, a1            /* 2S */
    addi.n        a9, a1, 2         /* &+127 */
    addi.n        a10, a1, 4        /* &-127 */
    ee.zero.q     q7

    movi.n        a7, 12
    loopnez       a7, .Ldm16_done
    ee.vld.128.ip q0, a2, 16        /* x */
    ee.vld.128.ip q1, a3, 16        /* csi */
    ee.vsubs.s16  q2, q7, q0
    ee.vmax.s16   q2, q0, q2        /* u = |x| */
    ee.vcmp.gt.s16 q3, q7, q0       /* neg_mask = (0 > x) */

    /* l0 = sgn(x) * (u + max(u - 2S, 0)) */
    ee.vsubs.s16  q5, q2, q4
    ee.vmax.s16   q5, q5, q7
    ee.vadds.s16  q0, q2, q5
    ee.xorq       q0, q0, q3
    ee.vsubs.s16  q0, q0, q3
    ee.vmul.s16   q0, q0, q1
    ee.vldbc.16   q6, a9            /* +127 */
    ee.vmin.s16   q0, q0, q6
    ee.vldbc.16   q6, a10           /* -127 */
    ee.vmax.s16   q0, q0, q6
    ee.vunzip.8   q0, q5
    ee.vst.l.64.ip q0, a4, 8

    /* l1 = 2S - u */
    ee.vsubs.s16  q0, q4, q2
    ee.vmul.s16   q0, q0, q1
    ee.vldbc.16   q6, a9            /* +127 */
    ee.vmin.s16   q0, q0, q6
    ee.vldbc.16   q6, a10           /* -127 */
    ee.vmax.s16   q0, q0, q6
    ee.vunzip.8   q0, q5
    ee.vst.l.64.ip q0, a5, 8
.Ldm16_done:
    retw.n
    .size   pie_demap_qam16_s16, .-pie_demap_qam16_s16

/*
 * u32 pie_scatter_qam64_llrs(
 *     const i8  *l0,       // a2: 96 x i8
 *     const i8  *l1,       // a3: 96 x i8
 *     const i8  *l2,       // a4: 96 x i8
 *     i8        *dst,      // a5: llrs_flat[0..n_coded]
 *     const u32 *params3   // a6: [idx, inv_stride, n_coded] (idx < n_coded, inv_stride < n_coded)
 * ) -> new_idx;
 * Branchless IRAM ASM additive-stride deinterleave scatter for 64-QAM (288 bytes / ~6 us).
 */
    .align 4
    .global pie_scatter_qam64_llrs
    .type   pie_scatter_qam64_llrs,@function
pie_scatter_qam64_llrs:
    entry         a1, 32
    l32i.n        a7, a6, 0         /* idx */
    l32i.n        a8, a6, 4         /* inv_stride */
    l32i.n        a9, a6, 8         /* n_coded */
    movi          a10, 96
    loopnez       a10, .Lsc64_done
    l8ui          a11, a2, 0
    add.n         a12, a5, a7
    s8i           a11, a12, 0
    add.n         a7, a7, a8
    sub           a13, a7, a9
    movgez        a7, a13, a13

    l8ui          a11, a3, 0
    add.n         a12, a5, a7
    s8i           a11, a12, 0
    add.n         a7, a7, a8
    sub           a13, a7, a9
    movgez        a7, a13, a13

    l8ui          a11, a4, 0
    add.n         a12, a5, a7
    s8i           a11, a12, 0
    add.n         a7, a7, a8
    sub           a13, a7, a9
    movgez        a7, a13, a13

    addi.n        a2, a2, 1
    addi.n        a3, a3, 1
    addi.n        a4, a4, 1
.Lsc64_done:
    mov.n         a2, a7
    retw.n
    .size   pie_scatter_qam64_llrs, .-pie_scatter_qam64_llrs

/*
 * u32 pie_scatter_qam16_llrs(
 *     const i8 *l0,        // a2: 96 x i8
 *     const i8 *l1,        // a3: 96 x i8
 *     i8       *dst,       // a4: llrs_flat[0..n_coded]
 *     u32       idx,       // a5: initial deinterleave index (< n_coded)
 *     u32       inv_stride,// a6: inverse stride (< n_coded)
 *     u32       n_coded    // a7: total coded bits
 * ) -> new_idx;
 */
    .align 4
    .global pie_scatter_qam16_llrs
    .type   pie_scatter_qam16_llrs,@function
pie_scatter_qam16_llrs:
    entry         a1, 32
    movi          a8, 96
    loopnez       a8, .Lsc16_done
    l8ui          a9, a2, 0
    add.n         a10, a4, a5
    s8i           a9, a10, 0
    add.n         a5, a5, a6
    sub           a11, a5, a7
    movgez        a5, a11, a11

    l8ui          a9, a3, 0
    add.n         a10, a4, a5
    s8i           a9, a10, 0
    add.n         a5, a5, a6
    sub           a11, a5, a7
    movgez        a5, a11, a11

    addi.n        a2, a2, 1
    addi.n        a3, a3, 1
.Lsc16_done:
    mov.n         a2, a5
    retw.n
    .size   pie_scatter_qam16_llrs, .-pie_scatter_qam16_llrs

/*
 * void pie_rshift_clamp15_s8_inplace(i8 *buf, u32 n_vecs16, u32 sh)
 * 16-wide PIE SIMD arithmetic right shift with symmetric rounding ((x + bias) >> sh)
 * and clamp to [-15, +15] for `sh in 1..=3` (~0.75 cycles/byte, 16-byte aligned `buf`).
 */
    .align 4
    .global pie_rshift_clamp15_s8_inplace
    .type   pie_rshift_clamp15_s8_inplace,@function
pie_rshift_clamp15_s8_inplace:
    entry         a1, 32
    beqz.n        a3, .Lrsh15_done
    beqz.n        a4, .Lrsh15_done
    /* bias = 1 << (sh - 1) */
    addi.n        a5, a4, -1
    ssl           a5
    movi.n        a6, 1
    sll           a6, a6
    s16i          a6, a1, 0
    /* scale = 1 << (15 - sh) */
    movi.n        a5, 15
    sub           a5, a5, a4
    ssl           a5
    movi.n        a6, 1
    sll           a6, a6
    s16i          a6, a1, 2
    movi.n        a6, 15
    s8i           a6, a1, 4
    movi.n        a6, -15
    s8i           a6, a1, 5

    movi.n        a5, 15
    wsr.sar       a5
    ee.vldbc.16   q5, a1            /* bias */
    addi.n        a5, a1, 2
    ee.vldbc.16   q6, a5            /* scale */
    addi.n        a5, a1, 4
    ee.vldbc.8.ip q3, a5, 0         /* +15 */
    addi.n        a5, a1, 5
    ee.vldbc.8.ip q4, a5, 0         /* -15 */
    ee.zero.q     q7

    loopnez       a3, .Lrsh15_done
    ee.vld.128.ip q0, a2, 0
    ee.vcmp.gt.s8 q1, q7, q0        /* sign-extension bytes */
    ee.vzip.8     q0, q1            /* 16 x i8 -> q0 (8 x i16), q1 (8 x i16) */
    ee.vadds.s16  q0, q0, q5        /* + bias */
    ee.vadds.s16  q1, q1, q5
    ee.vmul.s16   q0, q0, q6        /* >> sh */
    ee.vmul.s16   q1, q1, q6
    ee.vunzip.8   q0, q1            /* repack 16 x i8 into q0 */
    ee.vmin.s8    q0, q0, q3        /* clamp <= +15 */
    ee.vmax.s8    q0, q0, q4        /* clamp >= -15 */
    ee.vst.128.ip q0, a2, 16
.Lrsh15_done:
    retw.n
    .size   pie_rshift_clamp15_s8_inplace, .-pie_rshift_clamp15_s8_inplace

/*
 * void pie_viterbi_k7_i8_run_r23(
 *     const i8  *llrs_r23, // a2: `pairs * 3` x i8 pre-scaled to [-15..+15] (punctured R=2/3)
 *     u32        pairs,    // a3: number of 2-step pairs (total steps = 2 * pairs)
 *     u64       *surv_out, // a4: `2 * pairs` x u64 survivor bitmasks
 *     i8        *pm_buf,   // a5: 128 x i8 (16-byte aligned: pm_a[0..64], pm_b[64..128])
 *     const i8  *tables    // a6: 80 x i8 in DRAM (.data)
 * );
 * Fused punctured R=2/3 16-wide i8 K=7 PIE Viterbi kernel for OFDM-64QAM:
 * - Reads [l0, l1] on even step and [l0] alone on odd step (zero depuncture buffer copy)
 * - Skips all sgn1 loads and ±l1 arithmetic on odd steps (l1 == 0)
 * - Eliminates per-step cur/nxt pointer swaps and renorms every 2 pairs (4 steps)
 */
    .align 4
    .global pie_viterbi_k7_i8_run_r23
    .type   pie_viterbi_k7_i8_run_r23,@function
pie_viterbi_k7_i8_run_r23:
    entry         a1, 32
    mov.n         a10, a6           /* tables ptr */
    movi.n        a8, 0             /* pair idx */
    mov.n         a9, a3            /* pairs limit */
    mov.n         a13, a5           /* pm_a = pm_buf + 0 */
    addi          a14, a5, 64       /* pm_b = pm_buf + 64 */

.Lvr23_loop:
    bgeu          a8, a9, .Lvr23_done

    /* ==================== EVEN STEP (l0, l1; pm_a -> pm_b) ==================== */
    ee.vldbc.8.ip q6, a2, 1         /* l0 */
    ee.vldbc.8.ip q7, a2, 1         /* l1 */
    mov.n         a5, a13           /* cur_lo */
    addi          a7, a13, 32       /* cur_hi */
    mov.n         a15, a14          /* nxt_out */
    addi          a3, a10, 16       /* sgn ptr */

    /* Chunk 0 */
    ee.vld.128.ip q0, a3, 16        /* sgn0[0..16] */
    ee.vld.128.ip q1, a3, 16        /* sgn1[0..16] */
    ee.xorq       q2, q6, q0
    ee.xorq       q3, q7, q1
    ee.vsubs.s8   q2, q2, q0
    ee.vsubs.s8   q3, q3, q1
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a7, 16
    ee.vadds.s8   q2, q2, q3        /* bm[0..16] */

    ee.vadds.s8   q3, q0, q2
    ee.vsubs.s8   q4, q1, q2
    ee.vsubs.s8   q0, q0, q2
    ee.vadds.s8   q1, q1, q2
    ee.vmax.s8    q5, q3, q4
    ee.vmax.s8    q2, q0, q1
    ee.vcmp.gt.s8 q3, q4, q3
    ee.vcmp.gt.s8 q4, q1, q0
    ee.vzip.8     q5, q2
    ee.vzip.8     q3, q4
    ee.vld.128.ip q0, a10, 0        /* MASK_A */
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q2, a15, 16

    /* Pack Chunk 0 surv_lo interleaved with Chunk 1 bm + pm loads */
    ee.vld.128.ip q1, a3, 16        /* sgn0[16..32] */
    ee.vld.128.ip q5, a3, 16        /* sgn1[16..32] */
    ee.andq       q3, q3, q0
    ee.andq       q4, q4, q0
    ee.xorq       q2, q6, q1
    ee.vunzip.8   q3, q4
    ee.xorq       q0, q7, q5
    ee.orq        q3, q3, q4
    ee.vsubs.s8   q2, q2, q1
    ee.vunzip.8   q3, q4
    ee.vsubs.s8   q0, q0, q5
    ee.orq        q3, q3, q4
    ee.vadds.s8   q2, q2, q0        /* bm[16..32] */
    ee.vunzip.8   q3, q4
    ee.vld.128.ip q0, a5, 16
    ee.orq        q3, q3, q4
    ee.vld.128.ip q1, a7, 16
    ee.movi.32.a  q3, a6, 0

    /* Chunk 1 */
    ee.vadds.s8   q3, q0, q2
    ee.vsubs.s8   q4, q1, q2
    s32i.n        a6, a4, 0         /* even surv->lo */
    ee.vsubs.s8   q0, q0, q2
    ee.vadds.s8   q1, q1, q2
    ee.vmax.s8    q5, q3, q4
    ee.vmax.s8    q2, q0, q1
    ee.vcmp.gt.s8 q3, q4, q3
    ee.vcmp.gt.s8 q4, q1, q0
    ee.vzip.8     q5, q2
    ee.vzip.8     q3, q4
    ee.vld.128.ip q0, a10, 0        /* MASK_A */
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q2, a15, 16

    /* Pack even surv_hi interleaved with odd-step l0 + Chunk 0 bm setup! */
    ee.vldbc.8.ip q6, a2, 1         /* ODD STEP l0! (l1 == 0) */
    addi          a3, a10, 16       /* sgn0[0..16] */
    ee.vld.128.ip q1, a3, 32        /* ODD Chunk 0 sgn0[0..16] (skip sgn1!) */
    ee.andq       q3, q3, q0
    ee.andq       q4, q4, q0
    ee.xorq       q2, q6, q1        /* ODD Chunk 0 ±l0 start */
    ee.vunzip.8   q3, q4
    mov.n         a5, a14           /* ODD cur_lo = pm_b */
    ee.orq        q3, q3, q4
    addi          a7, a14, 32       /* ODD cur_hi = pm_b + 32 */
    ee.vunzip.8   q3, q4
    ee.vsubs.s8   q2, q2, q1        /* ODD Chunk 0 bm[0..16] = ±l0 READY! */
    ee.orq        q3, q3, q4
    mov.n         a15, a13          /* ODD nxt_out = pm_a */
    ee.vunzip.8   q3, q4
    ee.vld.128.ip q0, a5, 16        /* ODD Chunk 0 pm_lo */
    ee.orq        q3, q3, q4
    ee.vld.128.ip q1, a7, 16        /* ODD Chunk 0 pm_hi */
    ee.movi.32.a  q3, a6, 0

    /* ==================== ODD STEP (l1 == 0; pm_b -> pm_a) ==================== */
    /* Chunk 0 (bm=q2, pm=q0/q1 READY!) */
    ee.vadds.s8   q3, q0, q2
    ee.vsubs.s8   q4, q1, q2
    s32i.n        a6, a4, 4         /* even surv->hi */
    ee.vsubs.s8   q0, q0, q2
    ee.vadds.s8   q1, q1, q2
    ee.vmax.s8    q5, q3, q4
    ee.vmax.s8    q2, q0, q1
    ee.vcmp.gt.s8 q3, q4, q3
    ee.vcmp.gt.s8 q4, q1, q0
    ee.vzip.8     q5, q2
    ee.vzip.8     q3, q4
    ee.vld.128.ip q0, a10, 0        /* MASK_A */
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q2, a15, 16

    /* Pack ODD Chunk 0 surv_lo interleaved with ODD Chunk 1 bm (±l0 only!) + pm loads */
    ee.vld.128.ip q1, a3, 16        /* ODD Chunk 1 sgn0[16..32] */
    ee.andq       q3, q3, q0
    ee.andq       q4, q4, q0
    ee.xorq       q2, q6, q1
    ee.vunzip.8   q3, q4
    ee.orq        q3, q3, q4
    ee.vsubs.s8   q2, q2, q1        /* ODD Chunk 1 bm[16..32] = ±l0 READY! */
    ee.vunzip.8   q3, q4
    ee.orq        q3, q3, q4
    ee.vunzip.8   q3, q4
    ee.vld.128.ip q0, a5, 16
    ee.orq        q3, q3, q4
    ee.vld.128.ip q1, a7, 16
    ee.movi.32.a  q3, a6, 0

    /* ODD Chunk 1 */
    ee.vadds.s8   q3, q0, q2
    ee.vsubs.s8   q4, q1, q2
    s32i.n        a6, a4, 8         /* odd surv->lo */
    ee.vsubs.s8   q0, q0, q2
    ee.vadds.s8   q1, q1, q2
    ee.vmax.s8    q5, q3, q4
    ee.vmax.s8    q2, q0, q1
    ee.vcmp.gt.s8 q3, q4, q3
    ee.vcmp.gt.s8 q4, q1, q0
    ee.vzip.8     q5, q2
    ee.vzip.8     q3, q4
    ee.vld.128.ip q0, a10, 0        /* MASK_A */
    ee.vst.128.ip q5, a15, 16
    ee.vst.128.ip q2, a15, 16

    ee.andq       q3, q3, q0
    ee.andq       q4, q4, q0
    addi.n        a8, a8, 1         /* pair++ */
    ee.vunzip.8   q3, q4
    extui         a11, a8, 0, 1     /* renorm every 2 pairs = 4 steps */
    ee.orq        q3, q3, q4
    ee.vunzip.8   q3, q4
    ee.orq        q3, q3, q4
    ee.vunzip.8   q3, q4
    ee.orq        q3, q3, q4
    ee.movi.32.a  q3, a6, 0
    s32i.n        a6, a4, 12        /* odd surv->hi */
    addi.n        a4, a4, 16        /* surv_out += 2 * u64 */

    bnez.n        a11, .Lvr23_loop

    /* Global-max renorm across all 64 i8 states in pm_a (a13) every 4 steps */
    mov.n         a5, a13
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a5, 16
    ee.vld.128.ip q2, a5, 16
    ee.vld.128.ip q3, a5, -48
    ee.vmax.s8    q4, q0, q1
    ee.vmax.s8    q5, q2, q3
    ee.vmax.s8    q4, q4, q5
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5
    ee.orq        q5, q4, q4
    ee.vunzip.8   q4, q5
    ee.vmax.s8    q4, q4, q5
    ee.vsubs.s8   q0, q0, q4
    ee.vsubs.s8   q1, q1, q4
    ee.vsubs.s8   q2, q2, q4
    ee.vsubs.s8   q3, q3, q4
    ee.vst.128.ip q0, a5, 16
    ee.vst.128.ip q1, a5, 16
    ee.vst.128.ip q2, a5, 16
    ee.vst.128.ip q3, a5, 16
    j             .Lvr23_loop

.Lvr23_done:
    retw.n
    .size   pie_viterbi_k7_i8_run_r23, .-pie_viterbi_k7_i8_run_r23

/*
 * void pie_ofdm_interp5x_dac_iq10(
 *     i32        prev_re,  // a2
 *     i32        prev_im,  // a3
 *     const i16 *sym80,    // a4: 80 x Sample { re: i16, im: i16 }
 *     u32       *out400    // a5: 400 x packed 10-bit DAC words ((Q << 10) | I)
 * );
 */
    .align 4
    .global pie_ofdm_interp5x_dac_iq10
    .type   pie_ofdm_interp5x_dac_iq10,@function
pie_ofdm_interp5x_dac_iq10:
    entry         a1, 32
    movi          a11, 6554
    movi          a12, 16384
    movi          a6, 80
    loopnez       a6, .Li5x_done
    l16si         a7, a4, 0         /* n_re */
    l16si         a8, a4, 2         /* n_im */
    addi.n        a4, a4, 4
    sub           a9, a7, a2        /* d_re */
    sub           a10, a8, a3       /* d_im */
    mull          a9, a9, a11       /* s_re */
    mull          a10, a10, a11     /* s_im */
    add.n         a13, a9, a12      /* a_re = s_re + 16384 */
    add.n         a14, a10, a12     /* a_im = s_im + 16384 */

    /* k = 0 */
    srai          a15, a13, 15
    add.n         a15, a2, a15
    extui         a15, a15, 0, 10
    srai          a6, a14, 15
    add.n         a6, a3, a6
    extui         a6, a6, 0, 10
    slli          a6, a6, 10
    or            a15, a15, a6
    s32i.n        a15, a5, 0

    /* k = 1 */
    add.n         a13, a13, a9
    add.n         a14, a14, a10
    srai          a15, a13, 15
    add.n         a15, a2, a15
    extui         a15, a15, 0, 10
    srai          a6, a14, 15
    add.n         a6, a3, a6
    extui         a6, a6, 0, 10
    slli          a6, a6, 10
    or            a15, a15, a6
    s32i.n        a15, a5, 4

    /* k = 2 */
    add.n         a13, a13, a9
    add.n         a14, a14, a10
    srai          a15, a13, 15
    add.n         a15, a2, a15
    extui         a15, a15, 0, 10
    srai          a6, a14, 15
    add.n         a6, a3, a6
    extui         a6, a6, 0, 10
    slli          a6, a6, 10
    or            a15, a15, a6
    s32i.n        a15, a5, 8

    /* k = 3 */
    add.n         a13, a13, a9
    add.n         a14, a14, a10
    srai          a15, a13, 15
    add.n         a15, a2, a15
    extui         a15, a15, 0, 10
    srai          a6, a14, 15
    add.n         a6, a3, a6
    extui         a6, a6, 0, 10
    slli          a6, a6, 10
    or            a15, a15, a6
    s32i.n        a15, a5, 12

    /* k = 4 (endpoint) */
    extui         a15, a7, 0, 10
    extui         a6, a8, 0, 10
    slli          a6, a6, 10
    or            a15, a15, a6
    s32i.n        a15, a5, 16
    addi          a5, a5, 20
    mov.n         a2, a7
    mov.n         a3, a8
.Li5x_done:
    retw.n
    .size   pie_ofdm_interp5x_dac_iq10, .-pie_ofdm_interp5x_dac_iq10
