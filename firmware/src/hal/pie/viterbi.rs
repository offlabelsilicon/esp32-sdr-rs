//! 128-bit PIE SIMD `K = 7` 64-state soft-decision Viterbi decoders (`i16` 8-wide and
//! `i8` 16-wide saturating) plus `ee.vadds.s8` Chase-Combining HARQ LLR accumulation.

use sdr_core::{CodeRate, VITERBI_TB_DEPTH, VITERBI_WIN_STEPS, ViterbiScratch};

use super::tables::{
    Align16, VITERBI_I8_TABLES, VITERBI_TABLES, pie_vadds_s8_aligned, pie_viterbi_k7_i8_run,
    pie_viterbi_k7_run_s16,
};

#[inline]
fn prev_state_32(w: u64, state: usize) -> usize {
    let word = if state < 32 {
        w as u32
    } else {
        (w >> 32) as u32
    };
    let prev_msb = ((word >> (state & 31)) & 1) as usize;
    (state >> 1) | (prev_msb << 5)
}

/// 32-bit-word final Viterbi traceback from terminated state `0` across `survivors[0..hist_len]`.
#[esp_hal::ram]
fn viterbi_traceback_final(
    survivors: &[u64; VITERBI_WIN_STEPS],
    hist_len: usize,
    hist_start: usize,
    data_bits: usize,
    out_bytes: &mut [u8],
) {
    let mut state = 0usize;
    let mut idx = hist_len;
    // Skip trailing termination bits (`gstep >= data_bits`).
    while idx > 0 && hist_start + idx > data_bits {
        idx -= 1;
        state = prev_state_32(survivors[idx], state);
    }
    // Emit full aligned bytes in register (1 memory store per 8 steps instead of 8 RMWs).
    let mut byte_idx = (hist_start + idx) >> 3;
    while idx >= 8 {
        let mut b = 0u8;
        for shift in 0..8u8 {
            idx -= 1;
            b |= ((state & 1) as u8) << shift;
            state = prev_state_32(survivors[idx], state);
        }
        byte_idx -= 1;
        out_bytes[byte_idx] = b;
    }
    while idx > 0 {
        idx -= 1;
        let gstep = hist_start + idx;
        if (state & 1) != 0 {
            out_bytes[gstep >> 3] |= 1u8 << (7 - (gstep & 7));
        }
        state = prev_state_32(survivors[idx], state);
    }
}

/// 32-bit-word sliding-window traceback: converges `VITERBI_TB_DEPTH` steps from `best_state`
/// then emits the oldest `hist_len - VITERBI_TB_DEPTH` bits into `out_bytes` byte-at-a-time.
#[esp_hal::ram]
fn viterbi_traceback_window(
    survivors: &[u64; VITERBI_WIN_STEPS],
    hist_len: usize,
    hist_start: usize,
    data_bits: usize,
    best_state: usize,
    out_bytes: &mut [u8],
) {
    let emit_cnt = hist_len - VITERBI_TB_DEPTH;
    let mut state = best_state;
    let mut idx = hist_len;
    while idx > emit_cnt {
        idx -= 1;
        state = prev_state_32(survivors[idx], state);
    }
    // `emit_cnt` (`192`) and `hist_start` are multiples of 8; when `hist_start + emit_cnt <= data_bits`,
    // emit all 24 bytes in tight register-assembled stores with zero per-bit RMWs.
    if hist_start.is_multiple_of(8) && idx.is_multiple_of(8) && hist_start + idx <= data_bits {
        let mut byte_idx = (hist_start + idx) >> 3;
        while idx >= 8 {
            let mut b = 0u8;
            for shift in 0..8u8 {
                idx -= 1;
                b |= ((state & 1) as u8) << shift;
                state = prev_state_32(survivors[idx], state);
            }
            byte_idx -= 1;
            out_bytes[byte_idx] = b;
        }
        return;
    }
    while idx > 0 {
        idx -= 1;
        let gstep = hist_start + idx;
        if gstep < data_bits && (state & 1) != 0 {
            out_bytes[gstep >> 3] |= 1u8 << (7 - (gstep & 7));
        }
        state = prev_state_32(survivors[idx], state);
    }
}

#[inline]
fn scale_llr_i8(s: i8, bias: i32, sh: u32) -> i8 {
    ((i32::from(s) + bias) >> sh).clamp(-15, 15) as i8
}

/// Depunctures one chunk of soft LLRs into `[l0, l1]` pairs scaled to `[-15..+15]` for `i8` PIE.
#[esp_hal::ram]
fn depuncture_chunk_i8(
    llrs: &[i8],
    rate: CodeRate,
    in_pos: &mut usize,
    step_base: usize,
    chunk: usize,
    sh: u8,
    l_pairs: &mut [i8],
) {
    let bias: i32 = if sh == 0 { 0 } else { 1 << (sh - 1) };
    let sh_u32 = u32::from(sh);
    match rate {
        CodeRate::R1_2 => {
            let n = chunk * 2;
            let src = &llrs[*in_pos..*in_pos + n];
            for (d, &s) in l_pairs[..n].iter_mut().zip(src.iter()) {
                *d = scale_llr_i8(s, bias, sh_u32);
            }
            *in_pos += n;
        }
        CodeRate::R2_3 => {
            let pairs = chunk >> 1;
            let src_n = pairs * 3;
            let dst_n = pairs * 4;
            let src = &llrs[*in_pos..*in_pos + src_n];
            let dst = &mut l_pairs[..dst_n];
            let (src_chunks, _) = src.as_chunks::<3>();
            let (dst_chunks, _) = dst.as_chunks_mut::<4>();
            if sh == 0 {
                for (sc, dc) in src_chunks.iter().zip(dst_chunks.iter_mut()) {
                    dc[0] = sc[0];
                    dc[1] = sc[1];
                    dc[2] = sc[2];
                    dc[3] = 0;
                }
            } else {
                for (sc, dc) in src_chunks.iter().zip(dst_chunks.iter_mut()) {
                    dc[0] = scale_llr_i8(sc[0], bias, sh_u32);
                    dc[1] = scale_llr_i8(sc[1], bias, sh_u32);
                    dc[2] = scale_llr_i8(sc[2], bias, sh_u32);
                    dc[3] = 0;
                }
            }
            *in_pos += src_n;
            let local = pairs << 1;
            if local < chunk {
                let a = llrs[*in_pos];
                let b = llrs[*in_pos + 1];
                *in_pos += 2;
                l_pairs[local << 1] = scale_llr_i8(a, bias, sh_u32);
                l_pairs[(local << 1) | 1] = scale_llr_i8(b, bias, sh_u32);
            }
        }
        CodeRate::R3_4 => {
            let mut local = 0usize;
            let mut phase = step_base % 3;
            while local < chunk {
                let (l0, l1) = match phase {
                    0 => {
                        let a = llrs[*in_pos];
                        let b = llrs[*in_pos + 1];
                        *in_pos += 2;
                        phase = 1;
                        (a, b)
                    }
                    1 => {
                        let a = llrs[*in_pos];
                        *in_pos += 1;
                        phase = 2;
                        (a, 0)
                    }
                    _ => {
                        let b = llrs[*in_pos];
                        *in_pos += 1;
                        phase = 0;
                        (0, b)
                    }
                };
                if sh == 0 {
                    l_pairs[local << 1] = l0;
                    l_pairs[(local << 1) | 1] = l1;
                } else {
                    l_pairs[local << 1] = scale_llr_i8(l0, bias, sh_u32);
                    l_pairs[(local << 1) | 1] = scale_llr_i8(l1, bias, sh_u32);
                }
                local += 1;
            }
        }
    }
}

/// IRAM-resident 8-wide `i16` 128-bit PIE SIMD `K = 7` sliding-window soft Viterbi decoder.
#[esp_hal::ram]
pub fn viterbi_decode_soft_pie_s16(
    llrs: &[i8],
    rate: CodeRate,
    data_bytes: usize,
    scratch: &mut ViterbiScratch,
    out_bytes: &mut [u8],
) -> Option<usize> {
    const NEG_INF: i16 = -16_000;
    const TAIL_BITS: usize = 6;

    let data_bits = data_bytes.checked_mul(8)?;
    let total_steps = data_bits.checked_add(TAIL_BITS)?;
    let expected_llrs = rate.coded_len(data_bits);
    if out_bytes.len() < data_bytes || llrs.len() < expected_llrs {
        return None;
    }

    out_bytes[..data_bytes].fill(0);

    let mut pm_buf = Align16([NEG_INF; 128]);
    pm_buf.0[0] = 0;

    let mut l_pairs = [0i16; VITERBI_WIN_STEPS * 2];
    let survivors = scratch.survivors_mut();
    let mut in_pos = 0usize;
    let mut hist_len = 0usize;
    let mut hist_start = 0usize;
    let mut next_step = 0usize;

    while next_step < total_steps {
        let chunk = (total_steps - next_step).min(VITERBI_WIN_STEPS - hist_len);
        for local in 0..chunk {
            let step = next_step + local;
            let (l0, l1): (i16, i16) = match rate {
                CodeRate::R1_2 => {
                    let a = i16::from(llrs[in_pos]);
                    let b = i16::from(llrs[in_pos + 1]);
                    in_pos += 2;
                    (a, b)
                }
                CodeRate::R2_3 => {
                    let a = i16::from(llrs[in_pos]);
                    in_pos += 1;
                    let b = if (step & 1) == 0 {
                        let v = i16::from(llrs[in_pos]);
                        in_pos += 1;
                        v
                    } else {
                        0
                    };
                    (a, b)
                }
                CodeRate::R3_4 => match step % 3 {
                    0 => {
                        let a = i16::from(llrs[in_pos]);
                        let b = i16::from(llrs[in_pos + 1]);
                        in_pos += 2;
                        (a, b)
                    }
                    1 => {
                        let a = i16::from(llrs[in_pos]);
                        in_pos += 1;
                        (a, 0)
                    }
                    _ => {
                        let b = i16::from(llrs[in_pos]);
                        in_pos += 1;
                        (0, b)
                    }
                },
            };
            l_pairs[local << 1] = l0;
            l_pairs[(local << 1) | 1] = l1;
        }

        // SAFETY: `pm_buf` and `VITERBI_TABLES` are 16-byte aligned; `l_pairs` holds
        // `chunk * 2` elements; `survivors[hist_len..]` has `>= chunk` elements; every
        // non-final `chunk` is even (`128` or `64`) so `cur_pm` returns to `pm_buf[0..64]`.
        unsafe {
            pie_viterbi_k7_run_s16(
                l_pairs.as_ptr(),
                chunk as u32,
                survivors[hist_len..].as_mut_ptr(),
                pm_buf.0.as_mut_ptr(),
                VITERBI_TABLES.0.as_ptr(),
            );
        }
        hist_len += chunk;
        next_step += chunk;

        if next_step == total_steps {
            viterbi_traceback_final(survivors, hist_len, hist_start, data_bits, out_bytes);
        } else {
            let mut best_state = 0usize;
            let mut best_pm = pm_buf.0[0];
            for (s, &pm) in pm_buf.0.iter().enumerate().skip(1) {
                if pm > best_pm {
                    best_pm = pm;
                    best_state = s;
                }
            }
            viterbi_traceback_window(
                survivors, hist_len, hist_start, data_bits, best_state, out_bytes,
            );
            let emit_cnt = hist_len - VITERBI_TB_DEPTH;
            survivors.copy_within(emit_cnt..hist_len, 0);
            hist_start += emit_cnt;
            hist_len = VITERBI_TB_DEPTH;
        }
    }

    Some(data_bytes)
}

/// 16-wide `i8` saturating `K = 7` 64-state sliding-window soft Viterbi decoder for `ESP32-S3` PIE.
///
/// Auto-ranges soft LLRs into 5-bit `[-15..+15]` (`< 0.03 dB` quantization loss vs infinite
/// precision) and decodes arbitrary frame lengths in constant `1 KiB` survivor SRAM.
#[esp_hal::ram]
pub fn viterbi_decode_soft_pie_i8(
    llrs: &[i8],
    rate: CodeRate,
    data_bytes: usize,
    scratch: &mut ViterbiScratch,
    out_bytes: &mut [u8],
) -> Option<usize> {
    const NEG_INF: i8 = -120;
    const TAIL_BITS: usize = 6;

    let data_bits = data_bytes.checked_mul(8)?;
    let total_steps = data_bits.checked_add(TAIL_BITS)?;
    let expected_llrs = rate.coded_len(data_bits);
    if out_bytes.len() < data_bytes || llrs.len() < expected_llrs {
        return None;
    }

    out_bytes[..data_bytes].fill(0);

    let mut max_abs = 0u8;
    let (chunks4, rem) = llrs[..expected_llrs].as_chunks::<4>();
    for c in chunks4 {
        let m0 = c[0].unsigned_abs().max(c[1].unsigned_abs());
        let m1 = c[2].unsigned_abs().max(c[3].unsigned_abs());
        max_abs = max_abs.max(m0.max(m1));
    }
    for &v in rem {
        max_abs = max_abs.max(v.unsigned_abs());
    }
    let sh: u8 = if max_abs <= 15 {
        0
    } else if max_abs <= 31 {
        1
    } else if max_abs <= 63 {
        2
    } else {
        3
    };

    let mut pm_buf = Align16([NEG_INF; 128]);
    pm_buf.0[0] = 0;
    let mut l_pairs = [0i8; VITERBI_WIN_STEPS * 2];
    let survivors = scratch.survivors_mut();
    let mut in_pos = 0usize;
    let mut hist_len = 0usize;
    let mut hist_start = 0usize;
    let mut next_step = 0usize;
    let direct_r12 = matches!(rate, CodeRate::R1_2) && sh == 0;

    while next_step < total_steps {
        let chunk = (total_steps - next_step).min(VITERBI_WIN_STEPS - hist_len);
        let pair_ptr = if direct_r12 {
            let p = llrs[in_pos..].as_ptr();
            in_pos += chunk * 2;
            p
        } else {
            depuncture_chunk_i8(llrs, rate, &mut in_pos, next_step, chunk, sh, &mut l_pairs);
            l_pairs.as_ptr()
        };

        // SAFETY: `pm_buf` and `VITERBI_I8_TABLES` are 16-byte aligned; `pair_ptr` covers
        // `chunk * 2` bytes; `survivors[hist_len..]` has `>= chunk` elements; every
        // non-final `chunk` is even (`128` or `64`) so `cur_pm` returns to `pm_buf[0..64]`.
        unsafe {
            pie_viterbi_k7_i8_run(
                pair_ptr,
                chunk as u32,
                survivors[hist_len..].as_mut_ptr(),
                pm_buf.0.as_mut_ptr(),
                VITERBI_I8_TABLES.0.as_ptr(),
            );
        }
        hist_len += chunk;
        next_step += chunk;

        if next_step == total_steps {
            viterbi_traceback_final(survivors, hist_len, hist_start, data_bits, out_bytes);
        } else {
            let mut best_state = 0usize;
            let mut best_pm = pm_buf.0[0];
            for (s, &pm) in pm_buf.0.iter().enumerate().skip(1) {
                if pm > best_pm {
                    best_pm = pm;
                    best_state = s;
                }
            }
            viterbi_traceback_window(
                survivors, hist_len, hist_start, data_bits, best_state, out_bytes,
            );
            let emit_cnt = hist_len - VITERBI_TB_DEPTH;
            survivors.copy_within(emit_cnt..hist_len, 0);
            hist_start += emit_cnt;
            hist_len = VITERBI_TB_DEPTH;
        }
    }

    Some(data_bytes)
}

/// IRAM 128-bit PIE `ee.vadds.s8` Chase-Combining HARQ soft-LLR accumulation
/// (`16` LLRs / 3 cycles, safe for arbitrary slice alignments).
#[esp_hal::ram]
pub(crate) fn chase_combine_llrs_pie(acc: &mut [i8], incoming: &[i8]) {
    let n = acc.len().min(incoming.len());
    if n == 0 {
        return;
    }
    let mut pos = 0usize;
    if (acc.as_ptr() as usize).is_multiple_of(16) && (incoming.as_ptr() as usize).is_multiple_of(16)
    {
        let vecs = n >> 4;
        if vecs > 0 {
            // SAFETY: Both pointers are 16-byte aligned and cover `vecs * 16 <= n` bytes.
            unsafe {
                pie_vadds_s8_aligned(acc.as_mut_ptr(), incoming.as_ptr(), vecs as u32);
            }
            pos = vecs << 4;
        }
    } else {
        let mut a_blk = Align16([0i8; 256]);
        let mut b_blk = Align16([0i8; 256]);
        while pos + 16 <= n {
            let take = (n - pos).min(256) & !15;
            a_blk.0[..take].copy_from_slice(&acc[pos..pos + take]);
            b_blk.0[..take].copy_from_slice(&incoming[pos..pos + take]);
            // SAFETY: `a_blk` and `b_blk` are 16-byte aligned with `take` a multiple of 16.
            unsafe {
                pie_vadds_s8_aligned(a_blk.0.as_mut_ptr(), b_blk.0.as_ptr(), (take >> 4) as u32);
            }
            acc[pos..pos + take].copy_from_slice(&a_blk.0[..take]);
            pos += take;
        }
    }
    while pos < n {
        acc[pos] = acc[pos].saturating_add(incoming[pos]);
        pos += 1;
    }
}
