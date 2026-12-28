//! `ESP32-S3` dual-core `80 MS/s` zero-hop 2.4 GHz ISM real-time spectrum analyzer (RTSA)
//! and on-silicon DSP microbenchmark (`FFT`, `Viterbi`, `HW AES-128`, `CSS dechirp`, `HARQ`).
//!
//! Parks the LO at `2,441 MHz` with the `40 MHz` analog RX filter wide open, captures
//! 512 IQ samples (`6.4 us` @ `80 MS/s`), and runs two 256-pt PIE FFTs in parallel across
//! Core 0 and Core 1 to cover `2,402..=2,480 MHz` in one shot.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::Uart;
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::pie::{
    Esp32S3Pie, fft256_power_dual_core_512, harvest_dual_fft256_acc, run_dual_fft256_worker_loop,
    viterbi_decode_soft_pie_i8, viterbi_decode_soft_pie_s16,
};
use sdr_core::{
    CodeRate, Complex32, DEFAULT_RX_GAIN_PCT, DspAccel, ISM_BINS, LoMode, SIN256_Q15, Sample,
    ScalarDsp, Spectrum83, ViterbiScratch, conv_encode_bytes, fft_bfp, viterbi_decode_soft,
};
use static_cell::ConstStaticCell;

const BAR_CHARS: &[u8; 10] = b" .:-=+*#%@";
const SCAN_LO_HZ: u32 = 2_441_000_000;
const SCAN_LO_KHZ: u32 = SCAN_LO_HZ / 1_000;

static VITERBI_SCRATCH: ConstStaticCell<ViterbiScratch> =
    ConstStaticCell::new(ViterbiScratch::new());
static CORE1_STACK: ConstStaticCell<Stack<8_192>> = ConstStaticCell::new(Stack::new());

fn bench_fft_size<const N: usize>(tone_k: usize, iters: u32) -> (u64, u64, i64, i32) {
    let mut base = [Complex32::ZERO; N];
    for (n, slot) in base.iter_mut().enumerate() {
        let idx = (n * tone_k * (256 / N).max(1)) & 255;
        *slot = Complex32::new(
            i32::from(SIN256_Q15[(idx + 64) & 255]) >> 7,
            i32::from(SIN256_Q15[idx]) >> 7,
        );
    }
    let mut ref_buf = base;
    let mut ref_exp = 0u8;
    let t_s = Instant::now();
    for _ in 0..iters {
        ref_buf = base;
        ref_exp = fft_bfp(&mut ref_buf);
    }
    let scalar_us_x10 = (t_s.elapsed().as_micros() * 10) / u64::from(iters);

    let mut max_err = 0i64;
    let mut sink = 0i32;
    let t_p = Instant::now();
    for _ in 0..iters {
        let mut work = base;
        let exp = Esp32S3Pie.fft_bfp(&mut work);
        sink = sink.wrapping_add(work[tone_k % N].re);
        if max_err == 0 {
            for (a, b) in ref_buf.iter().zip(&work) {
                let ar = i64::from(a.re) << ref_exp;
                let ai = i64::from(a.im) << ref_exp;
                let br = i64::from(b.re) << exp;
                let bi = i64::from(b.im) << exp;
                max_err = max_err.max((ar - br).abs()).max((ai - bi).abs());
            }
        }
    }
    let pie_us_x10 = (t_p.elapsed().as_micros() * 10) / u64::from(iters);
    (scalar_us_x10, pie_us_x10, max_err, sink)
}

#[repr(align(16))]
struct AlignedLlrs([i8; 2_048]);

#[allow(clippy::too_many_lines)]
fn run_dsp_microbench(uart: &mut Uart<'_, esp_hal::Blocking>) {
    let vit_scratch = VITERBI_SCRATCH.take();

    let (s64, p64, e64, sink64) = bench_fft_size::<64>(7, 100);
    let (s256, p256, e256, sink256) = bench_fft_size::<256>(13, 50);
    let (s512, p512, e512, _) = bench_fft_size::<512>(19, 20);
    let _ = writeln!(
        uart,
        "[dsp-bench] fft64: scalar={}.{}us PIE={}.{}us(err={e64}) | fft256: scalar={}.{}us PIE={}.{}us(err={e256}) | fft512: scalar={}.{}us PIE={}.{}us(err={e512})",
        s64 / 10,
        s64 % 10,
        p64 / 10,
        p64 % 10,
        s256 / 10,
        s256 % 10,
        p256 / 10,
        p256 % 10,
        s512 / 10,
        s512 % 10,
        p512 / 10,
        p512 % 10,
    );

    let msg = *b"esp32-sdr-rs K=7 soft FEC 32B!!0";
    let mut coded = [0u8; 540];
    let n_coded = conv_encode_bytes(&msg, CodeRate::R1_2, &mut coded);
    let mut llrs = [0i8; 540];
    for (dst, &b) in llrs[..n_coded].iter_mut().zip(&coded[..n_coded]) {
        *dst = if b != 0 { 48 } else { -48 };
    }
    for pos in [18usize, 21, 25, 29] {
        llrs[pos] = -llrs[pos];
    }

    let mut decoded = [0u8; 32];
    let t2 = Instant::now();
    let mut vit_ok = true;
    for _ in 0..20 {
        vit_ok &= viterbi_decode_soft(
            &llrs[..n_coded],
            CodeRate::R1_2,
            msg.len(),
            vit_scratch,
            &mut decoded,
        ) == Some(msg.len())
            && decoded == msg;
    }
    let vit32_us = t2.elapsed().as_micros() / 20;

    let mut decoded_s16 = [0u8; 32];
    let t3 = Instant::now();
    let mut s16_ok = true;
    for _ in 0..50 {
        s16_ok &= viterbi_decode_soft_pie_s16(
            &llrs[..n_coded],
            CodeRate::R1_2,
            msg.len(),
            vit_scratch,
            &mut decoded_s16,
        ) == Some(msg.len())
            && decoded_s16 == msg;
    }
    let pie32_s16_us = t3.elapsed().as_micros() / 50;

    let mut decoded_i8 = [0u8; 32];
    let t4 = Instant::now();
    let mut i8_ok = true;
    for _ in 0..100 {
        i8_ok &= viterbi_decode_soft_pie_i8(
            &llrs[..n_coded],
            CodeRate::R1_2,
            msg.len(),
            vit_scratch,
            &mut decoded_i8,
        ) == Some(msg.len())
            && decoded_i8 == msg;
    }
    let pie32_i8_us = t4.elapsed().as_micros() / 100;

    let _ = writeln!(
        uart,
        "[dsp-bench] vit32: scalar={vit32_us}us(ok={vit_ok}) PIE_s16={pie32_s16_us}us(ok={s16_ok}) PIE_i8={pie32_i8_us}us(ok={i8_ok} speedup={}x) sink=({sink64},{sink256})",
        vit32_us / pie32_i8_us.max(1)
    );

    // Long-frame (256 B = 2,054 trellis steps -> 11 sliding-window emits) punctured R2/3 & R3/4
    // PIE check with noisy non-power-of-two LLRs (sh=3) compared against scalar `viterbi_decode_soft`.
    let mut long_msg = [0u8; 256];
    for (i, b) in long_msg.iter_mut().enumerate() {
        *b = ((i * 73) ^ (i >> 2) ^ 0xA5) as u8;
    }
    let mut long_coded = [0u8; 3_100];
    let mut long_llrs = [0i8; 3_100];
    let mut long_out = [0u8; 256];
    let mut long_scalar = [0u8; 256];
    let mut lfsr = 0x5EED_CAFEu32;
    let mut next_noise = |amp: i32| -> i32 {
        lfsr ^= lfsr << 13;
        lfsr ^= lfsr >> 17;
        lfsr ^= lfsr << 5;
        let span = amp * 2 + 1;
        ((lfsr as i32).rem_euclid(span)) - amp
    };

    let n23 = conv_encode_bytes(&long_msg, CodeRate::R2_3, &mut long_coded);
    for (k, (dst, &b)) in long_llrs[..n23]
        .iter_mut()
        .zip(&long_coded[..n23])
        .enumerate()
    {
        let base = if b != 0 { 43i32 } else { -43i32 };
        // Non-multiple peak (`|75| -> sh=3`) + noisy weak LLRs exercising round-to-nearest shift.
        let val = if k == 0 {
            if b != 0 { 75 } else { -75 }
        } else {
            (base + next_noise(49)).clamp(-127, 127)
        };
        *dst = val as i8;
    }
    let r23_scalar_ok = viterbi_decode_soft(
        &long_llrs[..n23],
        CodeRate::R2_3,
        long_msg.len(),
        vit_scratch,
        &mut long_scalar,
    ) == Some(long_msg.len())
        && long_scalar == long_msg;
    let t23 = Instant::now();
    let r23_ok = viterbi_decode_soft_pie_i8(
        &long_llrs[..n23],
        CodeRate::R2_3,
        long_msg.len(),
        vit_scratch,
        &mut long_out,
    ) == Some(long_msg.len())
        && long_out == long_scalar
        && r23_scalar_ok;
    let r23_us = t23.elapsed().as_micros();

    let n34 = conv_encode_bytes(&long_msg, CodeRate::R3_4, &mut long_coded);
    for (k, (dst, &b)) in long_llrs[..n34]
        .iter_mut()
        .zip(&long_coded[..n34])
        .enumerate()
    {
        let base = if b != 0 { 47i32 } else { -47i32 };
        let val = if k == 0 {
            if b != 0 { 75 } else { -75 }
        } else {
            (base + next_noise(43)).clamp(-127, 127)
        };
        *dst = val as i8;
    }
    let r34_scalar_ok = viterbi_decode_soft(
        &long_llrs[..n34],
        CodeRate::R3_4,
        long_msg.len(),
        vit_scratch,
        &mut long_scalar,
    ) == Some(long_msg.len())
        && long_scalar == long_msg;
    let t34 = Instant::now();
    let r34_ok = viterbi_decode_soft_pie_i8(
        &long_llrs[..n34],
        CodeRate::R3_4,
        long_msg.len(),
        vit_scratch,
        &mut long_out,
    ) == Some(long_msg.len())
        && long_out == long_scalar
        && r34_scalar_ok;
    let r34_us = t34.elapsed().as_micros();
    let _ = writeln!(
        uart,
        "[dsp-bench] vit256_pie_i8: R2/3={r23_us}us(ok={r23_ok} sc={r23_scalar_ok}) R3/4={r34_us}us(ok={r34_ok} sc={r34_scalar_ok})"
    );

    // Hardware AES-128 verification (FIPS-197 Appendix B test vector) + throughput.
    let aes_key: [u8; 16] = [
        0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f,
        0x3c,
    ];
    let aes_pt: [u8; 16] = [
        0x32, 0x43, 0xf6, 0xa8, 0x88, 0x5a, 0x30, 0x8d, 0x31, 0x31, 0x98, 0xa2, 0xe0, 0x37, 0x07,
        0x34,
    ];
    let aes_exp: [u8; 16] = [
        0x39, 0x25, 0x84, 0x1d, 0x02, 0xdc, 0x09, 0xfb, 0xdc, 0x11, 0x85, 0x97, 0x19, 0x6a, 0x0b,
        0x32,
    ];
    let mut aes_blk = aes_pt;
    let aes_ok = Esp32S3Pie.aes128_encrypt_block_opt(&aes_key, &mut aes_blk) && aes_blk == aes_exp;
    let t_aes = Instant::now();
    for _ in 0..1_000 {
        let mut b = aes_pt;
        let _ = Esp32S3Pie.aes128_encrypt_block_opt(&aes_key, &mut b);
    }
    let aes_ns = t_aes.elapsed().as_micros();

    // Fused PIE dechirp + 512-pt FFT + peak search vs ScalarDsp.
    let mut chips512 = [Sample::ZERO; 512];
    let mut ref512_c = [Sample::ZERO; 512];
    for i in 0..512 {
        let p = (i * 19) & 255;
        chips512[i] = Sample::new(SIN256_Q15[(p + 64) & 255] >> 7, SIN256_Q15[p] >> 7);
        ref512_c[i] = Sample::new(SIN256_Q15[(p + 64) & 255], -SIN256_Q15[p]);
    }
    let mut dc_work = [Complex32::ZERO; 512];
    let t_sc = Instant::now();
    let (_, sc_bin, _, _) = ScalarDsp.dechirp_and_fft_peak_bfp(&chips512, &ref512_c, &mut dc_work);
    let sc_dechirp_us = t_sc.elapsed().as_micros();
    let t_pie = Instant::now();
    let mut pie_bin = 0usize;
    for _ in 0..20 {
        let (_, b, _, _) = Esp32S3Pie.dechirp_and_fft_peak_bfp(&chips512, &ref512_c, &mut dc_work);
        pie_bin = b;
    }
    let pie_dechirp_us = t_pie.elapsed().as_micros() / 20;

    // PIE Chase-Combining HARQ (2,048 16-byte-aligned soft LLRs -> fast `ee.vadds.s8` path).
    let mut llr_acc = AlignedLlrs([100i8; 2_048]);
    let llr_inc = AlignedLlrs([50i8; 2_048]);
    let t_ch = Instant::now();
    for _ in 0..100 {
        Esp32S3Pie.chase_combine_llrs_i8(&mut llr_acc.0, &llr_inc.0);
    }
    let chase_us_x10 = t_ch.elapsed().as_micros() / 10;
    let chase_ok = llr_acc.0[0] == 127 && llr_acc.0[2_047] == 127;

    let _ = writeln!(
        uart,
        "[dsp-bench] hw_aes128: ok={aes_ok} {aes_ns}ns/blk | dechirp512+fft: scalar={sc_dechirp_us}us(bin={sc_bin}) PIE={pie_dechirp_us}us(bin={pie_bin}) | chase2048: {}.{}us(ok={chase_ok})",
        chase_us_x10 / 10,
        chase_us_x10 % 10
    );
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "scan-rtsa",
        2_406_000,
        Some(DEFAULT_RX_GAIN_PCT),
    ));
    run_dsp_microbench(&mut ctx.uart);

    // Self-test 5/6 LO divider (EU DECT Ch0 = 1897.344 MHz) & direct SDM lock on 2441 MHz.
    let f_before = ctx.radio.read_bb_filters();
    let dect_lock = ctx.radio.tune_hz_direct(1_897_344_000, LoMode::FiveSixths);
    let ism_lock = ctx.radio.tune_hz_direct(SCAN_LO_HZ, LoMode::Normal);
    ctx.radio.set_rx_wideband_40m(true, 0);
    let f_after = ctx.radio.read_bb_filters();
    let _ = writeln!(
        ctx.uart,
        "[scan80] 5/6-LO DECT 1897.344MHz={:?} | direct-SDM 2441MHz={:?} | bb_filt {:?} -> {:?}",
        dect_lock.map(|p| p.lo_hz),
        ism_lock.map(|p| p.lo_hz),
        f_before,
        f_after
    );
    let _ = writeln!(
        ctx.uart,
        "[scan80] dual-core 80.000 MS/s zero-hop 2.4 GHz ISM RTSA active (LO=2441MHz, 2402..=2480MHz)"
    );

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), || run_dual_fft256_worker_loop())
        .expect("start Core 1 RTSA PIE FFT");

    let mut spec = Spectrum83::new();
    let mut acc0 = [0u64; 256];
    let mut merged_acc = [0u64; 256];
    let mut job_seq: u32 = 0;
    let mut sweep_idx: u32 = 0;
    let mut sweeps_sec: u32 = 0;
    let mut last_print = Instant::now();

    loop {
        let t_sweep = Instant::now();
        let cap = ctx.radio.capture_raw_80m(512);
        let cap_us = t_sweep.elapsed().as_micros();

        let mut fft_us: u64 = 0;
        if let Ok(raw) = cap
            && raw.len() >= 512
        {
            let t_c = Instant::now();
            fft256_power_dual_core_512(raw, &mut job_seq, &mut acc0);
            fft_us = t_c.elapsed().as_micros();
        }
        let total_us = t_sweep.elapsed().as_micros();
        sweep_idx = sweep_idx.wrapping_add(1);
        sweeps_sec = sweeps_sec.wrapping_add(1);

        if last_print.elapsed() >= Duration::from_secs(1) {
            harvest_dual_fft256_acc(&mut acc0, &mut merged_acc);
            spec.clear();
            spec.apply_bin_acc_80m(
                SCAN_LO_KHZ,
                39,
                (sweeps_sec.saturating_mul(2).max(1)) as usize,
                &merged_acc,
            );

            let (quiet_bin, quiet_q4) = spec.quietest_bin(2, ISM_BINS - 3);
            let mut pk_bin = 2usize;
            let mut pk_q4 = i16::MIN;
            for (i, &p) in spec
                .power_db_q4
                .iter()
                .enumerate()
                .take(ISM_BINS - 2)
                .skip(2)
            {
                if p > pk_q4 {
                    pk_q4 = p;
                    pk_bin = i;
                }
            }
            let (best3_bin, best3_q4) = spec.best_clear_channel(1);
            let (best5_bin, best5_q4) = spec.best_clear_channel(2);

            let mut bar = [b' '; ISM_BINS];
            for (i, slot) in bar.iter_mut().enumerate() {
                if spec.frames[i] == 0 {
                    *slot = b'.';
                    continue;
                }
                let delta_db = (i32::from(spec.power_db_q4[i]) - i32::from(quiet_q4)) >> 4;
                let level = (delta_db / 4).clamp(0, 9) as usize;
                *slot = BAR_CHARS[level];
            }
            let bar_str = core::str::from_utf8(&bar).unwrap_or("");
            let span_db = (i32::from(pk_q4) - i32::from(quiet_q4)) >> 4;
            let b3_db = (i32::from(best3_q4) - i32::from(quiet_q4)) >> 4;
            let b5_db = (i32::from(best5_q4) - i32::from(quiet_q4)) >> 4;

            let _ = writeln!(
                ctx.uart,
                "[scan80 #{sweep_idx} {sweeps_sec}sw/s] total={total_us}us (cap={cap_us}us dual-fft={fft_us}us) peak={}MHz(+{span_db}dB) quiet={}MHz best3={}MHz(+{b3_db}dB) best5={}MHz(+{b5_db}dB)",
                2_400 + pk_bin,
                2_400 + quiet_bin,
                2_400 + best3_bin,
                2_400 + best5_bin
            );
            let _ = writeln!(ctx.uart, "[2400..2482] |{bar_str}|");
            sweeps_sec = 0;
            last_print = Instant::now();
        }
    }
}
