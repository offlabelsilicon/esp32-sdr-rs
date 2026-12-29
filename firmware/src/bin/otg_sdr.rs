//! Dual-core native USB-OTG (`12 Mbps` Full-Speed Bulk) raw SDR streamer & `80 MHz` RTSA
//! waterfall for `ESP32-S3`.
//!
//! Architecture:
//! - **Core 0 (IRAM RF DMA + DSP):** Drives [`SocRadio`] (`16 MS/s` gapless circular DMA or
//!   `80 MS/s` wideband capture), performs on-the-fly CIC/boxcar decimation with DC tracking or
//!   PIE 256-pt FFT power accumulation, and pushes 512-byte chunks into a lock-free SPSC ring.
//! - **Core 1 (`UsbOtgSerial` + DWC2 `Priority::max()` IRQ):** Services USB-OTG CDC-ACM
//!   exclusively on Core 1 so Core 0 experiences zero Flash/IRQ DMA overruns (`ovr = 0`), drains
//!   the SPSC stream to host Bulk IN, and parses newline-delimited ASCII control commands:
//!   - `S` — Stop streaming (idle)
//!   - `T` — Raw USB-OTG Bulk IN throughput benchmark (deterministic 512 B blocks)
//!   - `I [decim]` — Continuous gapless `cs8` (`i8, i8`) IQ stream (`16 MS/s / decim`, default `40` = `400 kS/s`)
//!   - `W [avg]` — Continuous `80 MHz` (`2401..2481 MHz`, 256 bins × `u8`) RTSA waterfall (`[0xAA, 0x55, seq:u16, ovr:u16, avg:u16, bins:256]`)
//!   - `B` — One-shot `80 MS/s` (`16,383` samples = `204.8 us`, `±35 MHz` usable BW) `cs8` burst dump (`"ESP32IQ8" + freq_khz + rate_khz + 32,766 B`)
//!   - `F <khz>` — Tune LO frequency (e.g. `F 2422000`)
//!   - `G <0..100>` — Set manual RX gain % (`255` = auto AGC)
//!   - `R <0..63>` — Set analog `I2C_BB_FILTER` RX RC code (`0` = widest, `63` = narrowest)
//!   - `D` — One-shot RF/AGC `[27:20]` gain-index + IQ DC/RMS diagnostic dump over UART0

#![no_std]
#![no_main]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::esp32s3::usb_otg::{USB_OTG_EP_OUT_BUF_LEN, UsbOtgSerial};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::SpscChannel;
use sdr_core::{Complex32, DspAccel, LoMode, Radio, Sample, power_to_db_q4};
use static_cell::{ConstStaticCell, StaticCell};

const CHUNK_BYTES: usize = 512;
const STREAM_SLOTS: usize = 32;
const SCAN_LO_HZ: u32 = 2_441_000_000;

const MODE_IDLE: u32 = 0;
const MODE_THROUGHPUT: u32 = 1;
const MODE_IQ_CS8: u32 = 2;
const MODE_RTSA_80M: u32 = 3;
const MODE_BURST_80M: u32 = 4;
const MODE_BURST_DRAIN: u32 = 5;
const MODE_DIAG: u32 = 6;

#[derive(Clone, Copy)]
struct StreamChunk {
    epoch: u32,
    len: u16,
    data: [u8; CHUNK_BYTES],
}

impl StreamChunk {
    const EMPTY: Self = Self {
        epoch: 0,
        len: 0,
        data: [0; CHUNK_BYTES],
    };
}

static STREAM_RING: SpscChannel<StreamChunk, STREAM_SLOTS> = SpscChannel::new();
static USB_OTG_EP_BUF: ConstStaticCell<[u8; USB_OTG_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_OTG_EP_OUT_BUF_LEN]);
static USB_OTG_CELL: StaticCell<UsbOtgSerial<'static>> = StaticCell::new();
static CORE1_STACK: ConstStaticCell<Stack<8_192>> = ConstStaticCell::new(Stack::new());

static TARGET_MODE: AtomicU32 = AtomicU32::new(MODE_IDLE);
static TARGET_FREQ_KHZ: AtomicU32 = AtomicU32::new(2_422_000);
static TARGET_GAIN_PCT: AtomicU32 = AtomicU32::new(30);
static TARGET_FILTER_CODE: AtomicU32 = AtomicU32::new(63);
static TARGET_DECIM: AtomicU32 = AtomicU32::new(40);
static TARGET_RTSA_AVG: AtomicU32 = AtomicU32::new(8);
static CFG_GEN: AtomicU32 = AtomicU32::new(0);
static BURST_SEQ: AtomicU32 = AtomicU32::new(0);
static FLUSH_SEQ: AtomicU32 = AtomicU32::new(0);

static STAT_DMA_OVR: AtomicU32 = AtomicU32::new(0);
static STAT_RING_DROPS: AtomicU32 = AtomicU32::new(0);
static STAT_CHUNKS_TX: AtomicU32 = AtomicU32::new(0);
static STAT_USB_BYTES: AtomicU32 = AtomicU32::new(0);

/// IRAM-resident `16 MS/s` IQ10 boxcar/CIC-1 decimator (`~5 cycles/sample` @ `240 MHz` vs
/// `15 cycles/sample` DMA budget -> zero overruns up to the full `400 kS/s` USB-OTG ceiling).
#[esp_hal::ram]
#[allow(clippy::too_many_arguments)]
fn decimate_iq10_to_cs8_iram(
    raw: &[u32],
    decim: usize,
    shift: u32,
    stream_gen: u32,
    acc_i: &mut i32,
    acc_q: &mut i32,
    acc_n: &mut usize,
    dc_re_q8: &mut i32,
    dc_im_q8: &mut i32,
    out_buf: &mut [u8; CHUNK_BYTES],
    out_pos: &mut usize,
    prod: &mut esp32_sdr_fw::hal::spsc::SpscProducer<'_, StreamChunk, STREAM_SLOTS>,
) {
    let mut ai = *acc_i;
    let mut aq = *acc_q;
    let mut an = *acc_n;
    let mut dci = *dc_re_q8;
    let mut dcq = *dc_im_q8;
    let mut pos = *out_pos;
    let mut idx = 0usize;
    let len = raw.len();

    while idx < len {
        let rem = decim - an;
        let avail = len - idx;
        let take = avail.min(rem);
        for &w in &raw[idx..idx + take] {
            let wi = w as i32;
            ai += (wi << 22) >> 22;
            aq += (wi << 12) >> 22;
        }
        idx += take;
        an += take;
        if an == decim {
            let si = ai >> shift;
            let sq = aq >> shift;
            dci += si - (dci >> 8);
            dcq += sq - (dcq >> 8);
            let ci = (si - (dci >> 8)).clamp(-127, 127) as i8;
            let cq = (sq - (dcq >> 8)).clamp(-127, 127) as i8;
            out_buf[pos] = ci as u8;
            out_buf[pos + 1] = cq as u8;
            pos += 2;
            ai = 0;
            aq = 0;
            an = 0;
            if pos == CHUNK_BYTES {
                let pushed = prod.try_push_with(|slot| {
                    let dst = slot.write(StreamChunk::EMPTY);
                    dst.epoch = stream_gen;
                    dst.len = CHUNK_BYTES as u16;
                    dst.data.copy_from_slice(out_buf);
                    dst
                });
                if pushed {
                    STAT_CHUNKS_TX.fetch_add(1, Ordering::Relaxed);
                } else {
                    STAT_RING_DROPS.fetch_add(1, Ordering::Relaxed);
                }
                pos = 0;
            }
        }
    }

    *acc_i = ai;
    *acc_q = aq;
    *acc_n = an;
    *dc_re_q8 = dci;
    *dc_im_q8 = dcq;
    *out_pos = pos;
}

fn parse_u32(s: &[u8]) -> Option<u32> {
    let mut i = 0;
    while i < s.len() && s[i] == b' ' {
        i += 1;
    }
    if i >= s.len() {
        return None;
    }
    let mut val = 0u32;
    let mut any = false;
    while i < s.len() && s[i].is_ascii_digit() {
        val = val
            .saturating_mul(10)
            .saturating_add(u32::from(s[i] - b'0'));
        any = true;
        i += 1;
    }
    any.then_some(val)
}

fn handle_cmd_line(line: &[u8]) {
    let mut start = 0;
    while start < line.len() && (line[start] == b' ' || line[start] == b'\r') {
        start += 1;
    }
    if start >= line.len() {
        return;
    }
    let cmd = line[start].to_ascii_uppercase();
    let rest = &line[start + 1..];
    match cmd {
        b'S' => {
            TARGET_MODE.store(MODE_IDLE, Ordering::Release);
            FLUSH_SEQ.fetch_add(1, Ordering::AcqRel);
            CFG_GEN.fetch_add(1, Ordering::AcqRel);
        }
        b'T' => {
            STAT_USB_BYTES.store(0, Ordering::Relaxed);
            TARGET_MODE.store(MODE_THROUGHPUT, Ordering::Release);
            FLUSH_SEQ.fetch_add(1, Ordering::AcqRel);
            CFG_GEN.fetch_add(1, Ordering::AcqRel);
        }
        b'I' => {
            if let Some(d) = parse_u32(rest) {
                TARGET_DECIM.store(d.clamp(16, 512), Ordering::Release);
            }
            STAT_DMA_OVR.store(0, Ordering::Relaxed);
            STAT_RING_DROPS.store(0, Ordering::Relaxed);
            STAT_CHUNKS_TX.store(0, Ordering::Relaxed);
            STAT_USB_BYTES.store(0, Ordering::Relaxed);
            TARGET_MODE.store(MODE_IQ_CS8, Ordering::Release);
            FLUSH_SEQ.fetch_add(1, Ordering::AcqRel);
            CFG_GEN.fetch_add(1, Ordering::AcqRel);
        }
        b'W' => {
            if let Some(a) = parse_u32(rest) {
                TARGET_RTSA_AVG.store(a.clamp(1, 256), Ordering::Release);
            }
            STAT_DMA_OVR.store(0, Ordering::Relaxed);
            STAT_RING_DROPS.store(0, Ordering::Relaxed);
            STAT_CHUNKS_TX.store(0, Ordering::Relaxed);
            STAT_USB_BYTES.store(0, Ordering::Relaxed);
            TARGET_MODE.store(MODE_RTSA_80M, Ordering::Release);
            FLUSH_SEQ.fetch_add(1, Ordering::AcqRel);
            CFG_GEN.fetch_add(1, Ordering::AcqRel);
        }
        b'B' => {
            TARGET_MODE.store(MODE_BURST_80M, Ordering::Release);
            FLUSH_SEQ.fetch_add(1, Ordering::AcqRel);
            BURST_SEQ.fetch_add(1, Ordering::AcqRel);
            CFG_GEN.fetch_add(1, Ordering::AcqRel);
        }
        b'F' => {
            if let Some(f) = parse_u32(rest)
                && (1_842_000..=2_790_000).contains(&f)
            {
                TARGET_FREQ_KHZ.store(f, Ordering::Release);
                CFG_GEN.fetch_add(1, Ordering::AcqRel);
            }
        }
        b'G' => {
            if let Some(g) = parse_u32(rest)
                && (g <= 100 || g == 255)
            {
                TARGET_GAIN_PCT.store(g, Ordering::Release);
                CFG_GEN.fetch_add(1, Ordering::AcqRel);
            }
        }
        b'R' => {
            if let Some(r) = parse_u32(rest) {
                TARGET_FILTER_CODE.store(r.min(63), Ordering::Release);
                CFG_GEN.fetch_add(1, Ordering::AcqRel);
            }
        }
        b'D' => {
            TARGET_MODE.store(MODE_DIAG, Ordering::Release);
            FLUSH_SEQ.fetch_add(1, Ordering::AcqRel);
            CFG_GEN.fetch_add(1, Ordering::AcqRel);
        }
        _ => {}
    }
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig {
        app_name: "otg-sdr",
        freq_khz: 2_422_000,
        rx_gain_pct: Some(30),
        uart_baud: 115_200,
        enable_uart_rx: false,
    });
    ctx.radio.set_rx_filter_code(63);

    let ep_buf = USB_OTG_EP_BUF.take();
    let unstarted_otg =
        UsbOtgSerial::init_unstarted(&USB_OTG_CELL, ctx.usb_fs, ctx.gpio20, ctx.gpio19, ep_buf);

    let (mut prod, mut cons) = STREAM_RING.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let otg = unstarted_otg.into_device();
            let mut cmd_buf = [0u8; 64];
            let mut cmd_len = 0usize;
            let mut bench_block = [0u8; CHUNK_BYTES];
            for (i, b) in bench_block.iter_mut().enumerate() {
                *b = (i & 0xFF) as u8;
            }
            let mut bench_seq = 0u32;
            let mut pending = [0u8; CHUNK_BYTES];
            let mut pend_off = 0usize;
            let mut pend_len = 0usize;
            let mut seen_flush = FLUSH_SEQ.load(Ordering::Acquire);

            loop {
                otg.poll();

                while let Some(b) = otg.try_read_byte() {
                    if b == b'\n' || b == b'\r' {
                        if cmd_len > 0 {
                            handle_cmd_line(&cmd_buf[..cmd_len]);
                            cmd_len = 0;
                        }
                    } else if cmd_len < cmd_buf.len() {
                        cmd_buf[cmd_len] = b;
                        cmd_len += 1;
                    }
                }

                let flush_seq = FLUSH_SEQ.load(Ordering::Acquire);
                if flush_seq != seen_flush {
                    seen_flush = flush_seq;
                    pend_off = 0;
                    pend_len = 0;
                    while cons.try_consume(|_| {}) {}
                }

                if !otg.is_configured() {
                    pend_off = 0;
                    pend_len = 0;
                    while cons.try_consume(|_| {}) {}
                    continue;
                }

                let mode = TARGET_MODE.load(Ordering::Acquire);
                if mode == MODE_IDLE {
                    pend_off = 0;
                    pend_len = 0;
                    while cons.try_consume(|_| {}) {}
                    continue;
                }
                if mode == MODE_BURST_DRAIN && pend_off >= pend_len && !cons.is_ready() {
                    let _ = TARGET_MODE.compare_exchange(
                        MODE_BURST_DRAIN,
                        MODE_IDLE,
                        Ordering::AcqRel,
                        Ordering::Relaxed,
                    );
                    continue;
                }

                if mode == MODE_THROUGHPUT {
                    bench_block[0..4].copy_from_slice(&bench_seq.to_le_bytes());
                    let mut sent = 0usize;
                    while sent < CHUNK_BYTES {
                        let n = otg.try_write_chunk(&bench_block[sent..]);
                        if n == 0 {
                            break;
                        }
                        sent += n;
                        STAT_USB_BYTES.fetch_add(n as u32, Ordering::Relaxed);
                        otg.poll();
                        if TARGET_MODE.load(Ordering::Relaxed) != MODE_THROUGHPUT {
                            break;
                        }
                    }
                    if sent == CHUNK_BYTES {
                        bench_seq = bench_seq.wrapping_add(1);
                    }
                    continue;
                }

                // Drain pending slice into USB TX ring first.
                if pend_off < pend_len {
                    let n = otg.try_write_chunk(&pending[pend_off..pend_len]);
                    pend_off += n;
                    STAT_USB_BYTES.fetch_add(n as u32, Ordering::Relaxed);
                    continue;
                }

                // Pop next chunk from Core 0 SPSC, discarding any late chunk from a prior mode.
                let mut popped = false;
                let _ = cons.try_consume(|chunk| {
                    if chunk.epoch != seen_flush {
                        return;
                    }
                    let len = usize::from(chunk.len).min(CHUNK_BYTES);
                    let n = otg.try_write_chunk(&chunk.data[..len]);
                    STAT_USB_BYTES.fetch_add(n as u32, Ordering::Relaxed);
                    if n < len {
                        pending[..len - n].copy_from_slice(&chunk.data[n..len]);
                        pend_off = 0;
                        pend_len = len - n;
                    }
                    popped = true;
                });
                if popped {
                    otg.poll();
                }
            }
        })
        .expect("start Core 1 otg-sdr");

    let mut cur_freq = 2_422_000u32;
    let mut cur_gain = 30u32;
    let mut cur_filt = 63u32;
    let mut cur_wideband = false;
    let mut active_mode = MODE_IDLE;
    let mut active_flush = FLUSH_SEQ.load(Ordering::Acquire);
    let mut seen_gen = CFG_GEN.load(Ordering::Acquire);
    let mut seen_burst = BURST_SEQ.load(Ordering::Acquire);
    let mut last_log = Instant::now();
    let mut fft_buf = [Complex32::ZERO; 256];
    let mut rtsa_acc = [0u64; 256];
    let mut rtsa_seq = 0u16;

    let _ = writeln!(
        ctx.uart,
        "[otg-sdr] ready: commands S | T | I [decim] | W [avg] | B | D | F <khz> | G <pct> | R <0..63>"
    );

    loop {
        let cfg_gen = CFG_GEN.load(Ordering::Acquire);
        if cfg_gen != seen_gen {
            seen_gen = cfg_gen;
            let f = TARGET_FREQ_KHZ.load(Ordering::Acquire);
            let g = TARGET_GAIN_PCT.load(Ordering::Acquire);
            let r = TARGET_FILTER_CODE.load(Ordering::Acquire);
            active_mode = TARGET_MODE.load(Ordering::Acquire);
            active_flush = FLUSH_SEQ.load(Ordering::Acquire);
            let want_wb = active_mode == MODE_RTSA_80M || active_mode == MODE_BURST_80M;
            let want_freq = if active_mode == MODE_RTSA_80M {
                SCAN_LO_HZ / 1_000
            } else {
                f
            };
            if want_wb != cur_wideband || want_freq != cur_freq {
                if want_wb {
                    let _ = ctx
                        .radio
                        .tune_hz_direct(want_freq.saturating_mul(1_000), LoMode::Auto);
                    ctx.radio.set_rx_wideband_40m(true, 0);
                } else {
                    ctx.radio.set_rx_wideband_40m(false, r as u8);
                    let _ = ctx.radio.tune_khz(want_freq);
                    ctx.radio.set_rx_filter_code(r as u8);
                }
                cur_wideband = want_wb;
                cur_freq = want_freq;
            }
            if g != cur_gain {
                let gain_opt = if g <= 100 { Some(g as u8) } else { None };
                let _ = ctx.radio.set_rx_gain_pct(gain_opt);
                cur_gain = g;
            }
            if !cur_wideband && r != cur_filt {
                ctx.radio.set_rx_filter_code(r as u8);
                cur_filt = r;
            }
        }

        if last_log.elapsed() >= Duration::from_secs(1) {
            let mode = TARGET_MODE.load(Ordering::Relaxed);
            let bytes = STAT_USB_BYTES.swap(0, Ordering::Relaxed);
            let ovr = STAT_DMA_OVR.load(Ordering::Relaxed);
            let drops = STAT_RING_DROPS.load(Ordering::Relaxed);
            let chunks = STAT_CHUNKS_TX.swap(0, Ordering::Relaxed);
            let _ = writeln!(
                ctx.uart,
                "[otg-sdr] mode={mode} freq={cur_freq} gain={cur_gain} filt={cur_filt} usb_kBs={}.{} chunks/s={chunks} ovr={ovr} drops={drops}",
                bytes / 1_000,
                (bytes % 1_000) / 100,
            );
            last_log = Instant::now();
        }

        match active_mode {
            MODE_IQ_CS8 => {
                let decim = TARGET_DECIM.load(Ordering::Acquire).clamp(16, 512) as usize;
                // Right-shift by `ilog2(decim)` so summed 10-bit IQ samples fill signed `i8`
                // cleanly on quiet RF signals without clipping on strong bursts.
                let eff_shift = (decim as u32).ilog2();
                let mut acc_i = 0i32;
                let mut acc_q = 0i32;
                let mut acc_n = 0usize;
                let mut dc_re_q8 = 0i32;
                let mut dc_im_q8 = 0i32;
                let mut out_buf = [0u8; CHUNK_BYTES];
                let mut out_pos = 0usize;
                ctx.radio.stream_gapless(4_096, |raw, ovr| {
                    if ovr {
                        STAT_DMA_OVR.fetch_add(1, Ordering::Relaxed);
                    }
                    decimate_iq10_to_cs8_iram(
                        raw,
                        decim,
                        eff_shift,
                        active_flush,
                        &mut acc_i,
                        &mut acc_q,
                        &mut acc_n,
                        &mut dc_re_q8,
                        &mut dc_im_q8,
                        &mut out_buf,
                        &mut out_pos,
                        &mut prod,
                    );
                    CFG_GEN.load(Ordering::Acquire) == seen_gen
                        && TARGET_MODE.load(Ordering::Relaxed) == MODE_IQ_CS8
                });
            }
            MODE_RTSA_80M => {
                let avg = TARGET_RTSA_AVG.load(Ordering::Acquire).clamp(1, 256);
                rtsa_acc.fill(0);
                let mut done_avg = 0u32;
                while done_avg < avg {
                    if let Ok(raw) = ctx.radio.capture_raw_80m(512)
                        && raw.len() >= 512
                    {
                        for half in 0..2 {
                            let slice = &raw[half * 256..(half + 1) * 256];
                            for (dst, &w) in fft_buf.iter_mut().zip(slice.iter()) {
                                let s = Sample::from_esp_iq10(w);
                                *dst = Complex32::new(i32::from(s.re), i32::from(s.im));
                            }
                            let exp = Esp32S3Pie.fft_bfp(&mut fft_buf);
                            let shift = u32::from(exp).saturating_mul(2);
                            for (acc, c) in rtsa_acc.iter_mut().zip(fft_buf.iter()) {
                                let p = (i64::from(c.re) * i64::from(c.re)
                                    + i64::from(c.im) * i64::from(c.im))
                                    as u64;
                                *acc = acc.saturating_add(p.checked_shl(shift).unwrap_or(u64::MAX));
                            }
                        }
                        done_avg += 1;
                    }
                    if CFG_GEN.load(Ordering::Acquire) != seen_gen {
                        break;
                    }
                }
                if done_avg == avg {
                    let denom = u64::from(avg) * 2;
                    let pushed = prod.try_push_with(|slot| {
                        let dst = slot.write(StreamChunk::EMPTY);
                        dst.epoch = active_flush;
                        dst.len = 264;
                        dst.data[0] = 0xAA;
                        dst.data[1] = 0x55;
                        dst.data[2..4].copy_from_slice(&rtsa_seq.to_le_bytes());
                        let ovr16 = STAT_RING_DROPS
                            .load(Ordering::Relaxed)
                            .min(u32::from(u16::MAX)) as u16;
                        dst.data[4..6].copy_from_slice(&ovr16.to_le_bytes());
                        dst.data[6..8].copy_from_slice(&(avg as u16).to_le_bytes());
                        // FFT-shift bins: 128..256 (-40..0 MHz) then 0..128 (0..+40 MHz).
                        for out_k in 0..256 {
                            let bin = (out_k + 128) & 255;
                            let mean_p = (rtsa_acc[bin] / denom).max(1);
                            let db_q4 = power_to_db_q4(mean_p, 0);
                            // Encode as unsigned 0.5 dB steps above 0 dB.
                            let half_db = (i32::from(db_q4) >> 3).clamp(0, 255) as u8;
                            dst.data[8 + out_k] = half_db;
                        }
                        dst
                    });
                    rtsa_seq = rtsa_seq.wrapping_add(1);
                    if pushed {
                        STAT_CHUNKS_TX.fetch_add(1, Ordering::Relaxed);
                    } else {
                        STAT_RING_DROPS.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
            MODE_BURST_80M => {
                let bseq = BURST_SEQ.load(Ordering::Acquire);
                if bseq != seen_burst {
                    seen_burst = bseq;
                    if let Ok(raw) = ctx.radio.capture_raw_80m(16_383) {
                        // Send 16-byte header + 16,383 cs8 samples (32,782 B total) with backpressure.
                        let mut hdr = [0u8; 16];
                        hdr[0..8].copy_from_slice(b"ESP32IQ8");
                        hdr[8..12].copy_from_slice(&cur_freq.to_le_bytes());
                        hdr[12..16].copy_from_slice(&80_000u32.to_le_bytes());
                        let mut chunk_buf = [0u8; CHUNK_BYTES];
                        chunk_buf[..16].copy_from_slice(&hdr);
                        let burst_t0 = Instant::now();
                        let mut pos = 16usize;
                        let mut aborted = false;
                        for &w in raw {
                            let s = Sample::from_esp_iq10(w);
                            chunk_buf[pos] = (s.re >> 2).clamp(-127, 127) as i8 as u8;
                            chunk_buf[pos + 1] = (s.im >> 2).clamp(-127, 127) as i8 as u8;
                            pos += 2;
                            if pos == CHUNK_BYTES {
                                loop {
                                    if TARGET_MODE.load(Ordering::Relaxed) != MODE_BURST_80M
                                        || BURST_SEQ.load(Ordering::Acquire) != seen_burst
                                        || burst_t0.elapsed() >= Duration::from_secs(2)
                                    {
                                        aborted = true;
                                        break;
                                    }
                                    if prod.try_push_with(|slot| {
                                        let dst = slot.write(StreamChunk::EMPTY);
                                        dst.epoch = active_flush;
                                        dst.len = CHUNK_BYTES as u16;
                                        dst.data.copy_from_slice(&chunk_buf);
                                        dst
                                    }) {
                                        break;
                                    }
                                }
                                if aborted {
                                    break;
                                }
                                pos = 0;
                            }
                        }
                        if !aborted && pos > 0 {
                            loop {
                                if TARGET_MODE.load(Ordering::Relaxed) != MODE_BURST_80M
                                    || BURST_SEQ.load(Ordering::Acquire) != seen_burst
                                    || burst_t0.elapsed() >= Duration::from_secs(2)
                                {
                                    aborted = true;
                                    break;
                                }
                                if prod.try_push_with(|slot| {
                                    let dst = slot.write(StreamChunk::EMPTY);
                                    dst.epoch = active_flush;
                                    dst.len = pos as u16;
                                    dst.data[..pos].copy_from_slice(&chunk_buf[..pos]);
                                    dst
                                }) {
                                    break;
                                }
                            }
                        }
                        if BURST_SEQ.load(Ordering::Acquire) == seen_burst {
                            let next = if aborted { MODE_IDLE } else { MODE_BURST_DRAIN };
                            let _ = TARGET_MODE.compare_exchange(
                                MODE_BURST_80M,
                                next,
                                Ordering::AcqRel,
                                Ordering::Relaxed,
                            );
                        }
                    } else if BURST_SEQ.load(Ordering::Acquire) == seen_burst {
                        let _ = TARGET_MODE.compare_exchange(
                            MODE_BURST_80M,
                            MODE_IDLE,
                            Ordering::AcqRel,
                            Ordering::Relaxed,
                        );
                    }
                    active_mode = MODE_IDLE;
                }
            }
            MODE_DIAG => {
                let diag = ctx.radio.read_rf_diag();
                if let Ok(raw) = ctx.radio.capture_raw(4_096) {
                    let mut min_g = 255u8;
                    let mut max_g = 0u8;
                    let mut hi_or = 0u32;
                    let mut sum_i = 0i64;
                    let mut sum_q = 0i64;
                    let mut sum_p = 0u64;
                    for &w in raw {
                        let g = ((w >> 20) & 0xFF) as u8;
                        min_g = min_g.min(g);
                        max_g = max_g.max(g);
                        hi_or |= w >> 20;
                        let s = Sample::from_esp_iq10(w);
                        sum_i += i64::from(s.re);
                        sum_q += i64::from(s.im);
                        sum_p += (i64::from(s.re) * i64::from(s.re)
                            + i64::from(s.im) * i64::from(s.im))
                            as u64;
                    }
                    let n = raw.len().max(1) as i64;
                    let dc_i = sum_i / n;
                    let dc_q = sum_q / n;
                    let mean_p = sum_p / (n as u64);
                    let w0 = raw.first().copied().unwrap_or(0);
                    let w_mid = raw.get(raw.len() / 2).copied().unwrap_or(0);
                    let _ = writeln!(
                        ctx.uart,
                        "[otg-diag] freq={cur_freq} gain={cur_gain} filt={cur_filt} rssi={} nf={} pbus_rf=0x{:x} pbus_bb=0x{:x} w[27:20]={min_g}..{max_g} hi_or=0x{hi_or:03x} w0=0x{w0:08x} wmid=0x{w_mid:08x} dc=({dc_i},{dc_q}) mean_p={mean_p}",
                        diag.rssi_raw, diag.noise_floor_raw, diag.pbus_rf_word, diag.pbus_bb_word,
                    );
                }
                let _ = TARGET_MODE.compare_exchange(
                    MODE_DIAG,
                    MODE_IDLE,
                    Ordering::AcqRel,
                    Ordering::Relaxed,
                );
                active_mode = MODE_IDLE;
            }
            _ => {}
        }
    }
}
