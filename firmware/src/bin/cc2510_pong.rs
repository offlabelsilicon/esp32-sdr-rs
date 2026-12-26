//! `ESP32-S3` `40 MS/s` `10.0 Mbps` (`CC2510 TURBO-10M`) RTT PONG responder.
//!
//! Runs gapless `40.000 MS/s` (`RATE_40M`) circular RX with an IRAM strided energy scanner
//! on channel 75 (`2,475 MHz`) and immediately replies to pings from `cc2510_ping`.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::SocRadio;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_cc2510::{
    Cc2510Profile, Cc2510Scratch, DEFAULT_SYNC16, MAX_AIR_BYTES, build_air_bytes,
    demod_iq10_window_with, modulate_40msps_dac_iq10_with,
};
use static_cell::ConstStaticCell;

const PING_ADDR: u8 = 0x50;
const PONG_ADDR: u8 = 0x52;

// 4-byte TURBO-10M frame = 19 air bytes = 152 bits * 4 samples/bit = 608 samples (15.2 us @ 40 MS/s).
const FRAME_WORDS_40M: usize = 19 * 8 * 4;
const BURST_BUF_WORDS: usize = 1_024;
const RX_CHUNK_WORDS_40M: usize = 512;
const MIN_DEMOD_WORDS: usize = FRAME_WORDS_40M - 64;

static SEAM: ConstStaticCell<[u32; BURST_BUF_WORDS]> = ConstStaticCell::new([0; BURST_BUF_WORDS]);
static CC_SCRATCH: ConstStaticCell<Cc2510Scratch> = ConstStaticCell::new(Cc2510Scratch::new());

#[esp_hal::ram]
fn find_burst_span_40m_iram(raw: &[u32], thr_sq: i32) -> Option<(usize, usize)> {
    let n = raw.len();
    if n < 8 {
        return None;
    }
    let stride = if n >= 32 { 16 } else { 4 };
    let min_hits = if n >= 32 { 2 } else { 1 };
    let mut si = 0i32;
    let mut sq = 0i32;
    let step = (n >> 4).max(1);
    let mut idx = 0usize;
    let mut cnt = 0i32;
    while idx < n && cnt < 16 {
        let w = raw[idx];
        si += ((w << 12) as i32) >> 22;
        sq += ((w << 22) as i32) >> 22;
        idx += step;
        cnt += 1;
    }
    let dc_i = si / cnt.max(1);
    let dc_q = sq / cnt.max(1);

    let mut first = usize::MAX;
    let mut last = 0usize;
    let mut hits = 0u32;
    let mut i = 0usize;
    while i < n {
        let w = raw[i];
        let re = (((w << 12) as i32) >> 22) - dc_i;
        let im = (((w << 22) as i32) >> 22) - dc_q;
        if re * re + im * im >= thr_sq {
            if first == usize::MAX {
                first = i;
            }
            last = i;
            hits += 1;
        }
        i += stride;
    }
    if hits >= min_hits {
        Some((first.saturating_sub(64), (last + 80).min(n)))
    } else {
        None
    }
}

fn wait_for_ping(
    radio: &mut SocRadio,
    seam: &mut [u32; BURST_BUF_WORDS],
    scratch: &mut Cc2510Scratch,
    last_stat: Instant,
    ovrs: &mut u32,
) -> Option<(u32, Instant, u64, i16)> {
    const THR_SQ: i32 = 3_600;
    const TARGET_ACC_WORDS: usize = FRAME_WORDS_40M + 192;

    let mut pending: Option<(u32, Instant, u64, i16)> = None;
    let mut acc_len = 0usize;
    radio.stream_gapless_40m_ccount(RX_CHUNK_WORDS_40M, |_, raw, ovr| {
        if ovr {
            *ovrs = ovrs.wrapping_add(1);
            acc_len = 0;
        }
        let span = find_burst_span_40m_iram(raw, THR_SQ);
        let rx_done = Instant::now();
        let mut try_demod = |win: &[u32]| -> Option<(u32, Instant, u64, i16)> {
            let mut found = None;
            demod_iq10_window_with(
                Esp32S3Pie,
                Cc2510Profile::Turbo10m,
                win,
                DEFAULT_SYNC16,
                scratch,
                |pkt| {
                    let p = pkt.payload_bytes();
                    if pkt.addr == PING_ADDR && p.len() == 4 {
                        let seq = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
                        found = Some((seq, rx_done, rx_done.elapsed().as_micros(), pkt.cfo_khz));
                    }
                },
            );
            found
        };

        if acc_len > 0 {
            let take = span
                .map_or(raw.len().min(128), |(_, hi)| hi)
                .min(raw.len())
                .min(BURST_BUF_WORDS - acc_len);
            seam[acc_len..acc_len + take].copy_from_slice(&raw[..take]);
            acc_len += take;
            let burst_ended = span.is_none_or(|(_, hi)| hi + 32 < raw.len());
            if burst_ended || acc_len >= TARGET_ACC_WORDS {
                if acc_len >= MIN_DEMOD_WORDS {
                    pending = try_demod(&seam[..acc_len]);
                }
                acc_len = 0;
            }
        } else if let Some((lo, hi)) = span {
            let hi_cap = hi.min(lo + BURST_BUF_WORDS);
            let reaches_end = hi_cap + 32 >= raw.len();
            if !reaches_end && hi_cap - lo >= MIN_DEMOD_WORDS {
                pending = try_demod(&raw[lo..hi_cap]);
            } else if reaches_end {
                let take = (raw.len() - lo).min(BURST_BUF_WORDS);
                seam[..take].copy_from_slice(&raw[lo..lo + take]);
                acc_len = take;
            }
        }
        pending.is_none() && last_stat.elapsed() < Duration::from_secs(5)
    });
    pending
}

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "cc2510-pong",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    ctx.radio.set_rx_wideband_40m(true, 0);
    ctx.radio.set_tx_wideband(true);
    let seam = SEAM.take();
    let scratch = CC_SCRATCH.take();
    let mut air = [0u8; MAX_AIR_BYTES];

    let _ = writeln!(
        ctx.uart,
        "[cc2510-pong] 40 MS/s 10.0 Mbps TURBO-10M RTT responder active (ch 75 / 2475 MHz)"
    );

    let mut replies: u32 = 0;
    let mut ovrs: u32 = 0;
    let mut turn_min: u64 = u64::MAX;
    let mut turn_max: u64 = 0;
    let mut turn_sum: u64 = 0;
    let mut last_demod_us: u64 = 0;
    let mut last_tx_us: u64 = 0;
    let mut last_cfo: i16 = 0;
    let mut last_stat = Instant::now();

    loop {
        if let Some((seq, rx_done, d_us, cfo)) =
            wait_for_ping(&mut ctx.radio, seam, scratch, last_stat, &mut ovrs)
        {
            last_demod_us = d_us;
            last_cfo = cfo;
            let pay = seq.to_le_bytes();
            let n_air = build_air_bytes(DEFAULT_SYNC16, PONG_ADDR, 0x1337, &pay, &mut air);
            let t_tx = Instant::now();
            if ctx
                .radio
                .transmit_dac_in_place(None, |bank| {
                    modulate_40msps_dac_iq10_with(
                        Esp32S3Pie,
                        Cc2510Profile::Turbo10m,
                        &air[..n_air],
                        192,
                        bank,
                    )
                })
                .is_ok()
            {
                last_tx_us = t_tx.elapsed().as_micros();
                let turn_us = rx_done.elapsed().as_micros();
                replies = replies.wrapping_add(1);
                turn_min = turn_min.min(turn_us);
                turn_max = turn_max.max(turn_us);
                turn_sum = turn_sum.saturating_add(turn_us);
            }
        }

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let avg = if replies > 0 {
                turn_sum / u64::from(replies)
            } else {
                0
            };
            let min_disp = if replies > 0 { turn_min } else { 0 };
            let _ = writeln!(
                ctx.uart,
                "[pong] 5s: replies={replies} ({}/s) turn_us min={min_disp} avg={avg} max={turn_max} (demod={last_demod_us} mod+tx={last_tx_us}) cfo={last_cfo:+}kHz ovr={ovrs}",
                replies / 5
            );
            replies = 0;
            ovrs = 0;
            turn_min = u64::MAX;
            turn_max = 0;
            turn_sum = 0;
            last_stat = Instant::now();
        }
    }
}
