//! `ESP32-S3` `80.000 MS/s` cycle-exact Zadoff-Chu Two-Way Time-of-Flight (TWR) responder.
//!
//! Runs gapless `80 MS/s` circular-ring RX via `stream_gapless_80m_ccount(4_096)` with an
//! IRAM strided energy trigger, detects Pulse 0 from `radar_init`, encodes its fractional
//! arrival offset (`frac_q8`) into Pulse 1's cyclic shift, and transmits the reply at exact
//! `rx1_cc + 85,200` (`355.000 us`) `240 MHz` `CCOUNT` cycles.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::esp32s3::now_ccount;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::Sample;
use sdr_radar::{
    RADAR_FRAME_DAC_80M, RadarScratch, build_radar_frame_dac_80m, detect_radar_pulse0_with,
    encode_frac_telemetry,
};
use static_cell::ConstStaticCell;

const CC_PER_TICK_80M: u32 = 3;
const REPLY_DELAY_TICKS_80M: u32 = 28_400; // 355.000 us @ 80 MHz
const REPLY_DELAY_CC: u32 = REPLY_DELAY_TICKS_80M * CC_PER_TICK_80M;
const RADAR_TX_AMP: i16 = 180;
const MIN_PSR_Q4: i16 = 176;

const PRE_ROLL: usize = 256;
const CAP_TARGET: usize = 896;
const WIN_WORDS: usize = 1_536;

static SCRATCH: ConstStaticCell<RadarScratch> = ConstStaticCell::new(RadarScratch::new());
static TX_DAC: ConstStaticCell<[u32; RADAR_FRAME_DAC_80M]> =
    ConstStaticCell::new([0u32; RADAR_FRAME_DAC_80M]);
static CAP_BURST: ConstStaticCell<[u32; WIN_WORDS]> = ConstStaticCell::new([0u32; WIN_WORDS]);
static PREV_TAIL: ConstStaticCell<[u32; PRE_ROLL]> = ConstStaticCell::new([0u32; PRE_ROLL]);

/// IRAM-resident 2-point strided `80 MS/s` energy trigger (`< 2 us` per 4,096-word chunk).
#[esp_hal::ram]
fn find_hit_80m_iram(raw: &[u32], dc_i: i32, dc_q: i32, thresh_iq2: u32) -> Option<usize> {
    let mut i = 0usize;
    let n = raw.len().saturating_sub(32);
    while i < n {
        let w0 = raw[i];
        let r0 = (((w0 << 12) as i32) >> 22) - dc_i;
        let q0 = (((w0 << 22) as i32) >> 22) - dc_q;
        if ((r0 * r0 + q0 * q0) as u32) >= thresh_iq2 {
            let w1 = raw[i + 32];
            let r1 = (((w1 << 12) as i32) >> 22) - dc_i;
            let q1 = (((w1 << 22) as i32) >> 22) - dc_q;
            if ((r1 * r1 + q1 * q1) as u32) >= thresh_iq2 {
                return Some(i);
            }
        }
        i += 32;
    }
    None
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("radar-resp", 2_475_000, Some(35)));
    ctx.radio.set_rx_wideband_40m(true, 0);
    ctx.radio.set_tx_wideband(true);

    let scratch = SCRATCH.take();
    let tx_dac = TX_DAC.take();
    let cap_burst = CAP_BURST.take();
    let prev_tail = PREV_TAIL.take();

    let mut dc_i = 0i32;
    let mut dc_q = 0i32;
    if let Ok(raw) = ctx.radio.capture_raw_80m(4_096) {
        let mut si = 0i32;
        let mut sq = 0i32;
        for &w in raw.iter().step_by(32) {
            let s = Sample::from_esp_iq10(w);
            si += i32::from(s.re);
            sq += i32::from(s.im);
        }
        dc_i = si / 128;
        dc_q = sq / 128;
    }
    let thresh_iq2 = 12_000u32;

    // Pre-populate constant Pulse 0 (`[0..320]`) + trailing guard (`[608..640]`) once at boot,
    // plus a 256-word ZC(0) LUT so updating Pulse 1 (`320..608`) takes ~3 us.
    let _ = build_radar_frame_dac_80m(0, RADAR_TX_AMP, tx_dac);
    let mut zc_dac = [0u32; 256];
    zc_dac.copy_from_slice(&tx_dac[64..320]);
    let _ = writeln!(
        ctx.uart,
        "[sdr-radar-resp] 80.000 MS/s ZC-256 (u=29) responder active (ch75=2475MHz reply_delay={REPLY_DELAY_TICKS_80M}t=355us dc=({dc_i},{dc_q}) thr={thresh_iq2} bb_filt={:?})",
        ctx.radio.read_bb_filters()
    );

    let mut bursts: u32 = 0;
    let mut replies: u32 = 0;
    let mut missed_deadline: u32 = 0;
    let mut ovrs: u32 = 0;
    let mut last_psr_q4: i16 = 0;
    let mut last_frac_q8: i16 = 0;
    let mut last_rem_us: i32 = 0;
    let mut last_stat = Instant::now();

    loop {
        let mut got_burst: Option<(u32, usize)> = None;
        let mut partial_len: usize = 0;
        let mut has_prev = false;
        let mut win_chunks = 0u32;

        ctx.radio
            .stream_gapless_80m_ccount(4_096, |chunk_end_cc, raw, ovr| {
                win_chunks = win_chunks.wrapping_add(1);
                if ovr {
                    ovrs = ovrs.wrapping_add(1);
                    partial_len = 0;
                    has_prev = false;
                    return true;
                }
                if win_chunks <= 1 {
                    if raw.len() >= PRE_ROLL {
                        prev_tail.copy_from_slice(&raw[raw.len() - PRE_ROLL..]);
                        has_prev = true;
                    }
                    return true;
                }

                if partial_len > 0 {
                    let need = (CAP_TARGET.saturating_sub(partial_len)).min(raw.len());
                    cap_burst[partial_len..partial_len + need].copy_from_slice(&raw[..need]);
                    partial_len += need;
                    if partial_len >= CAP_TARGET {
                        let back_words = (raw.len() - need) as u32;
                        let end_cc =
                            chunk_end_cc.wrapping_sub(back_words.wrapping_mul(CC_PER_TICK_80M));
                        got_burst = Some((end_cc, partial_len));
                        return false;
                    }
                    return true;
                }

                if let Some(hit) = find_hit_80m_iram(raw, dc_i, dc_q, thresh_iq2) {
                    let mut pos = 0usize;
                    let raw_start = if hit >= PRE_ROLL {
                        hit - PRE_ROLL
                    } else {
                        if has_prev {
                            let need_prev = PRE_ROLL - hit;
                            cap_burst[..need_prev]
                                .copy_from_slice(&prev_tail[PRE_ROLL - need_prev..]);
                            pos = need_prev;
                        }
                        0
                    };
                    let avail = raw.len() - raw_start;
                    let need_now = CAP_TARGET.saturating_sub(pos);
                    if avail >= need_now {
                        cap_burst[pos..pos + need_now]
                            .copy_from_slice(&raw[raw_start..raw_start + need_now]);
                        let back_words = (raw.len() - (raw_start + need_now)) as u32;
                        let end_cc =
                            chunk_end_cc.wrapping_sub(back_words.wrapping_mul(CC_PER_TICK_80M));
                        got_burst = Some((end_cc, pos + need_now));
                        return false;
                    }
                    cap_burst[pos..pos + avail].copy_from_slice(&raw[raw_start..]);
                    partial_len = pos + avail;
                    return true;
                }

                if raw.len() >= PRE_ROLL {
                    prev_tail.copy_from_slice(&raw[raw.len() - PRE_ROLL..]);
                    has_prev = true;
                }
                win_chunks < 2_048
            });

        if let Some((win_end_cc, n)) = got_burst {
            bursts = bursts.wrapping_add(1);
            if let Some((sample_offset, frac_q8, psr_db_q4)) =
                detect_radar_pulse0_with(Esp32S3Pie, &cap_burst[..n], MIN_PSR_Q4, scratch)
            {
                let back_words = (n - sample_offset) as u32;
                let rx1_cc = win_end_cc.wrapping_sub(back_words.wrapping_mul(CC_PER_TICK_80M));
                let tx2_cc = rx1_cc.wrapping_add(REPLY_DELAY_CC);

                let telem = encode_frac_telemetry(frac_q8) as usize;
                for i in 0..32usize {
                    tx_dac[320 + i] = zc_dac[(224 + i).wrapping_sub(telem) & 255];
                }
                for i in 0..256usize {
                    tx_dac[352 + i] = zc_dac[i.wrapping_sub(telem) & 255];
                }
                let rem_cc = tx2_cc.wrapping_sub(now_ccount()) as i32;
                last_rem_us = rem_cc / 240;
                if rem_cc > 0 && (rem_cc as u32) < REPLY_DELAY_CC {
                    if ctx
                        .radio
                        .transmit_raw_dac_80m_ccount(Some(tx2_cc), tx_dac)
                        .is_ok()
                    {
                        replies = replies.wrapping_add(1);
                        last_psr_q4 = psr_db_q4;
                        last_frac_q8 = frac_q8;
                    }
                } else {
                    missed_deadline = missed_deadline.wrapping_add(1);
                }
            }
        }

        if last_stat.elapsed() >= Duration::from_secs(2) {
            let _ = writeln!(
                ctx.uart,
                "[sdr-radar-resp80] 2s: bursts={bursts} replies={replies} late={missed_deadline} ovr={ovrs} rem={last_rem_us:+}us last_psr={}.{}dB last_frac_q8={last_frac_q8:+}",
                last_psr_q4 >> 4,
                ((last_psr_q4 & 15) * 10) >> 4
            );
            bursts = 0;
            replies = 0;
            missed_deadline = 0;
            ovrs = 0;
            last_stat = Instant::now();
        }
    }
}
