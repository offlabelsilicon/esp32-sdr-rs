//! `ESP32-S3` `80 MS/s` `10.0 Mbps` (`CC2510 TURBO-10M`) RTT PING initiator.
//!
//! Uses native `80.000 MS/s` wideband ADC/DAC mode (`15.2 us` air time per 4-byte ping)
//! on channel 75 (`2,475 MHz`) and measures round-trip latency against `cc2510_pong`.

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

static SEAM: ConstStaticCell<[u32; 3_072]> = ConstStaticCell::new([0; 3_072]);
static CC_SCRATCH: ConstStaticCell<Cc2510Scratch> = ConstStaticCell::new(Cc2510Scratch::new());

/// IRAM strided `80 MS/s` burst detector (`stride = 32` -> `0.4 us` grid, `< 3 us`/chunk).
#[esp_hal::ram]
fn find_burst_span_80m_iram(raw: &[u32], thr_sq: i32) -> Option<(usize, usize)> {
    let n = raw.len();
    if n < 64 {
        return None;
    }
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
        i += 32;
    }
    if hits >= 2 {
        Some((first.saturating_sub(128), (last + 160).min(n)))
    } else {
        None
    }
}

fn wait_for_pong(
    radio: &mut SocRadio,
    seam: &mut [u32; 3_072],
    scratch: &mut Cc2510Scratch,
    expected_seq: u32,
    t0: Instant,
    ovrs: &mut u32,
) -> Option<(u64, i16)> {
    const SEAM_KEEP: usize = 1_536; // 19.2 us @ 80 MS/s (> 15.2 us TURBO-10M frame)
    const THR_SQ: i32 = 3_600;

    let mut prev_tail = 0usize;
    let mut got: Option<(u64, i16)> = None;
    radio.stream_gapless_80m_ccount(2_048, |_, raw, ovr| {
        if ovr {
            *ovrs = ovrs.wrapping_add(1);
            prev_tail = 0;
        }
        let span = find_burst_span_80m_iram(raw, THR_SQ);
        let mut try_win = |win: &[u32]| -> Option<(u64, i16)> {
            let mut found = None;
            demod_iq10_window_with(
                Esp32S3Pie,
                Cc2510Profile::Turbo10m,
                win,
                DEFAULT_SYNC16,
                scratch,
                |pkt| {
                    let p = pkt.payload_bytes();
                    if pkt.addr == PONG_ADDR
                        && p.len() == 4
                        && u32::from_le_bytes([p[0], p[1], p[2], p[3]]) == expected_seq
                    {
                        found = Some((t0.elapsed().as_micros(), pkt.cfo_khz));
                    }
                },
            );
            found
        };
        let mut ran_seam = false;
        if prev_tail > 0 {
            let take_cur = span
                .map_or(SEAM_KEEP, |(_, hi)| hi)
                .min(raw.len())
                .min(seam.len() - prev_tail);
            seam[prev_tail..prev_tail + take_cur].copy_from_slice(&raw[..take_cur]);
            got = try_win(&seam[..prev_tail + take_cur]);
            prev_tail = 0;
            ran_seam = true;
        }
        if got.is_none()
            && let Some((lo, hi)) = span
        {
            if !ran_seam && hi - lo >= 1_024 {
                got = try_win(&raw[lo..hi]);
            }
            if got.is_none() && hi + 256 >= raw.len() {
                let keep = (raw.len() - lo).min(SEAM_KEEP);
                seam[..keep].copy_from_slice(&raw[raw.len() - keep..]);
                prev_tail = keep;
            }
        }
        got.is_none() && t0.elapsed() < Duration::from_micros(1_200)
    });
    got
}

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("cc2510-ping", 2_475_000, Some(50)));
    ctx.radio.set_rx_wideband_40m(true, 0);
    ctx.radio.set_tx_wideband(true);
    let seam = SEAM.take();
    let scratch = CC_SCRATCH.take();
    let mut air = [0u8; MAX_AIR_BYTES];

    let _ = writeln!(
        ctx.uart,
        "[cc2510-ping] 80 MS/s 10.0 Mbps TURBO-10M RTT initiator active (ch 75 / 2475 MHz)"
    );

    let mut seq: u32 = 0;
    let mut sent: u32 = 0;
    let mut ok: u32 = 0;
    let mut ovrs: u32 = 0;
    let mut rtt_min: u64 = u64::MAX;
    let mut rtt_max: u64 = 0;
    let mut rtt_sum: u64 = 0;
    let mut last_cfo: i16 = 0;
    let mut last_stat = Instant::now();

    loop {
        let pay = seq.to_le_bytes();
        let n_air = build_air_bytes(DEFAULT_SYNC16, PING_ADDR, 0x1337, &pay, &mut air);

        let t0 = Instant::now();
        let tx_ok = ctx
            .radio
            .transmit_dac_80m_in_place(None, |bank| {
                modulate_40msps_dac_iq10_with(
                    Esp32S3Pie,
                    Cc2510Profile::Turbo10m,
                    &air[..n_air],
                    192,
                    bank,
                )
            })
            .is_ok();
        sent = sent.wrapping_add(1);

        if tx_ok
            && let Some((rtt_us, cfo)) =
                wait_for_pong(&mut ctx.radio, seam, scratch, seq, t0, &mut ovrs)
        {
            ok = ok.wrapping_add(1);
            rtt_min = rtt_min.min(rtt_us);
            rtt_max = rtt_max.max(rtt_us);
            rtt_sum = rtt_sum.saturating_add(rtt_us);
            last_cfo = cfo;
        }

        seq = seq.wrapping_add(1);

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let avg = if ok > 0 { rtt_sum / u64::from(ok) } else { 0 };
            let min_disp = if ok > 0 { rtt_min } else { 0 };
            let pct_x10 = if sent > 0 {
                (u64::from(ok) * 1_000) / u64::from(sent)
            } else {
                0
            };
            let _ = writeln!(
                ctx.uart,
                "[ping] 5s: ok={ok}/{sent} ({}.{}%) rate={}/s rtt_us min={min_disp} avg={avg} max={rtt_max} cfo={last_cfo:+}kHz ovr={ovrs}",
                pct_x10 / 10,
                pct_x10 % 10,
                ok / 5
            );
            sent = 0;
            ok = 0;
            ovrs = 0;
            rtt_min = u64::MAX;
            rtt_max = 0;
            rtt_sum = 0;
            last_stat = Instant::now();
        }
    }
}
