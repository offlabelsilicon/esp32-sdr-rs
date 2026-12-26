//! `ESP32-S3` 2.4 GHz Enhanced `ShockBurst` (nRF24 / ESB) Primary Transmitter (PTX).
//!
//! Transmits 10-byte ESB sensor frames on channel 24 (`2,424 MHz`) and waits for
//! matching Auto-ACK replies from `esb_prx`, reporting PDR and round-trip latency.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::SocRadio;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::dsp::{BurstExtractor, BurstGateConfig};
use sdr_esb::mx3::Mx3Report;
use sdr_esb::{
    EsbProfile, EsbScratch, MAX_FRAME_BITS, build_frame_bits, demod_iq10_window_with,
    modulate_bits_40msps_dac_iq10_with,
};
use static_cell::ConstStaticCell;

const MAX_BURST_WORDS: usize = 4_096;
const PROFILE: EsbProfile = EsbProfile {
    addr: Mx3Report::DEFAULT_ADDR,
    max_addr_err: 1,
    gate: BurstGateConfig::LOW_LATENCY_ISM,
};

static EXTRACTOR: ConstStaticCell<BurstExtractor<MAX_BURST_WORDS>> =
    ConstStaticCell::new(BurstExtractor::new());
static SCRATCH: ConstStaticCell<EsbScratch> = ConstStaticCell::new(EsbScratch::new());

fn wait_for_esb_ack(
    radio: &mut SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut EsbScratch,
    expected_pid: u8,
    t0: Instant,
) -> Option<(u64, i16)> {
    extractor.reset_burst();
    let mut got: Option<(u64, i16)> = None;
    let mut chunks: u32 = 0;
    radio.stream_gapless(256, |raw, _| {
        chunks = chunks.wrapping_add(1);
        extractor.push_chunk(raw, PROFILE.gate, |burst| {
            if got.is_none() {
                demod_iq10_window_with(
                    Esp32S3Pie,
                    burst,
                    PROFILE.addr,
                    PROFILE.max_addr_err,
                    scratch,
                    |pkt| {
                        if got.is_none() && pkt.len == 0 && pkt.pid == expected_pid {
                            got = Some((t0.elapsed().as_micros(), pkt.cfo_khz));
                        }
                    },
                );
            }
        });
        got.is_none() && (!chunks.is_multiple_of(4) || t0.elapsed() < Duration::from_millis(4))
    });
    got
}

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "esb-ptx",
        2_424_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    ctx.radio.set_tx_wideband(true);
    let extractor = EXTRACTOR.take();
    let scratch = SCRATCH.take();
    let mut bits = [0u8; MAX_FRAME_BITS];

    // Seed DC and noise-floor baseline over 64 chunks (~1.024 ms).
    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        extractor.push_chunk(raw, PROFILE.gate, |_| {});
        warm_chunks += 1;
        warm_chunks < 64
    });

    let _ = writeln!(ctx.uart, "[esb-ptx] active on ch 24 (2424 MHz)");

    let mut seq: u32 = 0;
    let mut sent: u32 = 0;
    let mut acked: u32 = 0;
    let mut rtt_min: u64 = u64::MAX;
    let mut rtt_max: u64 = 0;
    let mut rtt_sum: u64 = 0;
    let mut last_cfo: i16 = 0;
    let mut last_stat = Instant::now();

    loop {
        let pid = (seq & 3) as u8;
        let mut payload = [0u8; 10];
        payload[0..4].copy_from_slice(b"SENS");
        payload[4..8].copy_from_slice(&seq.to_le_bytes());
        payload[8] = 0x22;
        payload[9] = 0x40;
        let nb = build_frame_bits(PROFILE.addr, pid, false, &payload, &mut bits);

        let t0 = Instant::now();
        let tx_ok = ctx
            .radio
            .transmit_dac_in_place(None, |bank| {
                modulate_bits_40msps_dac_iq10_with(Esp32S3Pie, &bits[..nb], 192, bank)
            })
            .is_ok();
        sent = sent.wrapping_add(1);

        if tx_ok
            && let Some((rtt_us, cfo)) =
                wait_for_esb_ack(&mut ctx.radio, extractor, scratch, pid, t0)
        {
            acked = acked.wrapping_add(1);
            rtt_min = rtt_min.min(rtt_us);
            rtt_max = rtt_max.max(rtt_us);
            rtt_sum = rtt_sum.saturating_add(rtt_us);
            last_cfo = cfo;
        }

        seq = seq.wrapping_add(1);

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let avg = if acked > 0 {
                rtt_sum / u64::from(acked)
            } else {
                0
            };
            let min_disp = if acked > 0 { rtt_min } else { 0 };
            let pct_x10 = if sent > 0 {
                (u64::from(acked) * 1_000) / u64::from(sent)
            } else {
                0
            };
            let _ = writeln!(
                ctx.uart,
                "[esb-ptx] 5s: ack={acked}/{sent} ({}.{}%) rate={}/s rtt_us min={min_disp} avg={avg} max={rtt_max} cfo={last_cfo:+}kHz",
                pct_x10 / 10,
                pct_x10 % 10,
                acked / 5
            );
            sent = 0;
            acked = 0;
            rtt_min = u64::MAX;
            rtt_max = 0;
            rtt_sum = 0;
            last_stat = Instant::now();
        }
    }
}
