//! Dual-core `ESP32-S3` sub-noise `CSS SF10 + K = 7 R1/2` Soft-Decision Viterbi FEC receiver.
//!
//! Core 0 continuously captures `16 MS/s` IQ via `stream_gapless(1024)`, decimates to
//! `1 MS/s` chips, and pushes packed words into a lock-free SPSC queue. Core 1 runs
//! `CssDeepModem` (`1024`-pt PIE BFP FFT + Max-Log-MAP soft LLRs + `K = 7` Viterbi +
//! HW AES-128-CCM) at `FULL_RATE` while stepping RX gain (`10% -> 5% -> 2% -> 1%`) to
//! measure the live sub-noise decoding floor on channel 75 (`2,475 MHz`).

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::BurstQueue;
use sdr_core::{Radio, StreamingRxModem};
use sdr_link::{
    CssChipDecimator, CssDeepModem, CssDeepProfile, CssDeepSf, CssDeepState, CssRxPacing,
};
use static_cell::ConstStaticCell;

const NET_ID: u16 = 0xBEEF;
// 12B base hdr + 4B CCM epoch + 8B AES-128-CCM MIC + 2B CRC = 26B encrypted wire frame.
// Incremental symbol-by-symbol `DecodePayload` only needs a 16,384-chip (power-of-two)
// ring (`32 KiB`, saving `64 KiB` SRAM vs full-block buffering) for preamble/SFD lookback.
const BLOCK_WIRE_BYTES: u8 = 26;

// 16 x 256 packed words = 16 KiB SPSC chip queue (`16 x 512 chips = 8.192 ms` cushion).
static CHIP_Q: BurstQueue<256, 16> = BurstQueue::new();
static DEEP_STATE: ConstStaticCell<CssDeepState<16_384, 224>> =
    ConstStaticCell::new(CssDeepState::new());
static CORE1_STACK: ConstStaticCell<Stack<10_752>> = ConstStaticCell::new(Stack::new());

static RX_OK: AtomicU32 = AtomicU32::new(0);
static DIAG_PRE: AtomicU32 = AtomicU32::new(0);
static DIAG_SFD: AtomicU32 = AtomicU32::new(0);
static DIAG_BLK: AtomicU32 = AtomicU32::new(0);
static DIAG_CFO: AtomicI32 = AtomicI32::new(0);
static DIAG_WLEN: AtomicU32 = AtomicU32::new(0);
static LAST_SEQ: AtomicU32 = AtomicU32::new(0);
static LAST_SNR_Q4: AtomicI32 = AtomicI32::new(0);
static LAST_CFO: AtomicI32 = AtomicI32::new(0);
static LAST_TX_AMP: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ota-dump")]
mod ota_dump {
    use core::sync::atomic::{AtomicI32, AtomicU8, AtomicU32, Ordering};
    use sdr_core::{Complex32, power_to_db_q4};

    // Stores 1024 bins as `power_to_db_q4` offset by `peak_db_q4 - 255` (`0.0625 dB`? No: `0.25 dB`/LSB
    // via `>> 2`, giving `63.75 dB` dynamic range below peak in 1 KiB of SRAM).
    pub static SPEC: [AtomicU8; 1_024] = [const { AtomicU8::new(0) }; 1_024];
    pub static STATE: AtomicU32 = AtomicU32::new(0);
    pub static CAP_SNR_Q4: AtomicI32 = AtomicI32::new(0);
    pub static CAP_AMP: AtomicU32 = AtomicU32::new(0);
    pub static CAP_PEAK: AtomicU32 = AtomicU32::new(0);

    pub fn maybe_capture(fft: &[Complex32], snr_q4: i16, tx_amp: u8) {
        if STATE.load(Ordering::Relaxed) != 0 || fft.len() < 1_024 {
            return;
        }
        // Wait for a genuine sub-noise frame (SNR <= -5.0 dB).
        if snr_q4 > -80 {
            return;
        }
        let mut pk_bin = 0u32;
        let mut pk_mag = 1u64;
        for (i, c) in fft.iter().take(1_024).enumerate() {
            let m = c.mag_sq();
            if m > pk_mag {
                pk_mag = m;
                pk_bin = i as u32;
            }
        }
        // Skip bin-0 (DC) symbols so the plotted spectrum shows a clearly interior symbol bin.
        if pk_bin == 0 {
            return;
        }
        let pk_db_q4 = i32::from(power_to_db_q4(pk_mag, 0));
        for (i, c) in fft.iter().take(1_024).enumerate() {
            let db_q4 = i32::from(power_to_db_q4(c.mag_sq().max(1), 0));
            // Relative to peak in 0.25 dB units: 255 = peak (0 dB), 0 = -63.75 dB below peak.
            let below_q2 = ((pk_db_q4 - db_q4).max(0) >> 2).min(255);
            SPEC[i].store((255 - below_q2) as u8, Ordering::Relaxed);
        }
        CAP_SNR_Q4.store(i32::from(snr_q4), Ordering::Relaxed);
        CAP_AMP.store(u32::from(tx_amp), Ordering::Relaxed);
        CAP_PEAK.store(pk_bin, Ordering::Relaxed);
        STATE.store(1, Ordering::Release);
    }
}

fn deep_profile() -> CssDeepProfile {
    CssDeepProfile {
        sf: CssDeepSf::Sf10,
        net_id: NET_ID,
        block_wire_bytes: BLOCK_WIRE_BYTES,
        key: Some(INSECURE_EXAMPLE_AES128_KEY),
        pacing: CssRxPacing {
            preamble_stride_sf7: 2,
            preamble_stride_sf8: 2,
            sfd_stride_syms: 1,
            header_pace_syms: 1,
        },
    }
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("css-deep-rx", 2_475_000, Some(66)));
    warn_example_key(&mut ctx.uart);
    let (mut prod, mut cons) = CHIP_Q.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let state = DEEP_STATE.take();
            let modem: CssDeepModem<16_384, 224> = CssDeepModem;
            let profile = deep_profile();
            modem.reset(state);

            loop {
                let consumed = cons.try_consume(|packed, _| {
                    #[cfg(feature = "ota-dump")]
                    let mut cap_info: Option<(i16, u8)> = None;
                    modem.push_packed_chips_with(
                        Esp32S3Pie,
                        profile,
                        packed,
                        state,
                        |frame, meta| {
                            let tx_amp = frame.hdr.rx_snr_db as u8;
                            LAST_TX_AMP.store(u32::from(tx_amp), Ordering::Relaxed);
                            LAST_SEQ.store(u32::from(frame.hdr.seq), Ordering::Relaxed);
                            LAST_SNR_Q4.store(i32::from(meta.snr_db_q4), Ordering::Relaxed);
                            LAST_CFO.store(i32::from(meta.cfo_khz), Ordering::Relaxed);
                            #[cfg(feature = "ota-dump")]
                            {
                                cap_info = Some((meta.snr_db_q4, tx_amp));
                            }
                            RX_OK.fetch_add(1, Ordering::Release);
                        },
                    );
                    #[cfg(feature = "ota-dump")]
                    if let Some((snr_q4, tx_amp)) = cap_info {
                        ota_dump::maybe_capture(state.last_fft_buf(), snr_q4, tx_amp);
                    }
                    DIAG_PRE.store(state.diag.0, Ordering::Relaxed);
                    DIAG_SFD.store(state.diag.1, Ordering::Relaxed);
                    DIAG_BLK.store(state.diag.2, Ordering::Relaxed);
                    DIAG_CFO.store(state.diag.3, Ordering::Relaxed);
                    DIAG_WLEN.store(u32::from(state.diag.4), Ordering::Relaxed);
                });
                if !consumed {
                    core::hint::spin_loop();
                }
            }
        })
        .expect("start Core 1 CSS-Deep DSP");

    let gains = [66u8, 73, 85, 100];
    let mut gain_idx: usize = 0;
    let _ = ctx.radio.set_rx_gain_pct(Some(gains[0]));
    let mut last_gain_step = Instant::now();
    let _ = writeln!(
        ctx.uart,
        "[css-deep-rx] dual-core S3 SF10 (M=1024, 30.1dB gain) + K=7 R1/2 Soft-Viterbi + AES-128-CCM RX active (ch75=2475MHz gain={}%)",
        gains[0]
    );

    let mut decim = CssChipDecimator::new();
    let mut batch = [0u32; 512];
    let mut batch_len: usize = 0;
    let mut last_seen: u32 = 0;
    let mut q_drops: u32 = 0;
    let mut dma_ovr: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        let win = Instant::now();
        ctx.radio.stream_gapless(1_024, |raw, ovr| {
            if ovr {
                dma_ovr = dma_ovr.wrapping_add(1);
            }
            let n = decim.decimate_to_packed(raw, &mut batch[batch_len..]);
            batch_len += n;
            while batch_len >= 256 {
                if !prod.try_push(&batch[..256], 0) {
                    q_drops = q_drops.wrapping_add(1);
                }
                let rem = batch_len - 256;
                batch.copy_within(256..batch_len, 0);
                batch_len = rem;
            }
            RX_OK.load(Ordering::Acquire) == last_seen && win.elapsed() < Duration::from_millis(500)
        });

        let cur = RX_OK.load(Ordering::Acquire);
        if cur != last_seen {
            #[cfg(feature = "ota-dump")]
            if ota_dump::STATE.load(Ordering::Acquire) == 1 {
                let snr_q4 = ota_dump::CAP_SNR_Q4.load(Ordering::Relaxed);
                let amp = ota_dump::CAP_AMP.load(Ordering::Relaxed);
                let pk = ota_dump::CAP_PEAK.load(Ordering::Relaxed);
                let _ = write!(
                    ctx.uart,
                    "[ota-css10] snr_q4={snr_q4} amp={amp} g={}% peak={pk} bins=",
                    gains[gain_idx]
                );
                for (i, slot) in ota_dump::SPEC.iter().enumerate() {
                    if i > 0 {
                        let _ = write!(ctx.uart, ",");
                    }
                    let _ = write!(ctx.uart, "{}", slot.load(Ordering::Relaxed));
                }
                let _ = writeln!(ctx.uart);
                ota_dump::STATE.store(2, Ordering::Release);
            }
            last_seen = cur;
            let seq = LAST_SEQ.load(Ordering::Relaxed);
            let snr_q4 = LAST_SNR_Q4.load(Ordering::Relaxed);
            let cfo = LAST_CFO.load(Ordering::Relaxed);
            let tx_amp = LAST_TX_AMP.load(Ordering::Relaxed);
            let sign = if snr_q4 < 0 { "-" } else { "+" };
            let abs_q4 = snr_q4.unsigned_abs();
            let _ = writeln!(
                ctx.uart,
                "[css-deep-rx] OK #{cur} g={}% amp={tx_amp} seq={seq} snr={sign}{}.{}dB cfo={cfo:+}kHz qdrop={q_drops} ovr={dma_ovr}",
                gains[gain_idx],
                abs_q4 >> 4,
                ((abs_q4 & 15) * 10) >> 4
            );
        }

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let _ = writeln!(
                ctx.uart,
                "[css-deep-rx] 5s: g={}% ok={last_seen} pre={} sfd={} blk={} cfo_q8={} wlen={} qdrop={q_drops} ovr={dma_ovr}",
                gains[gain_idx],
                DIAG_PRE.load(Ordering::Relaxed),
                DIAG_SFD.load(Ordering::Relaxed),
                DIAG_BLK.load(Ordering::Relaxed),
                DIAG_CFO.load(Ordering::Relaxed),
                DIAG_WLEN.load(Ordering::Relaxed),
            );
            last_stat = Instant::now();
        }
        if last_gain_step.elapsed() >= Duration::from_secs(7) {
            gain_idx = (gain_idx + 1) % gains.len();
            let _ = ctx.radio.set_rx_gain_pct(Some(gains[gain_idx]));
            let _ = writeln!(
                ctx.uart,
                "[css-deep-rx] stepped RX gain -> {}%",
                gains[gain_idx]
            );
            last_gain_step = Instant::now();
        }
    }
}
