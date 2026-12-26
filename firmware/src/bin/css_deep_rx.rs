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
// 12B base hdr + 4B CCM epoch + 8B AES-128-CCM MIC + 2B CRC = 26B encrypted wire frame
// (45 SF10 payload symbols = 46,080 chips -> fits 47,104-chip ring in 92 KiB SRAM).
const BLOCK_WIRE_BYTES: u8 = 26;

// 4 x 256 packed words = 4 KiB SPSC chip queue (`4 x 512 chips = 2.048 ms` cushion).
static CHIP_Q: BurstQueue<256, 4> = BurstQueue::new();
static DEEP_STATE: ConstStaticCell<CssDeepState<47_104, 320>> =
    ConstStaticCell::new(CssDeepState::new());
static CORE1_STACK: ConstStaticCell<Stack<12_288>> = ConstStaticCell::new(Stack::new());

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

fn deep_profile() -> CssDeepProfile {
    CssDeepProfile {
        sf: CssDeepSf::Sf10,
        net_id: NET_ID,
        block_wire_bytes: BLOCK_WIRE_BYTES,
        key: Some(INSECURE_EXAMPLE_AES128_KEY),
        pacing: CssRxPacing::FULL_RATE,
    }
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("css-deep-rx", 2_475_000, Some(10)));
    warn_example_key(&mut ctx.uart);
    let (mut prod, mut cons) = CHIP_Q.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let state = DEEP_STATE.take();
            let modem: CssDeepModem<47_104, 320> = CssDeepModem;
            let profile = deep_profile();
            modem.reset(state);

            loop {
                let consumed = cons.try_consume(|packed, _| {
                    modem.push_packed_chips_with(
                        Esp32S3Pie,
                        profile,
                        packed,
                        state,
                        |frame, meta| {
                            LAST_TX_AMP
                                .store(u32::from(frame.hdr.rx_snr_db as u8), Ordering::Relaxed);
                            LAST_SEQ.store(u32::from(frame.hdr.seq), Ordering::Relaxed);
                            LAST_SNR_Q4.store(i32::from(meta.snr_db_q4), Ordering::Relaxed);
                            LAST_CFO.store(i32::from(meta.cfo_khz), Ordering::Relaxed);
                            RX_OK.fetch_add(1, Ordering::Release);
                        },
                    );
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

    let gains = [10u8, 5, 2, 1];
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
                "[css-deep-rx] 5s(g={}%): total_ok={last_seen} pre={} sfd={} blk={} cfo_q8={} wlen={} qdrop={q_drops} ovr={dma_ovr}",
                gains[gain_idx],
                DIAG_PRE.load(Ordering::Relaxed),
                DIAG_SFD.load(Ordering::Relaxed),
                DIAG_BLK.load(Ordering::Relaxed),
                DIAG_CFO.load(Ordering::Relaxed),
                DIAG_WLEN.load(Ordering::Relaxed)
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
