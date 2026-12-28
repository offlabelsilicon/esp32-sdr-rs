//! Dual-core `ESP32-S3` pipelined encrypted `SACK` throughput transmitter (`MCS 7 / 6 / 4`).
//!
//! Core 1 speculatively encodes and pre-modulates encrypted OFDM `40 MS/s` DAC bursts into
//! a lock-free ping-pong `BurstQueue` while Core 0 transmits windowed SACK bursts, receives
//! encrypted `MSK-2M` SACK bitmaps from `ofdm_turbo_rx`, and sweeps `MSK-4M`, `OFDM-64QAM`,
//! and `OFDM-16QAM` to measure sustained encrypted goodput.

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::BurstQueue;
use sdr_core::dsp::BurstExtractor;
use sdr_core::{DspAccel, RxMeta, TxStream};
use sdr_link::{
    DEFAULT_MSK_MAX_WIRE, FrameFlags, LinkFrame, LinkHeader, Mcs, MskModem, MskProfile, MskScratch,
    OfdmModem, OfdmProfile, ROOT_ADDR, build_msk_air_bytes, encode_frame_with,
};
use static_cell::ConstStaticCell;

const NET_ID: u16 = 0x1337;
const NODE_ADDR: u16 = 0x0012;
const OFDM_TX_AMP: i16 = 340;
const MSK_TX_AMP: i16 = 192;
const MAX_DAC_WORDS: usize = 10_240;
const SACK_BURST_WORDS: usize = 3_584;
/// Explicit single-bank `OFDM-64QAM` benchmark payload (`226 B` -> `254 B` encrypted wire ->
/// `11` data symbols + `7` preamble = `7,360` DAC words `<= MAX_DAC_WORDS = 10,240`).
const TURBO_OFDM64_PAYLOAD: usize = 226;
const TURBO_MAX_WIRE: usize = DEFAULT_MSK_MAX_WIRE;
const TURBO_MAX_MSK_AIR: usize = TURBO_MAX_WIRE + 24;

// `(MCS, payload_len, win_len, bursts, ifg_us)` — SACK wait timeouts derive from `Mcs::sack_timeout_ms`.
// MSK-4M uses a short inter-frame gap matching Core 1's ~150 us demod turnaround; OFDM
// bursts are naturally paced by Core 1's IFFT pre-modulation pipeline (`ifg_us = 0`).
const SWEEPS: &[(Mcs, usize, u8, u32, u64)] = &[
    (Mcs::Msk4m, 160, 16, 40, 180),
    (Mcs::Msk4m, 128, 16, 40, 160),
    (Mcs::Ofdm64Qam, TURBO_OFDM64_PAYLOAD, 9, 24, 0),
    (Mcs::Ofdm16Qam, 160, 8, 24, 0),
];

static TX_DAC_Q: BurstQueue<MAX_DAC_WORDS, 2> = BurstQueue::new();
static SACK_EX: ConstStaticCell<BurstExtractor<SACK_BURST_WORDS>> =
    ConstStaticCell::new(BurstExtractor::new());
static SACK_MSK_SCRATCH: ConstStaticCell<MskScratch<SACK_BURST_WORDS, 0, DEFAULT_MSK_MAX_WIRE, 0>> =
    ConstStaticCell::new(MskScratch::new());
/// Core 1 static stack (`12,288 B`; live canary high-water measured at `7,232 B` across
/// `MSK-4M`, `OFDM-64QAM`, and `OFDM-16QAM` encrypted pre-modulation sweeps, leaving
/// `5,056 B` / `41%` headroom above the measured peak).
static CORE1_STACK: ConstStaticCell<Stack<12_288>> = ConstStaticCell::new(Stack::new());

static JOB_W0: AtomicU32 = AtomicU32::new(0);
static JOB_W1: AtomicU32 = AtomicU32::new(0);
static JOB_CANCEL: AtomicBool = AtomicBool::new(false);
static TX_EPOCH: AtomicU32 = AtomicU32::new(1);

fn fill_turbo_payload(pay: &mut [u8], seq: u16, slot: u8) {
    pay[0..4].copy_from_slice(b"TRBO");
    pay[4..6].copy_from_slice(&seq.to_le_bytes());
    pay[6] = slot;
    for (i, b) in pay[7..].iter_mut().enumerate() {
        *b = ((i as u8).wrapping_mul(37)).wrapping_add(slot);
    }
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "ofdm-turbo-tx",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    warn_example_key(&mut ctx.uart);
    let (mut prod, mut cons) = TX_DAC_Q.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let ofdm_modem: OfdmModem<512> = OfdmModem;
            let mut last_job_seq: u32 = u32::MAX;
            let mut wire = [0u8; TURBO_MAX_WIRE];
            let mut air = [0u8; TURBO_MAX_MSK_AIR];
            let mut pay = [0u8; TURBO_OFDM64_PAYLOAD];

            loop {
                let w1 = JOB_W1.load(Ordering::Acquire);
                if (w1 >> 31) == 0 {
                    core::hint::spin_loop();
                    continue;
                }
                let job_seq = (w1 >> 12) & 0x7FFFF;
                if job_seq == last_job_seq {
                    core::hint::spin_loop();
                    continue;
                }
                last_job_seq = job_seq;

                let w0 = JOB_W0.load(Ordering::Relaxed);
                let base_seq = (w0 & 0xFFFF) as u16;
                let mask = ((w0 >> 16) & 0xFFFF) as u16;
                let pay_len = ((w1 & 0xFF) as usize).min(TURBO_OFDM64_PAYLOAD);
                let mcs = Mcs::from_u8(((w1 >> 8) & 0x07) as u8);
                let epoch = TX_EPOCH.load(Ordering::Relaxed);

                let last_slot = 15 - mask.leading_zeros() as u8;
                for slot in 0..16u8 {
                    if JOB_CANCEL.load(Ordering::Acquire) {
                        break;
                    }
                    if (mask & (1u16 << slot)) == 0 {
                        continue;
                    }
                    let is_last = slot == last_slot;
                    let flags = if is_last {
                        FrameFlags(FrameFlags::ENC)
                    } else {
                        FrameFlags(FrameFlags::ENC | FrameFlags::FRAG)
                    };
                    let seq = base_seq.wrapping_add(u16::from(slot));
                    let ep = if seq < base_seq {
                        epoch.wrapping_add(1)
                    } else {
                        epoch
                    };
                    let hdr = LinkHeader {
                        net_id: NET_ID,
                        flags,
                        current_mcs: mcs,
                        peer_mcs_hint: mcs,
                        src_addr: NODE_ADDR,
                        dst_addr: ROOT_ADDR,
                        seq,
                        rx_snr_db: 20,
                        payload_len: pay_len as u16,
                        csa: None,
                        epoch: Some(ep),
                    };
                    fill_turbo_payload(&mut pay[..pay_len], seq, slot);
                    let Ok(wlen) = encode_frame_with(
                        Esp32S3Pie,
                        &hdr,
                        &pay[..pay_len],
                        Some(&INSECURE_EXAMPLE_AES128_KEY),
                        &mut wire,
                    ) else {
                        continue;
                    };

                    let tag = usize::from(slot) | if is_last { 0x80 } else { 0 };
                    if mcs.is_ofdm() {
                        let mut profile = OfdmProfile::new(mcs, NET_ID);
                        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
                        let mut stream = ofdm_modem.begin_tx_with(
                            Esp32S3Pie,
                            profile,
                            &wire[..wlen],
                            OFDM_TX_AMP,
                        );
                        while !prod.try_push_with(tag, |dst| stream.next_chunk(dst).written) {
                            if JOB_CANCEL.load(Ordering::Acquire) {
                                break;
                            }
                            core::hint::spin_loop();
                        }
                    } else {
                        let mut profile = MskProfile::new(mcs, NET_ID);
                        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
                        let n_air = build_msk_air_bytes(profile, &wire[..wlen], &mut air);
                        if n_air == 0 {
                            continue;
                        }
                        let (tx_sps, dphi) = profile.tx_params();
                        while !prod.try_push_with(tag, |dst| {
                            Esp32S3Pie.modulate_2fsk_bytes_dac_iq10(
                                &air[..n_air],
                                tx_sps,
                                dphi,
                                MSK_TX_AMP,
                                dst,
                            )
                        }) {
                            if JOB_CANCEL.load(Ordering::Acquire) {
                                break;
                            }
                            core::hint::spin_loop();
                        }
                    }
                }
                while !prod.try_push_with(0xFF, |_| 0) {
                    core::hint::spin_loop();
                }
            }
        })
        .expect("start Core 1 Turbo TX pre-mod");

    let sack_ex = SACK_EX.take();
    let sack_msk_scratch = SACK_MSK_SCRATCH.take();
    let sack_msk_modem: MskModem<SACK_BURST_WORDS, 0, DEFAULT_MSK_MAX_WIRE, 0> = MskModem;
    let warm_gate = MskProfile::new(Mcs::Msk2m, NET_ID).gate;

    ctx.radio.set_tx_wideband(true);
    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        sack_ex.push_chunk(raw, warm_gate, |_| {});
        warm_chunks += 1;
        warm_chunks < 64
    });
    let _ = writeln!(
        ctx.uart,
        "[ofdm-turbo-tx] dual-core pipelined encrypted OFDM+MSK4M SACK TX active (ch75=2475MHz bb_filt={:?})",
        ctx.radio.read_bb_filters()
    );

    let mut next_seq: u16 = 0;
    let mut job_seq: u32 = 0;
    let mut sweep_idx: usize = 0;

    loop {
        let (mcs, pay_len, win_len, bursts, ifg_us) = SWEEPS[sweep_idx];
        let sack_wait_ms = u64::from(mcs.sack_timeout_ms(pay_len));
        sweep_idx = (sweep_idx + 1) % SWEEPS.len();
        let win_mask: u16 = if win_len >= 16 {
            u16::MAX
        } else {
            (1u16 << win_len) - 1
        };

        let mut sack_msk_prof = MskProfile::new(Mcs::Msk2m, NET_ID);
        sack_msk_prof.key = Some(INSECURE_EXAMPLE_AES128_KEY);

        let mut total_acked: u32 = 0;
        let mut total_retx: u32 = 0;
        let mut total_sacks: u32 = 0;
        let mut total_ovr: u32 = 0;
        let mut mer_sum: i32 = 0;
        let mut spec_active = false;
        let t_sweep = Instant::now();

        for b in 0..bursts {
            let base_seq = next_seq;
            next_seq = next_seq.wrapping_add(u16::from(win_len));
            if next_seq < base_seq {
                TX_EPOCH.fetch_add(1, Ordering::Relaxed);
            }
            let mut acked_mask: u16 = 0;

            for round in 0..3u8 {
                let mask = win_mask & !acked_mask;
                if mask == 0 {
                    break;
                }
                if round > 0 {
                    total_retx += mask.count_ones();
                }

                if mcs.is_ofdm() {
                    if round == 0 && spec_active {
                        spec_active = false;
                    } else {
                        if spec_active {
                            JOB_CANCEL.store(true, Ordering::Release);
                            let mut drained = false;
                            while !drained {
                                let got = cons.try_consume(|_, slot_id| {
                                    if slot_id == 0xFF {
                                        drained = true;
                                    }
                                });
                                if !got {
                                    core::hint::spin_loop();
                                }
                            }
                            JOB_CANCEL.store(false, Ordering::Release);
                            spec_active = false;
                        }
                        job_seq = (job_seq + 1) & 0x7FFFF;
                        let w0 = u32::from(base_seq) | (u32::from(mask) << 16);
                        let w1 = (1u32 << 31)
                            | ((pay_len as u32) & 0xFF)
                            | (u32::from(mcs.as_u8()) << 8)
                            | (job_seq << 12);
                        JOB_W0.store(w0, Ordering::Relaxed);
                        JOB_W1.store(w1, Ordering::Release);
                    }

                    let mut round_done = false;
                    while !round_done {
                        let got = cons.try_consume(|dac_words, slot_id| {
                            if slot_id == 0xFF {
                                round_done = true;
                                return;
                            }
                            let _ = ctx.radio.transmit_raw_dac(None, dac_words);
                        });
                        if !got {
                            core::hint::spin_loop();
                        }
                    }

                    if b + 1 < bursts && !spec_active {
                        job_seq = (job_seq + 1) & 0x7FFFF;
                        let w0 = u32::from(next_seq) | (u32::from(win_mask) << 16);
                        let w1 = (1u32 << 31)
                            | ((pay_len as u32) & 0xFF)
                            | (u32::from(mcs.as_u8()) << 8)
                            | (job_seq << 12);
                        JOB_W0.store(w0, Ordering::Relaxed);
                        JOB_W1.store(w1, Ordering::Release);
                        spec_active = true;
                    }
                } else {
                    let mut wire = [0u8; TURBO_MAX_WIRE];
                    let mut air = [0u8; TURBO_MAX_MSK_AIR];
                    let mut pay = [0u8; TURBO_OFDM64_PAYLOAD];
                    let mut msk_prof = MskProfile::new(mcs, NET_ID);
                    msk_prof.key = Some(INSECURE_EXAMPLE_AES128_KEY);
                    let (tx_sps, dphi) = msk_prof.tx_params();
                    let epoch = TX_EPOCH.load(Ordering::Relaxed);
                    let last_slot = 15 - mask.leading_zeros() as u8;

                    for slot in 0..win_len {
                        if (mask & (1u16 << slot)) == 0 {
                            continue;
                        }
                        let is_last = slot == last_slot;
                        let flags = if is_last {
                            FrameFlags(FrameFlags::ENC)
                        } else {
                            FrameFlags(FrameFlags::ENC | FrameFlags::FRAG)
                        };
                        let seq = base_seq.wrapping_add(u16::from(slot));
                        let ep = if seq < base_seq {
                            epoch.wrapping_add(1)
                        } else {
                            epoch
                        };
                        let hdr = LinkHeader {
                            net_id: NET_ID,
                            flags,
                            current_mcs: mcs,
                            peer_mcs_hint: mcs,
                            src_addr: NODE_ADDR,
                            dst_addr: ROOT_ADDR,
                            seq,
                            rx_snr_db: 20,
                            payload_len: pay_len as u16,
                            csa: None,
                            epoch: Some(ep),
                        };
                        fill_turbo_payload(&mut pay[..pay_len], seq, slot);
                        if let Ok(wlen) = encode_frame_with(
                            Esp32S3Pie,
                            &hdr,
                            &pay[..pay_len],
                            Some(&INSECURE_EXAMPLE_AES128_KEY),
                            &mut wire,
                        ) {
                            let n_air = build_msk_air_bytes(msk_prof, &wire[..wlen], &mut air);
                            if n_air > 0 {
                                let _ = ctx.radio.transmit_dac_in_place(None, |dst| {
                                    Esp32S3Pie.modulate_2fsk_bytes_dac_iq10(
                                        &air[..n_air],
                                        tx_sps,
                                        dphi,
                                        MSK_TX_AMP,
                                        dst,
                                    )
                                });
                                if !is_last && ifg_us > 0 {
                                    let g = Instant::now();
                                    while g.elapsed() < Duration::from_micros(ifg_us) {}
                                }
                            }
                        }
                    }
                }

                sack_ex.reset_burst();
                let wait = Instant::now();
                let mut got_sack = false;
                let rx_gate = sack_msk_prof.gate;
                ctx.radio.stream_gapless(256, |raw, ovr| {
                    if ovr {
                        total_ovr = total_ovr.wrapping_add(1);
                    }
                    sack_ex.push_chunk(raw, rx_gate, |burst| {
                        if got_sack {
                            return;
                        }
                        let mut on_sack = |f: &LinkFrame, meta: RxMeta| {
                            if f.hdr.dst_addr == NODE_ADDR
                                && let Some((s_base, s_mask)) = f.sack_window()
                            {
                                for slot in 0..win_len {
                                    let seq = base_seq.wrapping_add(u16::from(slot));
                                    let delta = seq.wrapping_sub(s_base) as i16;
                                    if delta < 0
                                        || ((delta as u16) < 16
                                            && (s_mask & (1u16 << (delta as u16))) != 0)
                                    {
                                        acked_mask |= 1u16 << slot;
                                    }
                                }
                                total_sacks += 1;
                                mer_sum += i32::from(meta.snr_db_q4 >> 4);
                                got_sack = true;
                            }
                        };
                        let _ = sack_msk_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            sack_msk_prof,
                            burst,
                            sack_msk_scratch,
                            &mut on_sack,
                        );
                    });
                    !got_sack && wait.elapsed() < Duration::from_millis(sack_wait_ms)
                });

                if acked_mask == win_mask {
                    break;
                }
            }
            total_acked += acked_mask.count_ones();
        }

        let elapsed_us = t_sweep.elapsed().as_micros().max(1);
        let total_frames = bursts * u32::from(win_len);
        let payload_bits = u64::from(total_acked) * (pay_len as u64) * 8;
        let goodput_kbps = (payload_bits * 1_000) / elapsed_us;
        let avg_mer = mer_sum.checked_div(total_sacks as i32).unwrap_or(0);
        let _ = writeln!(
            ctx.uart,
            "[ofdm-turbo-tx] {} {bursts}x{win_len}x{pay_len}B ifg={ifg_us}us: ack={total_acked}/{total_frames} retx={total_retx} sacks={total_sacks} goodput={goodput_kbps}kbps ({}.{:02}Mbps) mer={avg_mer}dB ovr={total_ovr}",
            mcs.name(),
            goodput_kbps / 1_000,
            (goodput_kbps % 1_000) / 10
        );
    }
}
