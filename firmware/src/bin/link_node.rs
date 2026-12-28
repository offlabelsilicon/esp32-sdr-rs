//! `ESP32-S3` `sdr-link` full 8-tier adaptive initiator (`MCS 0..=7` CSS + MSK + 64-pt
//! BFP OFDM + 16-packet `SACK` + live `Spectrum83` CSA channel hopping + AES-128-CCM).
//!
//! Walks `MCS 7 -> 6 -> 5 -> 4 -> 3 -> 2 -> 1 -> 0` with negotiated `MCS_COMMIT` shifts
//! against a paired `link_peer` board on channel 75 (`2,475 MHz`).

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp_hal::uart::Uart;
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::SocRadio;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::{
    BurstAdapterState, BurstRxModem, Complex32, ISM_SCAN_HOPS_KHZ, Radio, RxMeta, Spectrum83,
    StreamingRxModem, TxModem,
};
use sdr_link::{
    AdaptiveChannelManager, ChannelPolicy, CssModem, CssProfile, CssRxPacing, CssSf, CssState,
    LinkConfig, LinkController, LinkFrame, LinkHeader, MAX_CSS_SYMS, MAX_MSK_AIR_BYTES,
    MAX_WIRE_LEN, Mcs, MskModem, MskProfile, MskScratch, OfdmModem, OfdmProfile, OfdmScratch,
    ROOT_ADDR, build_msk_air_bytes, encode_css_symbols, encode_frame_with,
};
use static_cell::ConstStaticCell;

// Single-core S3 SRAM sizing keeping `.bss` clear below `BANK0` (`0x3FCB_0000`).
// Incremental 1-symbol `DecodePayload` needs only lookback depth; 8,192 chips = 32 SF8 / 64 SF7 syms.
const CSS_RING_CHIPS: usize = 8_192;
// 11,520 words (720 us @ 16 MS/s) accommodates encrypted MSK-1M-FEC frames with 8-byte CCM MIC
// plus pre/post burst-gate guards (~11,008 words).
const MSK_BURST_WORDS: usize = 11_520;
const MSK_VITERBI_BITS: usize = 512;
const OFDM_VITERBI_BITS: usize = 1_056;
const CSS_RX_CHUNK_WORDS: usize = 2_048;
const MSK_RX_CHUNK_WORDS: usize = 256;
// PIE-accelerated `dechirp_and_fft_peak_bfp` + incremental 1-symbol `DecodePayload`
// runs at < 50% single-core CPU load, enabling full-rate preamble/SFD pacing.
const CSS_PACING: CssRxPacing = CssRxPacing::FULL_RATE;

type BoardMskScratch = MskScratch<MSK_BURST_WORDS, MSK_VITERBI_BITS>;
type BoardMskModem = MskModem<MSK_BURST_WORDS, MSK_VITERBI_BITS>;
type BoardOfdmScratch = OfdmScratch<OFDM_VITERBI_BITS>;
type BoardOfdmModem = OfdmModem<OFDM_VITERBI_BITS>;
type BoardCssState = CssState<CSS_RING_CHIPS>;
type BoardCssModem = CssModem<CSS_RING_CHIPS>;

const NET_ID: u16 = 0x1337;
const NODE_ADDR: u16 = 0x0012;

static MSK_STATE: ConstStaticCell<BurstAdapterState<BoardMskScratch, MSK_BURST_WORDS>> =
    ConstStaticCell::new(BurstAdapterState::new(BoardMskScratch::new()));
static OFDM_SCRATCH: ConstStaticCell<BoardOfdmScratch> =
    ConstStaticCell::new(BoardOfdmScratch::new());
static CSS_STATE: ConstStaticCell<BoardCssState> = ConstStaticCell::new(BoardCssState::new());

struct RxStates<'a> {
    msk: &'a mut BurstAdapterState<BoardMskScratch, MSK_BURST_WORDS>,
    ofdm: &'a mut BoardOfdmScratch,
    css: &'a mut BoardCssState,
}

fn mcs_to_css_sf(mcs: Mcs) -> CssSf {
    match mcs {
        Mcs::CssSf7 => CssSf::Sf7,
        _ => CssSf::Sf8,
    }
}

fn tx_link_frame(
    radio: &mut SocRadio,
    mcs: Mcs,
    hdr: &LinkHeader,
    payload: &[u8],
    amp: i16,
) -> bool {
    let mut wire = [0u8; MAX_WIRE_LEN];
    let Ok(wlen) = encode_frame_with(
        Esp32S3Pie,
        hdr,
        payload,
        Some(&INSECURE_EXAMPLE_AES128_KEY),
        &mut wire,
    ) else {
        return false;
    };

    if mcs.is_css() {
        let profile = CssProfile {
            sf: mcs_to_css_sf(mcs),
            net_id: NET_ID,
            key: Some(INSECURE_EXAMPLE_AES128_KEY),
            pacing: CSS_PACING,
        };
        let mut syms = [0u8; MAX_CSS_SYMS];
        let n_syms = encode_css_symbols(profile, &wire[..wlen], &mut syms);
        if n_syms == 0 {
            return false;
        }
        let modem: BoardCssModem = CssModem;
        let mut stream = modem.begin_tx(profile, &syms[..n_syms], amp);
        radio.transmit_stream(None, &mut stream).is_ok()
    } else if mcs.is_ofdm() {
        let mut profile = OfdmProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: BoardOfdmModem = OfdmModem;
        let mut stream = modem.begin_tx_with(Esp32S3Pie, profile, &wire[..wlen], amp);
        radio.transmit_stream(None, &mut stream).is_ok()
    } else {
        let mut profile = MskProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let mut air = [0u8; MAX_MSK_AIR_BYTES];
        let n_air = build_msk_air_bytes(profile, &wire[..wlen], &mut air);
        if n_air == 0 {
            return false;
        }
        let modem: BoardMskModem = MskModem;
        let mut stream = modem.begin_tx(profile, &air[..n_air], amp);
        radio.transmit_stream(None, &mut stream).is_ok()
    }
}

fn rx_wait_frame(
    radio: &mut SocRadio,
    mcs: Mcs,
    rx: &mut RxStates<'_>,
    timeout_ms: u64,
    mut accept: impl FnMut(&LinkFrame) -> bool,
) -> (Option<(LinkFrame, RxMeta)>, u32) {
    let mut got: Option<(LinkFrame, RxMeta)> = None;
    let mut overruns: u32 = 0;
    let mut chunks: u32 = 0;
    let start = Instant::now();
    let limit = Duration::from_millis(timeout_ms);

    if mcs.is_css() {
        let profile = CssProfile {
            sf: mcs_to_css_sf(mcs),
            net_id: NET_ID,
            key: Some(INSECURE_EXAMPLE_AES128_KEY),
            pacing: CSS_PACING,
        };
        let modem: BoardCssModem = CssModem;
        modem.reset(rx.css);
        radio.stream_gapless(CSS_RX_CHUNK_WORDS, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            modem.push_iq10_with(Esp32S3Pie, profile, raw, rx.css, |frame, meta| {
                if got.is_none() && accept(frame) {
                    got = Some((*frame, meta));
                }
            });
            let elapsed = start.elapsed();
            let hold_active = rx.css.is_active() && elapsed < limit + limit;
            got.is_none() && (!chunks.is_multiple_of(4) || elapsed < limit || hold_active)
        });
    } else if mcs.is_ofdm() {
        let mut profile = OfdmProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: BoardOfdmModem = OfdmModem;
        let gate = modem.gate_config(profile);
        rx.msk.extractor.reset_burst();
        radio.stream_gapless(MSK_RX_CHUNK_WORDS, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            rx.msk.extractor.push_chunk(raw, gate, |burst| {
                modem.demod_burst_iq10_with(Esp32S3Pie, profile, burst, rx.ofdm, |frame, meta| {
                    if got.is_none() && accept(frame) {
                        got = Some((*frame, meta));
                    }
                });
            });
            got.is_none() && (!chunks.is_multiple_of(8) || start.elapsed() < limit)
        });
    } else {
        let mut profile = MskProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: BoardMskModem = MskModem;
        let gate = modem.gate_config(profile);
        rx.msk.extractor.reset_burst();
        radio.stream_gapless(MSK_RX_CHUNK_WORDS, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            rx.msk.extractor.push_chunk(raw, gate, |burst| {
                modem.demod_burst_iq10_with(
                    Esp32S3Pie,
                    profile,
                    burst,
                    &mut rx.msk.scratch,
                    |frame, meta| {
                        if got.is_none() && accept(frame) {
                            got = Some((*frame, meta));
                        }
                    },
                );
            });
            got.is_none() && (!chunks.is_multiple_of(8) || start.elapsed() < limit)
        });
    }

    (got, overruns)
}

fn run_sack_burst_bench(
    radio: &mut SocRadio,
    uart: &mut Uart<'_, esp_hal::Blocking>,
    ctrl: &mut LinkController,
    rx: &mut RxStates<'_>,
    tx_amp: i16,
    bursts: u32,
) {
    const BURST_LEN: u8 = 8;
    const PAY_LEN: usize = 64;

    let mcs = ctrl.current_mcs();
    let mut total_frames: u32 = 0;
    let mut total_acked: u32 = 0;
    let mut total_retx: u32 = 0;
    let mut total_sacks: u32 = 0;
    let mut total_ovr: u32 = 0;
    let mut mer_sum: i32 = 0;
    let t_all = Instant::now();

    for b in 0..bursts {
        let Ok(mut tx_win) = ctrl.begin_sack_burst(ROOT_ADDR, BURST_LEN) else {
            break;
        };
        total_frames += u32::from(BURST_LEN);

        for round in 0..3u8 {
            let missing = tx_win.missing_mask();
            if missing == 0 {
                break;
            }
            let mut rem_mask = missing;
            for slot in 0..BURST_LEN {
                let bit = 1u16 << slot;
                if (rem_mask & bit) == 0 {
                    continue;
                }
                rem_mask &= !bit;
                if round > 0 {
                    total_retx += 1;
                }
                let hdr = tx_win.header_for_slot(slot, PAY_LEN as u16);
                let mut pay = [0u8; PAY_LEN];
                pay[0..4].copy_from_slice(b"SACK");
                pay[4..8].copy_from_slice(&b.to_le_bytes());
                pay[8] = slot;
                for (i, byte) in pay[9..].iter_mut().enumerate() {
                    *byte = ((i as u8).wrapping_mul(37)).wrapping_add(slot);
                }
                let _ = tx_link_frame(radio, mcs, &hdr, &pay, tx_amp);
                // Pace inter-frame gap to the peer's physical single-core demod turnaround;
                // open RX immediately after the last frame so the peer's SACK reply is caught.
                if rem_mask != 0 {
                    let gap_us = u64::from(mcs.single_core_ifg_us(PAY_LEN));
                    let gap = Instant::now();
                    while gap.elapsed() < Duration::from_micros(gap_us) {}
                }
            }

            let sack_wait_ms = u64::from(mcs.sack_timeout_ms(PAY_LEN));
            let (sack_opt, ovr) = rx_wait_frame(radio, mcs, rx, sack_wait_ms, |f| {
                f.hdr.dst_addr == NODE_ADDR && f.sack_window().is_some()
            });
            total_ovr = total_ovr.wrapping_add(ovr);
            if let Some((sack, meta)) = sack_opt {
                let _ = ctrl.on_sack_received(&sack, meta, &mut tx_win, 0);
                total_sacks += 1;
                mer_sum += i32::from(meta.snr_db_q4 >> 4);
            }
            if tx_win.is_complete() {
                break;
            }
        }
        total_acked += u32::from(tx_win.acked_count());
    }

    let elapsed_us = t_all.elapsed().as_micros().max(1);
    let payload_bits = u64::from(total_acked) * (PAY_LEN as u64) * 8;
    let goodput_kbps = (payload_bits * 1_000) / elapsed_us;
    let avg_mer = if total_sacks > 0 {
        mer_sum / (total_sacks as i32)
    } else {
        0
    };
    let _ = writeln!(
        uart,
        "[sdr-link-node] SACK({}) {bursts}x{BURST_LEN}x{PAY_LEN}B: ack={total_acked}/{total_frames} retx={total_retx} sacks={total_sacks} goodput={goodput_kbps}kbps mer={avg_mer}dB ovr={total_ovr}",
        mcs.name()
    );
}

#[allow(clippy::too_many_lines)]
fn run_live_csa_hop_demo(
    radio: &mut SocRadio,
    uart: &mut Uart<'_, esp_hal::Blocking>,
    ctrl: &mut LinkController,
    chan_mgr: &mut AdaptiveChannelManager,
    rx: &mut RxStates<'_>,
    tx_amp: i16,
) {
    let t_scan = Instant::now();
    let mut spec = Spectrum83::new();
    let mut fft_buf = [Complex32::ZERO; 64];
    for &lo_khz in &ISM_SCAN_HOPS_KHZ {
        let _ = radio.fast_tune_khz(lo_khz);
        if let Ok(raw) = radio.capture_raw(1_024) {
            spec.accumulate_capture_iq10_with(Esp32S3Pie, lo_khz, raw, &mut fft_buf);
        }
    }
    let scan_ms = t_scan.elapsed().as_millis();
    let _ = radio.fast_tune_khz(ctrl.active_freq_khz());
    chan_mgr.update_from_spectrum(&spec, 1);

    let orig_ch = ctrl.active_ch();
    let mut target_ch = chan_mgr.select_best_channel(1, 68, 81, 1);
    if target_ch == orig_ch {
        target_ch = if orig_ch == 78 { 72 } else { 78 };
    }
    let (busy_ch, busy_q4) = spec.busiest_bin();
    let (quiet_ch, quiet_q4) = spec.quietest_bin(68, 81);
    let _ = writeln!(
        uart,
        "[sdr-link-node] Spectrum83 scan={scan_ms}ms busiest=ch{busy_ch}({}dB) quietest=ch{quiet_ch}({}dB) -> CSA ch{orig_ch}->ch{target_ch}",
        busy_q4 >> 4,
        quiet_q4 >> 4
    );

    let cur_mcs = ctrl.current_mcs();
    for (hop_dest, verify_frames) in [(target_ch, 10u32), (orig_ch, 5u32)] {
        ctrl.schedule_csa(hop_dest, 3);
        let mut switched = false;
        let mut final_misses = 0u8;
        for _ in 0..8 {
            let Ok(mut hdr) = ctrl.prepare_data_header(ROOT_ADDR, 8) else {
                break;
            };
            hdr.peer_mcs_hint = cur_mcs;
            let is_final = hdr.csa.is_some_and(|c| c.csa_count <= 1);
            if tx_link_frame(radio, cur_mcs, &hdr, b"CSA-HOP!", tx_amp) {
                let (ack_opt, _) = rx_wait_frame(radio, cur_mcs, rx, 10, |f| {
                    f.hdr.dst_addr == NODE_ADDR && f.acked_seq() == Some(hdr.seq)
                });
                if let Some((ack, meta)) = ack_opt {
                    let _ = ctrl.on_ack_received(&ack, meta, hdr.seq, 0);
                    if let Some(new_ch) = ctrl.commit_csa_on_ack(hdr.seq) {
                        let _ = radio.fast_tune_khz(ctrl.active_freq_khz());
                        chan_mgr.set_active_ch(new_ch);
                        switched = true;
                        break;
                    }
                } else if is_final {
                    final_misses += 1;
                    if final_misses >= 2 {
                        ctrl.set_active_ch(hop_dest);
                        let _ = radio.fast_tune_khz(ctrl.active_freq_khz());
                        chan_mgr.set_active_ch(hop_dest);
                        switched = true;
                        break;
                    }
                    ctrl.schedule_csa(hop_dest, 1);
                }
            }
        }

        let settle_us = u64::from(cur_mcs.single_core_ifg_us(8));
        let settle = Instant::now();
        while settle.elapsed() < Duration::from_micros(settle_us) {}

        let mut acked = 0u32;
        let mut rtt_min = u64::MAX;
        for i in 0..verify_frames {
            let Ok(mut hdr) = ctrl.prepare_data_header(ROOT_ADDR, 8) else {
                break;
            };
            hdr.peer_mcs_hint = cur_mcs;
            let mut pay = *b"NEWCH000";
            pay[5] = b'0' + (i as u8 % 10);
            let t0 = Instant::now();
            if tx_link_frame(radio, cur_mcs, &hdr, &pay, tx_amp) {
                let (ack_opt, _) = rx_wait_frame(radio, cur_mcs, rx, 10, |f| {
                    f.hdr.dst_addr == NODE_ADDR && f.acked_seq() == Some(hdr.seq)
                });
                if let Some((ack, meta)) = ack_opt {
                    let rtt = t0.elapsed().as_micros();
                    let _ = ctrl.on_ack_received(&ack, meta, hdr.seq, rtt as u32);
                    acked += 1;
                    rtt_min = rtt_min.min(rtt);
                }
            }
        }
        let rtt_d = if acked > 0 { rtt_min } else { 0 };
        let _ = writeln!(
            uart,
            "[sdr-link-node] CSA verified ch{} ({}kHz) switched={switched}: ack={acked}/{verify_frames} min_rtt={rtt_d}us",
            ctrl.active_ch(),
            ctrl.active_freq_khz()
        );
    }
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    const STAGES: [(Mcs, i16, u8, u32, bool); 8] = [
        (Mcs::Ofdm64Qam, 320, sdr_core::DEFAULT_RX_GAIN_PCT, 30, true),
        (Mcs::Ofdm16Qam, 320, sdr_core::DEFAULT_RX_GAIN_PCT, 30, true),
        (Mcs::OfdmQpsk, 300, sdr_core::DEFAULT_RX_GAIN_PCT, 30, false),
        (Mcs::Msk4m, 192, sdr_core::DEFAULT_RX_GAIN_PCT, 30, false),
        (Mcs::Msk2m, 192, sdr_core::DEFAULT_RX_GAIN_PCT, 30, false),
        (Mcs::Msk1mFec, 144, 40, 20, false),
        (Mcs::CssSf7, 64, 55, 10, false),
        (Mcs::CssSf8, 32, 62, 8, false),
    ];

    let mut ctx = init_app(BootConfig::telemetry(
        "link-node",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    warn_example_key(&mut ctx.uart);
    // Wideband TX filter prevents outer-subcarrier roll-off on 12 MHz OFDM-64QAM and MSK-4M.
    ctx.radio.set_tx_wideband(true);

    let mut rx = RxStates {
        msk: MSK_STATE.take(),
        ofdm: OFDM_SCRATCH.take(),
        css: CSS_STATE.take(),
    };

    let mut cfg = LinkConfig::auto_full(NET_ID, NODE_ADDR);
    cfg.key = Some(INSECURE_EXAMPLE_AES128_KEY);
    cfg.channel_policy = ChannelPolicy::Adaptive {
        home_ch: 75,
        scan_interval_s: 30,
        cooldown_s: 60,
    };
    let mut chan_mgr = AdaptiveChannelManager::from_policy(cfg.channel_policy);
    let mut ctrl = LinkController::new(cfg, Mcs::Ofdm64Qam, 1);

    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        rx.msk
            .extractor
            .push_chunk(raw, sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM, |_| {});
        warm_chunks += 1;
        warm_chunks < 64
    });

    let _ = writeln!(
        ctx.uart,
        "[sdr-link-node] active addr=0x{NODE_ADDR:04x} net=0x{NET_ID:04x} ch75/2475MHz AES-128-CCM (MCS 7..0 + SACK)"
    );

    let mut stage_idx: usize = 0;

    loop {
        let (stage_mcs, tx_amp, rx_gain, frames_target, do_sack) = STAGES[stage_idx];
        let next_mcs = STAGES[(stage_idx + 1) % STAGES.len()].0;
        let _ = ctx.radio.set_rx_gain_pct(Some(rx_gain));
        let mut gwarm_chunks = 0u32;
        let warm_gate = if stage_mcs.is_ofdm() {
            sdr_link::ofdm::OFDM_BURST_GATE
        } else {
            sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM
        };
        rx.msk.extractor.reset_burst();
        ctx.radio.stream_gapless(256, |raw, _| {
            rx.msk.extractor.push_chunk(raw, warm_gate, |_| {});
            gwarm_chunks += 1;
            gwarm_chunks < 32
        });

        let mut sent: u32 = 0;
        let mut acked: u32 = 0;
        let mut rtt_min: u64 = u64::MAX;
        let mut rtt_sum: u64 = 0;
        let mut snr_sum: i32 = 0;
        let mut peer_snr_sum: i32 = 0;
        let mut last_cfo: i16 = 0;
        let mut total_ovr: u32 = 0;
        let mut shifted = false;
        let mut shift_tries: u8 = 0;
        let mut sack_done = !do_sack;
        let mut csa_done = stage_mcs != Mcs::Msk2m;

        while sent < frames_target || !sack_done || !csa_done || !shifted {
            if sent >= frames_target && !sack_done {
                run_sack_burst_bench(&mut ctx.radio, &mut ctx.uart, &mut ctrl, &mut rx, tx_amp, 5);
                sack_done = true;
            }

            if sent >= frames_target && sack_done && !csa_done {
                run_live_csa_hop_demo(
                    &mut ctx.radio,
                    &mut ctx.uart,
                    &mut ctrl,
                    &mut chan_mgr,
                    &mut rx,
                    tx_amp,
                );
                csa_done = true;
            }

            let cur_mcs = ctrl.current_mcs();
            let pay_len: usize = if cur_mcs.is_ofdm() { 64 } else { 8 };
            let Ok(mut hdr) = ctrl.prepare_data_header(ROOT_ADDR, pay_len as u16) else {
                break;
            };
            let requesting_shift =
                sent >= frames_target && sack_done && csa_done && cur_mcs != next_mcs;
            hdr.peer_mcs_hint = if requesting_shift { next_mcs } else { cur_mcs };

            let mut pay = [0u8; 64];
            pay[0..4].copy_from_slice(b"LINK");
            pay[4..8].copy_from_slice(&sent.to_le_bytes());
            for (i, byte) in pay[8..pay_len].iter_mut().enumerate() {
                *byte = (i as u8).wrapping_mul(19).wrapping_add(sent as u8);
            }

            let ack_timeout_ms = u64::from(cur_mcs.ack_timeout_ms(pay_len));

            let t0 = Instant::now();
            let tx_ok = tx_link_frame(&mut ctx.radio, cur_mcs, &hdr, &pay[..pay_len], tx_amp);
            if requesting_shift {
                shift_tries = shift_tries.saturating_add(1);
            } else {
                sent = sent.wrapping_add(1);
            }

            if tx_ok {
                let (ack_opt, ovr) =
                    rx_wait_frame(&mut ctx.radio, cur_mcs, &mut rx, ack_timeout_ms, |f| {
                        f.hdr.dst_addr == NODE_ADDR && f.acked_seq() == Some(hdr.seq)
                    });
                total_ovr = total_ovr.wrapping_add(ovr);

                if let Some((ack, meta)) = ack_opt {
                    let rtt_us = t0.elapsed().as_micros();
                    let committed = ctrl.on_ack_received(&ack, meta, hdr.seq, rtt_us as u32);
                    if !requesting_shift {
                        acked = acked.wrapping_add(1);
                        rtt_min = rtt_min.min(rtt_us);
                        rtt_sum = rtt_sum.saturating_add(rtt_us);
                        snr_sum += i32::from(meta.snr_db_q4 >> 4);
                        peer_snr_sum += i32::from(ack.hdr.rx_snr_db);
                        last_cfo = meta.cfo_khz;
                    }
                    if committed == Some(next_mcs) {
                        shifted = true;
                    }
                }
            }

            if requesting_shift && shift_tries >= 10 {
                ctrl.apply_committed_mcs(next_mcs);
                shifted = true;
            }
            if !requesting_shift && sent >= frames_target && sack_done && cur_mcs == next_mcs {
                shifted = true;
            }
        }

        let rtt_avg = if acked > 0 {
            rtt_sum / u64::from(acked)
        } else {
            0
        };
        let rtt_min_d = if acked > 0 { rtt_min } else { 0 };
        let avg_snr = if acked > 0 {
            snr_sum / (acked as i32)
        } else {
            0
        };
        let avg_peer_snr = if acked > 0 {
            peer_snr_sum / (acked as i32)
        } else {
            0
        };
        let pct_x10 = if sent > 0 {
            (u64::from(acked) * 1_000) / u64::from(sent)
        } else {
            0
        };
        let _ = writeln!(
            ctx.uart,
            "[sdr-link-node] stage={} (amp={tx_amp} gain={rx_gain}%): ack={acked}/{sent} ({}.{}%) rtt_us min={rtt_min_d} avg={rtt_avg} snr={}dB peer_snr={}dB cfo={last_cfo:+}kHz ovr={total_ovr} -> {}",
            stage_mcs.name(),
            pct_x10 / 10,
            pct_x10 % 10,
            avg_snr,
            avg_peer_snr,
            next_mcs.name()
        );

        stage_idx = (stage_idx + 1) % STAGES.len();
    }
}
