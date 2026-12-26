//! `ESP32-S3` sub-noise `CSS SF10 + K = 7 R1/2` Soft-Viterbi amplitude-sweep transmitter.
//!
//! Transmits AES-128-CCM-encrypted `CSS SF10` (`M = 1,024`, `30.1 dB` processing gain)
//! frames on channel 75 (`2,475 MHz`) while stepping TX DAC amplitude down from `64` to `1`
//! to exercise sub-noise decoding on a paired `css_deep_rx` receiver.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::{Radio, TxModem};
use sdr_link::{
    CssDeepModem, CssDeepProfile, CssDeepSf, CssRxPacing, FrameFlags, LinkHeader,
    MAX_CSS_DEEP_SYMS, MAX_WIRE_LEN, Mcs, ROOT_ADDR, encode_css_deep_symbols, encode_frame_with,
};

const NET_ID: u16 = 0xBEEF;
const BLOCK_WIRE_BYTES: u8 = 26;

#[esp_hal::main]
fn main() -> ! {
    const AMPS: &[i16] = &[64, 16, 8, 4, 2, 1];

    let mut ctx = init_app(BootConfig::telemetry("css-deep-tx", 2_475_000, Some(0)));
    warn_example_key(&mut ctx.uart);
    let _ = ctx.radio.set_rx_gain_pct(Some(0));

    let profile = CssDeepProfile {
        sf: CssDeepSf::Sf10,
        net_id: NET_ID,
        block_wire_bytes: BLOCK_WIRE_BYTES,
        key: Some(INSECURE_EXAMPLE_AES128_KEY),
        pacing: CssRxPacing::FULL_RATE,
    };
    let modem: CssDeepModem<2_048, 320> = CssDeepModem;

    let _ = writeln!(
        ctx.uart,
        "[css-deep-tx] SF10 (M=1024, 30.1dB gain) + K=7 R1/2 Soft-Viterbi + AES-128-CCM amp sweep on ch75=2475MHz (syms={} airtime~{}ms)",
        profile.payload_syms(),
        ((15 + profile.payload_syms()) * 1_024) / 1_000
    );

    let mut seq: u16 = 0;
    let mut amp_idx: usize = 0;

    loop {
        let amp = AMPS[amp_idx];
        amp_idx = (amp_idx + 1) % AMPS.len();

        for _rep in 0..4u8 {
            let hdr = LinkHeader {
                net_id: NET_ID,
                flags: FrameFlags(FrameFlags::ENC),
                current_mcs: Mcs::CssSf8,
                peer_mcs_hint: Mcs::CssSf8,
                src_addr: 0x0012,
                dst_addr: ROOT_ADDR,
                seq,
                rx_snr_db: amp as i8,
                payload_len: 0,
                csa: None,
                epoch: Some(1),
            };
            seq = seq.wrapping_add(1);

            let mut wire = [0u8; MAX_WIRE_LEN];
            if let Ok(wlen) = encode_frame_with(
                Esp32S3Pie,
                &hdr,
                &[],
                Some(&INSECURE_EXAMPLE_AES128_KEY),
                &mut wire,
            ) {
                let mut syms = [0u16; MAX_CSS_DEEP_SYMS];
                let n_syms = encode_css_deep_symbols(profile, &wire[..wlen], &mut syms);
                if n_syms > 0 {
                    let mut stream = modem.begin_tx(profile, &syms[..n_syms], amp);
                    let _ = ctx.radio.transmit_stream(None, &mut stream);
                } else {
                    let _ = writeln!(ctx.uart, "[css-deep-tx] ERR encode wlen={wlen}");
                }
            }

            // Physical inter-frame quiet guard derived from SF symbol duration (`8` symbols =
            // `8.192 ms` at SF10, enough for RX sync reset + `+M` fallback check).
            let guard_us = (8 * profile.sf.chips()) as u64;
            let gap = Instant::now();
            while gap.elapsed() < Duration::from_micros(guard_us) {}
        }

        let _ = writeln!(
            ctx.uart,
            "[css-deep-tx] sent 4x SF10+FEC+CCM frames @ amp={amp} (seq={seq})"
        );
    }
}
