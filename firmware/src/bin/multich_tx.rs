//! `ESP32-S3` zero-hop fixed-LO simultaneous 4-protocol FDM test transmitter.
//!
//! Parks the TX LO at `2,475.000 MHz` with the wideband TX filter open (`±35 MHz`) and
//! sums three digital sub-carriers into one `40 MS/s` DAC burst (`CC2510 @ -5 MHz`,
//! `sdr-link AES-128-CCM @ +1 MHz`, `BLE adv ch 39 @ +5 MHz`), followed by a `Zigbee`
//! ch 25 (`0 MHz`) frame after a `500 us` framing gap — pairing with `multich_rx`.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_ble::{BleModem, BleProfile, CH_ADV_39, build_adv_nonconn_pdu};
use sdr_cc2510::{
    Cc2510Profile, DEFAULT_SYNC16, MAX_AIR_BYTES, build_air_bytes, modulate_40msps_dac_iq10_with,
};
use sdr_core::{SIN256_Q15, Sample, TxModem, TxStream};
use sdr_link::{
    FrameFlags, LinkHeader, MAX_MSK_AIR_BYTES, MAX_WIRE_LEN, Mcs, MskModem, MskProfile, ROOT_ADDR,
    build_msk_air_bytes, encode_frame_with,
};
use sdr_zigbee::{MAX_PSDU, ZigbeeModem, ZigbeeProfile, build_data_frame};
use static_cell::ConstStaticCell;

const NET_ID: u16 = 0x1337;
const ZIGBEE_PAN: u16 = 0x1A2B;
const ZIGBEE_DST: u16 = 0x0002;
const ZIGBEE_SRC: u16 = 0x0001;
const BEACON_MAC: [u8; 6] = [0xC0, 0xFF, 0xEE, 0x53, 0x4C, 0x48];
// Full BLE ADV_NONCONN_IND ("SDR-4CH" + 2B tag) is 35 air bytes = 280 bits * 40 + 160 = 11,360 words.
const MAX_FDM_WORDS: usize = 11_600; // 290 us @ 40 MS/s
// Guard >= 4x RX BurstExtractor 16 us hang blocks (`hang_blocks = 2` + margin) so the
// wideband FDM burst closes cleanly before the companion Zigbee frame starts.
const FDM_TO_ZIGBEE_GUARD_US: u64 = 320;
// Pacing interval between 4-protocol FDM rounds (gives Core 1 ~2.5 ms demod + UART budget).
const FDM_ROUND_GAP_MS: u64 = 5;

// Exact 40 MS/s NCO phase steps: `round(freq_hz / 40e6 * 2^32)`.
const DPHI_NEG5M: u32 = 0xE000_0000; // -5.000 MHz -> 2470 MHz CC2510
const DPHI_POS1M: u32 = 0x0666_6666; // +1.000 MHz -> 2476 MHz sdr-link CCM
const DPHI_POS5M: u32 = 0x2000_0000; // +5.000 MHz -> 2480 MHz BLE ch39

static FDM_I: ConstStaticCell<[i16; MAX_FDM_WORDS]> = ConstStaticCell::new([0; MAX_FDM_WORDS]);
static FDM_Q: ConstStaticCell<[i16; MAX_FDM_WORDS]> = ConstStaticCell::new([0; MAX_FDM_WORDS]);
static TMP_DAC: ConstStaticCell<[u32; MAX_FDM_WORDS]> = ConstStaticCell::new([0; MAX_FDM_WORDS]);

fn mix_add_dac(dac: &[u32], dphi: u32, acc_i: &mut [i16], acc_q: &mut [i16]) {
    let mut ph = 0u32;
    for (idx, &w) in dac.iter().enumerate() {
        let s = Sample::from_esp_dac_iq10(w);
        let a = (ph >> 24) as usize;
        let c = i32::from(SIN256_Q15[(a + 64) & 255]);
        let sn = i32::from(SIN256_Q15[a]);
        let sr = i32::from(s.re);
        let si = i32::from(s.im);
        acc_i[idx] = acc_i[idx].saturating_add(((sr * c - si * sn) >> 15) as i16);
        acc_q[idx] = acc_q[idx].saturating_add(((sr * sn + si * c) >> 15) as i16);
        ph = ph.wrapping_add(dphi);
    }
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("multich-tx", 2_475_000, Some(40)));
    warn_example_key(&mut ctx.uart);
    ctx.radio.set_tx_wideband(true);

    let fdm_i = FDM_I.take();
    let fdm_q = FDM_Q.take();
    let tmp_dac = TMP_DAC.take();

    let _ = writeln!(
        ctx.uart,
        "[multich-tx] fixed-LO 2475.000 MHz simultaneous FDM TX: [CC2510@-5M + sdr-link-CCM@+1M + BLE@+5M] + Zigbee@0M"
    );

    let msk_modem: MskModem<2_048, 64> = MskModem;
    let zb_modem = ZigbeeModem;
    let ble_modem: BleModem<4_096> = BleModem;

    let mut seq: u16 = 0;
    let mut rounds: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        fdm_i.fill(0);
        fdm_q.fill(0);
        let mut fdm_len = 0usize;

        // Layer 1 (-5 MHz = 2470 MHz): TI CC2510 TURBO-1M.
        let mut cc_pay = *b"\0CC2510MCH";
        cc_pay[0] = (seq & 0xFF) as u8;
        let mut cc_air = [0u8; MAX_AIR_BYTES];
        let cc_n = build_air_bytes(DEFAULT_SYNC16, 0x01, NET_ID, &cc_pay, &mut cc_air);
        if cc_n > 0 {
            let n = modulate_40msps_dac_iq10_with(
                Esp32S3Pie,
                Cc2510Profile::Turbo1m,
                &cc_air[..cc_n],
                60,
                tmp_dac,
            );
            mix_add_dac(&tmp_dac[..n], DPHI_NEG5M, fdm_i, fdm_q);
            fdm_len = fdm_len.max(n);
        }

        // Layer 2 (+1 MHz = 2476 MHz): sdr-link MSK-2M with HW AES-128-CCM.
        let hdr = LinkHeader {
            net_id: NET_ID,
            flags: FrameFlags(FrameFlags::ENC),
            current_mcs: Mcs::Msk2m,
            peer_mcs_hint: Mcs::Msk2m,
            src_addr: 0x0012,
            dst_addr: ROOT_ADDR,
            seq,
            rx_snr_db: 20,
            payload_len: 10,
            csa: None,
            epoch: Some(1),
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        if let Ok(wlen) = encode_frame_with(
            Esp32S3Pie,
            &hdr,
            b"LINK-CCM00",
            Some(&INSECURE_EXAMPLE_AES128_KEY),
            &mut wire,
        ) {
            let mut prof = MskProfile::new(Mcs::Msk2m, NET_ID);
            prof.key = Some(INSECURE_EXAMPLE_AES128_KEY);
            let mut air = [0u8; MAX_MSK_AIR_BYTES];
            let n_air = build_msk_air_bytes(prof, &wire[..wlen], &mut air);
            if n_air > 0 {
                let mut stream = msk_modem.begin_tx(prof, &air[..n_air], 64);
                let mut n = 0usize;
                while n < MAX_FDM_WORDS {
                    let c = stream.next_chunk(&mut tmp_dac[n..]);
                    n += c.written;
                    if c.done || c.written == 0 {
                        break;
                    }
                }
                mix_add_dac(&tmp_dac[..n], DPHI_POS1M, fdm_i, fdm_q);
                fdm_len = fdm_len.max(n);
            }
        }

        // Layer 3 (+5 MHz = 2480 MHz): BLE Advertising ch 39 (LE 1M CRC-24).
        let mut ble_adv = [0u8; 64];
        let tag = seq.to_le_bytes();
        let bn = build_adv_nonconn_pdu(BEACON_MAC, "SDR-4CH", &tag, &mut ble_adv);
        if bn > 0 {
            let mut bstream =
                ble_modem.begin_tx(BleProfile::advertising(CH_ADV_39), &ble_adv[..bn], 96);
            let mut n = 0usize;
            while n < MAX_FDM_WORDS {
                let c = bstream.next_chunk(&mut tmp_dac[n..]);
                n += c.written;
                if c.done || c.written == 0 {
                    break;
                }
            }
            mix_add_dac(&tmp_dac[..n], DPHI_POS5M, fdm_i, fdm_q);
            fdm_len = fdm_len.max(n);
        }

        for idx in 0..fdm_len {
            tmp_dac[idx] = Sample::new(fdm_i[idx].clamp(-240, 240), fdm_q[idx].clamp(-240, 240))
                .to_esp_dac_iq10();
        }
        let _ = ctx.radio.transmit_raw_dac_ccount(None, &tmp_dac[..fdm_len]);

        let g_gap = Instant::now();
        while g_gap.elapsed() < Duration::from_micros(FDM_TO_ZIGBEE_GUARD_US) {}

        // Layer 4 (0 MHz = 2475 MHz): IEEE 802.15.4 Zigbee ch 25.
        let mut psdu = [0u8; MAX_PSDU];
        let zn = build_data_frame(
            (seq & 0xFF) as u8,
            ZIGBEE_PAN,
            ZIGBEE_DST,
            ZIGBEE_SRC,
            false,
            b"ZIGBEE25",
            &mut psdu,
        );
        if zn > 0 {
            let mut stream =
                zb_modem.begin_tx(ZigbeeProfile::with_pan(ZIGBEE_PAN), &psdu[..zn], 168);
            let _ = ctx.radio.transmit_stream(None, &mut stream);
        }

        seq = seq.wrapping_add(1);
        rounds = rounds.wrapping_add(1);

        if last_stat.elapsed() >= Duration::from_secs(2) {
            let _ = writeln!(
                ctx.uart,
                "[multich-tx] sent {rounds} fixed-LO FDM rounds (seq={seq}: [CC2510+Link-CCM+BLE] + Zigbee @ 2475MHz)"
            );
            last_stat = Instant::now();
        }
        let g4 = Instant::now();
        while g4.elapsed() < Duration::from_millis(FDM_ROUND_GAP_MS) {}
    }
}
