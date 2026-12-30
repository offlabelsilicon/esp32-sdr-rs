//! Driverless USB-OTG CDC-NCM 1.0 Ethernet NIC backed by ESP32-S3's bare-metal hardware
//! Wi-Fi MAC (`0x6003_3000` / `0x6003_42F8`) + bare-metal HW `AES-128-CCM` / `AES-128-CMAC`.
//!
//! Zero `libnet80211`, zero `libpp`, zero `esp-wifi`, and zero `unsafe` in this binary:
//! - **Core 0 (`WifiMac` + `WifiRateController`):** Drives ESP32-S3's hardware 802.11g/n MAC
//!   directly (`Ofdm6M .. HtMcs7 65 Mbps`) with hardware SIFS+ACK retries, dynamic rate
//!   adaptation, runtime UART0 control (`ch <1..13>`, `rate <auto|mcs7|mcs5|ofdm24|ofdm6>`,
//!   `rekey`), and lock-free SPSC rings.
//! - **Core 1 (`UsbNcmDevice` + `EthL3Shim` + `SessionAuth` + HW `AES-128-CCM`):** Presents a
//!   standard driverless OS Ethernet NIC (`cdc_ncm`) over native USB-OTG (`GPIO19`/`GPIO20`),
//!   performs an authenticated 4-message `AES-128-CMAC` challenge/response handshake using
//!   post-PHY hardware TRNG to derive a fresh 128-bit per-session AES-CCM key (eliminating
//!   `(key, nonce)` reuse across reboots, peer-reboot lockout, and unidirectional-TX teardown),
//!   and aggregates multi-datagram NTB-16 frames for wire-speed USB Bulk I/O.

#![no_std]
#![no_main]
#![deny(unsafe_code)]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};

use esp_hal::clock::CpuClock;
use esp_hal::rng::Rng;
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp32_sdr_fw::boot::{INSECURE_EXAMPLE_AES128_KEY, warn_example_key};
use esp32_sdr_fw::hal::bss_dma_bounds;
use esp32_sdr_fw::hal::esp32s3::usb_ncm::{USB_NCM_EP_OUT_BUF_LEN, UsbNcmDevice};
use esp32_sdr_fw::hal::esp32s3::wifi_mac::{WifiMac, WifiRate, WifiRateController};
use esp32_sdr_fw::hal::pie::{Esp32S3Pie, init_hw_aes};
use esp32_sdr_fw::hal::spsc::SpscChannel;
use sdr_bridge::ncm::{
    ETH_HDR_LEN, EthL3Action, EthL3Shim, NCM_ETH_MAX_SEGMENT, Ntb16Builder, Ntb16Decoder,
};
use sdr_link::crypto::{
    HANDSHAKE_MSG_LEN, SessionAuth, ccm_decrypt_in_place_with, ccm_encrypt_in_place_with,
};
use static_cell::{ConstStaticCell, StaticCell};

/// Maximum IPv4/IPv6 packet carried in a single 802.11 frame (matches CDC-NCM `1280 B` MTU, zero SAR!).
const MAX_IP_MTU: usize = 1_280;
const DOT11_HDR_LEN: usize = 24;
const LINK_HDR_LEN: usize = 14;
const CRYPT_MIC_LEN: usize = 8;
const MAX_AIR_FRAME: usize = DOT11_HDR_LEN + LINK_HDR_LEN + MAX_IP_MTU + CRYPT_MIC_LEN;
const TX_SLOTS: usize = 8;
const RX_SLOTS: usize = 32;

/// Private locally-administered BSSID (`Addr3`) identifying `wifi_ncm` frames on air.
const NET_BSSID: [u8; 6] = [0x02, 0x53, 0x44, 0x52, 0x57, 0x46]; // "SDRWF"
const MAGIC0: u8 = b'W';
const MAGIC1: u8 = b'N';
const KIND_DATA: u8 = 0x00;
const KIND_HANDSHAKE: u8 = 0x01;

/// Default 20 MHz Wi-Fi channel (`ch 3 = 2422 MHz`).
const DEFAULT_CHANNEL: u8 = 3;

#[derive(Clone, Copy)]
struct AirSlot {
    len: u16,
    data: [u8; MAX_AIR_FRAME],
}

impl AirSlot {
    const EMPTY: Self = Self {
        len: 0,
        data: [0; MAX_AIR_FRAME],
    };
}

/// Core 1 (NCM + HW AES) -> Core 0 (802.11 TX MAC).
static TX_RING: SpscChannel<AirSlot, TX_SLOTS> = SpscChannel::new();
/// Core 0 (802.11 RX MAC) -> Core 1 (HW AES + NCM).
static RX_RING: SpscChannel<AirSlot, RX_SLOTS> = SpscChannel::new();

struct Core1State {
    eth_out: [u8; NCM_ETH_MAX_SEGMENT as usize],
    local_reply: [u8; 128],
    pt_buf: [u8; MAX_IP_MTU],
}

static CORE1_STATE: ConstStaticCell<Core1State> = ConstStaticCell::new(Core1State {
    eth_out: [0u8; NCM_ETH_MAX_SEGMENT as usize],
    local_reply: [0u8; 128],
    pt_buf: [0u8; MAX_IP_MTU],
});
static CORE1_STACK: ConstStaticCell<Stack<12_288>> = ConstStaticCell::new(Stack::new());
static USB_NCM_CELL: StaticCell<UsbNcmDevice> = StaticCell::new();
static USB_NCM_EP_BUF: ConstStaticCell<[u8; USB_NCM_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_NCM_EP_OUT_BUF_LEN]);

static STAT_IP_TX: AtomicU32 = AtomicU32::new(0);
static STAT_IP_RX: AtomicU32 = AtomicU32::new(0);
static STAT_MIC_FAIL: AtomicU32 = AtomicU32::new(0);
static STAT_REPLAY_DROP: AtomicU32 = AtomicU32::new(0);
static STAT_TX_DROP: AtomicU32 = AtomicU32::new(0);
static STAT_RX_DROP: AtomicU32 = AtomicU32::new(0);
static STAT_SESS_TAG: AtomicU16 = AtomicU16::new(0);
static STAT_HANDSHAKES: AtomicU32 = AtomicU32::new(0);
static REQ_REKEY: AtomicBool = AtomicBool::new(false);

#[inline]
fn build_nonce(src_mac: &[u8; 6], session_tag: u16, seq: u32) -> [u8; 13] {
    let mut n = [0u8; 13];
    n[0..6].copy_from_slice(src_mac);
    n[6] = 0x57; // 'W' domain separator
    n[7..9].copy_from_slice(&session_tag.to_le_bytes());
    n[9..13].copy_from_slice(&seq.to_le_bytes());
    n
}

fn enqueue_handshake(
    tx_prod: &mut esp32_sdr_fw::hal::spsc::SpscProducer<'static, AirSlot, TX_SLOTS>,
    base_mac: &[u8; 6],
    dst_mac: &[u8; 6],
    msg: &[u8; HANDSHAKE_MSG_LEN],
    sc_counter: &mut u16,
) -> bool {
    let total_len = DOT11_HDR_LEN + LINK_HDR_LEN + HANDSHAKE_MSG_LEN;
    let sc = (*sc_counter & 0x0FFF) << 4;
    *sc_counter = sc_counter.wrapping_add(1);
    tx_prod.try_push_with(|slot| {
        let dst = slot.write(AirSlot::EMPTY);
        dst.len = total_len as u16;
        let buf = &mut dst.data;
        buf[0] = 0x08;
        buf[1] = 0x00;
        let dur: u16 = if (dst_mac[0] & 1) == 0 { 44 } else { 0 };
        buf[2..4].copy_from_slice(&dur.to_le_bytes());
        buf[4..10].copy_from_slice(dst_mac);
        buf[10..16].copy_from_slice(base_mac);
        buf[16..22].copy_from_slice(&NET_BSSID);
        buf[22..24].copy_from_slice(&sc.to_le_bytes());
        let lhdr = &mut buf[DOT11_HDR_LEN..DOT11_HDR_LEN + LINK_HDR_LEN];
        lhdr.fill(0);
        lhdr[0] = MAGIC0;
        lhdr[1] = MAGIC1;
        lhdr[8..10].copy_from_slice(&(HANDSHAKE_MSG_LEN as u16).to_le_bytes());
        lhdr[10] = KIND_HANDSHAKE;
        let p0 = DOT11_HDR_LEN + LINK_HDR_LEN;
        buf[p0..p0 + HANDSHAKE_MSG_LEN].copy_from_slice(msg);
        dst
    })
}

fn handle_uart_cmd(
    line: &str,
    mac: &mut WifiMac,
    rate_ctrl: &mut WifiRateController,
    uart: &mut Uart<'_, esp_hal::Blocking>,
) {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return;
    }
    if let Some(arg) = trimmed.strip_prefix("ch ") {
        if let Ok(ch) = arg.trim().parse::<u8>() {
            if mac.set_channel(ch).is_ok() {
                let _ = writeln!(uart, "[wifi-ncm] cmd: ch={ch}");
            } else {
                let _ = writeln!(uart, "[wifi-ncm] cmd: invalid ch (1..=13)");
            }
        }
    } else if let Some(arg) = trimmed.strip_prefix("rate ") {
        let mode = arg.trim();
        match mode {
            "auto" => rate_ctrl.set_fixed(None),
            "mcs7" => rate_ctrl.set_fixed(Some(WifiRate::HtMcs7)),
            "mcs5" => rate_ctrl.set_fixed(Some(WifiRate::HtMcs5)),
            "ofdm24" => rate_ctrl.set_fixed(Some(WifiRate::Ofdm24M)),
            "ofdm6" => rate_ctrl.set_fixed(Some(WifiRate::Ofdm6M)),
            _ => {
                let _ = writeln!(uart, "[wifi-ncm] cmd: unknown rate '{mode}'");
                return;
            }
        }
        let _ = writeln!(
            uart,
            "[wifi-ncm] cmd: rate={} ({})",
            mode,
            rate_ctrl.current().label()
        );
    } else if trimmed == "rekey" {
        REQ_REKEY.store(true, Ordering::Release);
        let _ = writeln!(uart, "[wifi-ncm] cmd: rekey requested");
    }
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let mut uart = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("UART0 init")
    .with_tx(peripherals.GPIO43)
    .with_rx(peripherals.GPIO44);

    init_hw_aes(peripherals.AES);

    let base_mac_slice = esp_hal::efuse::base_mac_address();
    let raw_mac = base_mac_slice.as_bytes();
    let base_mac = [
        raw_mac[0], raw_mac[1], raw_mac[2], raw_mac[3], raw_mac[4], raw_mac[5],
    ];
    let shim = EthL3Shim::from_base_mac(base_mac);

    let _ = writeln!(
        uart,
        "\r\n[wifi-ncm] booting mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} ch={DEFAULT_CHANNEL}",
        base_mac[0], base_mac[1], base_mac[2], base_mac[3], base_mac[4], base_mac[5],
    );
    let (bss_end, dma_base) = bss_dma_bounds();
    assert!(bss_end <= dma_base, ".bss overlaps 0x3FCB_0000 ceiling");
    let _ = writeln!(
        uart,
        "[WARN] RF TX enabled (--features tx): operator is responsible for complying with local RF regulations, band plans, and power limits."
    );
    warn_example_key(&mut uart);

    // Enable Wi-Fi RF PHY FIRST so hardware RNG draws true physical RF/SAR noise entropy!
    let mut mac = WifiMac::new(base_mac, DEFAULT_CHANNEL).expect("WifiMac bringup");
    let mut rate_ctrl = WifiRateController::new_auto();
    let mut init_salt = [0u8; 16];
    Rng::new().read(&mut init_salt);

    let _ = writeln!(
        uart,
        "[wifi-ncm] bare-metal 0x60033000 MAC online ch={} rate={} (zero libnet80211/libpp)",
        mac.channel(),
        rate_ctrl.current().label()
    );

    let ep_buf = USB_NCM_EP_BUF.take();
    let unstarted_ncm = UsbNcmDevice::init_unstarted(
        &USB_NCM_CELL,
        peripherals.USB_FS,
        peripherals.GPIO20,
        peripherals.GPIO19,
        ep_buf,
        &shim,
    );

    let (mut tx_prod, mut tx_cons) = TX_RING.split();
    let (mut rx_prod, mut rx_cons) = RX_RING.split();

    let c1_state = CORE1_STATE.take();
    let mut cpu = CpuControl::new(peripherals.CPU_CTRL);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let ncm = unstarted_ncm.into_device();
            ncm.set_link_speed_bps(65_000_000);
            let eth_shim = shim;
            let rng = Rng::new();
            let mut auth = SessionAuth::new(
                *b"WNHS",
                *INSECURE_EXAMPLE_AES128_KEY.as_bytes(),
                base_mac,
                init_salt,
            );
            let mut ctrl_sc = 0u16;
            let mut last_hello_ms = 0u32;
            let mut last_chal_ms = 0u32;
            let mut init_commit_ms = 0u32;
            let mut rx_ntb_skip = 0usize;
            let mut local_reply_len = 0usize;
            let mut pending_eth_len = 0usize;
            let t_boot = Instant::now();

            loop {
                let now_ms = t_boot.elapsed().as_millis() as u32;
                ncm.poll(now_ms);

                if REQ_REKEY.swap(false, Ordering::AcqRel) {
                    let mut fresh = [0u8; 16];
                    rng.read(&mut fresh);
                    auth.reset(base_mac, fresh);
                    STAT_SESS_TAG.store(0, Ordering::Relaxed);
                }

                // If we committed as initiator (`HELLO_FINISH` sent) and `HELLO_CONFIRM` has not
                // yet arrived, retry `HELLO_FINISH` every 150 ms; fall back to a fresh reset after
                // 1.5 s if the responder genuinely lost state mid-handshake.
                if auth.is_unconfirmed_initiator() {
                    if init_commit_ms == 0 {
                        init_commit_ms = now_ms.max(1);
                        last_hello_ms = now_ms.max(1);
                    } else if now_ms.wrapping_sub(init_commit_ms) >= 1_500 {
                        let mut fresh = [0u8; 16];
                        rng.read(&mut fresh);
                        auth.reset(base_mac, fresh);
                        STAT_SESS_TAG.store(0, Ordering::Relaxed);
                        init_commit_ms = 0;
                        last_hello_ms = 0;
                    } else if now_ms.wrapping_sub(last_hello_ms) >= 150
                        && tx_prod.has_space()
                        && let Some((peer_mac, fin)) = auth.pending_finish_msg(Esp32S3Pie)
                        && enqueue_handshake(&mut tx_prod, &base_mac, &peer_mac, &fin, &mut ctrl_sc)
                    {
                        last_hello_ms = now_ms.max(1);
                    }
                } else {
                    init_commit_ms = 0;
                }

                // Periodically broadcast authenticated `HELLO_REQ` until a session is established.
                if !auth.is_established()
                    && tx_prod.has_space()
                    && (last_hello_ms == 0 || now_ms.wrapping_sub(last_hello_ms) >= 150)
                {
                    let req = auth.build_hello_req(Esp32S3Pie);
                    if enqueue_handshake(&mut tx_prod, &base_mac, &[0xFF; 6], &req, &mut ctrl_sc) {
                        last_hello_ms = now_ms.max(1);
                    }
                }

                // 0b. If USB host interface is not yet up, still process RF handshakes immediately.
                if !ncm.is_link_up() {
                    while rx_cons.is_ready() {
                        let _ = rx_cons.try_consume(|slot| {
                            let len = usize::from(slot.len);
                            let body_start = DOT11_HDR_LEN + LINK_HDR_LEN;
                            if len < body_start + HANDSHAKE_MSG_LEN {
                                return;
                            }
                            let frame = &slot.data[..len];
                            let lhdr = &frame[DOT11_HDR_LEN..body_start];
                            if lhdr[0] != MAGIC0 || lhdr[1] != MAGIC1 || lhdr[10] != KIND_HANDSHAKE
                            {
                                return;
                            }
                            let mut src_mac = [0u8; 6];
                            src_mac.copy_from_slice(&frame[10..16]);
                            let prev_tag = auth.active().map_or(0, |s| s.session_tag);
                            let mut chal = [0u8; 16];
                            rng.read(&mut chal);
                            if let Some(reply) = auth.on_rx_handshake(
                                Esp32S3Pie,
                                src_mac,
                                &frame[body_start..body_start + HANDSHAKE_MSG_LEN],
                                chal,
                            ) {
                                let _ = enqueue_handshake(
                                    &mut tx_prod,
                                    &base_mac,
                                    &src_mac,
                                    &reply,
                                    &mut ctrl_sc,
                                );
                            }
                            let new_tag = auth.active().map_or(0, |s| s.session_tag);
                            if new_tag != 0 && new_tag != prev_tag {
                                STAT_SESS_TAG.store(new_tag, Ordering::Relaxed);
                                STAT_HANDSHAKES.fetch_add(1, Ordering::Relaxed);
                            }
                        });
                    }
                }

                // 1. Drain local ARP/ND replies + stashed RX frame + RX 802.11 frames -> USB NTB IN.
                if ncm.tx_ready()
                    && (local_reply_len > 0 || pending_eth_len > 0 || rx_cons.is_ready())
                {
                    let mut commit_len = 0usize;
                    if let Some((ntb_buf, max_sz, seq)) = ncm.tx_ntb_mut()
                        && let Some(mut builder) = Ntb16Builder::new(ntb_buf, max_sz, seq)
                    {
                        if local_reply_len > 0
                            && builder.try_push(&c1_state.local_reply[..local_reply_len])
                        {
                            local_reply_len = 0;
                        }
                        if pending_eth_len > 0
                            && builder.try_push(&c1_state.eth_out[..pending_eth_len])
                        {
                            STAT_IP_RX.fetch_add(1, Ordering::Relaxed);
                            pending_eth_len = 0;
                        }
                        while pending_eth_len == 0 && rx_cons.is_ready() {
                            let mut push_ok = true;
                            let consumed = rx_cons.try_consume(|slot| {
                                let len = usize::from(slot.len);
                                if len < DOT11_HDR_LEN + LINK_HDR_LEN + CRYPT_MIC_LEN {
                                    return;
                                }
                                let frame = &slot.data[..len];
                                let mut src_mac = [0u8; 6];
                                src_mac.copy_from_slice(&frame[10..16]);
                                let lhdr = &frame[DOT11_HDR_LEN..DOT11_HDR_LEN + LINK_HDR_LEN];
                                if lhdr[0] != MAGIC0 || lhdr[1] != MAGIC1 {
                                    return;
                                }
                                let kind = lhdr[10];
                                let payload_len =
                                    usize::from(u16::from_le_bytes([lhdr[8], lhdr[9]]));
                                let body_start = DOT11_HDR_LEN + LINK_HDR_LEN;

                                if kind == KIND_HANDSHAKE {
                                    if payload_len != HANDSHAKE_MSG_LEN
                                        || body_start + HANDSHAKE_MSG_LEN > len
                                    {
                                        return;
                                    }
                                    let prev_tag = auth.active().map_or(0, |s| s.session_tag);
                                    let mut chal = [0u8; 16];
                                    rng.read(&mut chal);
                                    if let Some(reply) = auth.on_rx_handshake(
                                        Esp32S3Pie,
                                        src_mac,
                                        &frame[body_start..body_start + HANDSHAKE_MSG_LEN],
                                        chal,
                                    ) {
                                        let _ = enqueue_handshake(
                                            &mut tx_prod,
                                            &base_mac,
                                            &src_mac,
                                            &reply,
                                            &mut ctrl_sc,
                                        );
                                    }
                                    let new_tag = auth.active().map_or(0, |s| s.session_tag);
                                    if new_tag != 0 && new_tag != prev_tag {
                                        STAT_SESS_TAG.store(new_tag, Ordering::Relaxed);
                                        STAT_HANDSHAKES.fetch_add(1, Ordering::Relaxed);
                                    }
                                    return;
                                }
                                if kind != KIND_DATA {
                                    return;
                                }
                                let tag = u16::from_le_bytes([lhdr[2], lhdr[3]]);
                                let pseq = u32::from_le_bytes([lhdr[4], lhdr[5], lhdr[6], lhdr[7]]);
                                let ip_len = payload_len;
                                if ip_len == 0 || ip_len > MAX_IP_MTU {
                                    return;
                                }
                                let ct_end = body_start + ip_len;
                                let mic_end = ct_end + CRYPT_MIC_LEN;
                                if mic_end > len {
                                    return;
                                }
                                let Some(skey) = auth.check_rx_data(&src_mac, tag, pseq).copied()
                                else {
                                    if !auth.is_established()
                                        && now_ms.wrapping_sub(last_hello_ms) >= 50
                                    {
                                        let req = auth.build_hello_req(Esp32S3Pie);
                                        if enqueue_handshake(
                                            &mut tx_prod,
                                            &base_mac,
                                            &src_mac,
                                            &req,
                                            &mut ctrl_sc,
                                        ) {
                                            last_hello_ms = now_ms.max(1);
                                        }
                                    } else if let Some(chal) =
                                        auth.pending_challenge_for(Esp32S3Pie, &src_mac)
                                        && now_ms.wrapping_sub(last_chal_ms) >= 50
                                    {
                                        if enqueue_handshake(
                                            &mut tx_prod,
                                            &base_mac,
                                            &src_mac,
                                            &chal,
                                            &mut ctrl_sc,
                                        ) {
                                            last_chal_ms = now_ms.max(1);
                                        }
                                    } else {
                                        STAT_REPLAY_DROP.fetch_add(1, Ordering::Relaxed);
                                    }
                                    return;
                                };

                                c1_state.pt_buf[..ip_len]
                                    .copy_from_slice(&frame[body_start..ct_end]);
                                let mut mic = [0u8; CRYPT_MIC_LEN];
                                mic.copy_from_slice(&frame[ct_end..mic_end]);
                                let nonce = build_nonce(&src_mac, tag, pseq);
                                if !ccm_decrypt_in_place_with(
                                    Esp32S3Pie,
                                    &skey,
                                    &nonce,
                                    lhdr,
                                    &mut c1_state.pt_buf[..ip_len],
                                    &mic,
                                ) {
                                    STAT_MIC_FAIL.fetch_add(1, Ordering::Relaxed);
                                    return;
                                }
                                auth.commit_rx_seq(pseq);

                                if let Some(eth_len) = eth_shim
                                    .wrap_rx_ip(&c1_state.pt_buf[..ip_len], &mut c1_state.eth_out)
                                    && eth_len >= ETH_HDR_LEN
                                {
                                    if builder.try_push(&c1_state.eth_out[..eth_len]) {
                                        STAT_IP_RX.fetch_add(1, Ordering::Relaxed);
                                    } else {
                                        // NTB-16 full: keep frame in `c1_state.eth_out` for next NTB (zero drops!).
                                        pending_eth_len = eth_len;
                                        push_ok = false;
                                    }
                                }
                            });
                            if !consumed || !push_ok {
                                break;
                            }
                        }
                        commit_len = builder.finish();
                    }
                    if commit_len > 0 {
                        ncm.commit_tx_ntb(commit_len);
                    }
                }
                ncm.poll(now_ms);

                // 2. Drain USB NTB OUT -> ARP/ND shim or HW AES-128-CCM -> Core 0 802.11 TX ring.
                if local_reply_len == 0 && tx_prod.has_space() {
                    let mut release = false;
                    if let Some(raw_ntb) = ncm.rx_ntb() {
                        if let Some(mut dec) = Ntb16Decoder::new(raw_ntb) {
                            let mut idx = 0usize;
                            let mut paused = false;
                            while let Some(eth) = dec.next_datagram() {
                                if idx < rx_ntb_skip {
                                    idx += 1;
                                    continue;
                                }
                                idx += 1;
                                match eth_shim.handle_tx_eth(eth, &mut c1_state.local_reply) {
                                    EthL3Action::ForwardIp(ip) if ip.len() <= MAX_IP_MTU => {
                                        if !auth.is_established() {
                                            continue;
                                        }
                                        if !tx_prod.has_space() {
                                            rx_ntb_skip = idx - 1;
                                            paused = true;
                                            break;
                                        }
                                        let Some((dst_mac, skey, stag, seq)) = auth.next_tx_seq()
                                        else {
                                            let mut fresh = [0u8; 16];
                                            rng.read(&mut fresh);
                                            auth.reset(base_mac, fresh);
                                            STAT_SESS_TAG.store(0, Ordering::Relaxed);
                                            continue;
                                        };
                                        let ip_len = ip.len();
                                        let mut lhdr = [0u8; LINK_HDR_LEN];
                                        lhdr[0] = MAGIC0;
                                        lhdr[1] = MAGIC1;
                                        lhdr[2..4].copy_from_slice(&stag.to_le_bytes());
                                        lhdr[4..8].copy_from_slice(&seq.to_le_bytes());
                                        lhdr[8..10].copy_from_slice(&(ip_len as u16).to_le_bytes());
                                        lhdr[10] = KIND_DATA;

                                        c1_state.pt_buf[..ip_len].copy_from_slice(ip);
                                        let nonce = build_nonce(&base_mac, stag, seq);
                                        if let Some(mic) = ccm_encrypt_in_place_with(
                                            Esp32S3Pie,
                                            &skey,
                                            &nonce,
                                            &lhdr,
                                            &mut c1_state.pt_buf[..ip_len],
                                        ) {
                                            let total_len = DOT11_HDR_LEN
                                                + LINK_HDR_LEN
                                                + ip_len
                                                + CRYPT_MIC_LEN;
                                            let pushed = tx_prod.try_push_with(|slot| {
                                                let dst = slot.write(AirSlot::EMPTY);
                                                dst.len = total_len as u16;
                                                let buf = &mut dst.data;
                                                // 24-byte IEEE 802.11 Data header (`FC=0x0008`, Duration=44us for unicast ACK).
                                                buf[0] = 0x08;
                                                buf[1] = 0x00;
                                                let dur: u16 =
                                                    if (dst_mac[0] & 1) == 0 { 44 } else { 0 };
                                                buf[2..4].copy_from_slice(&dur.to_le_bytes());
                                                buf[4..10].copy_from_slice(&dst_mac);
                                                buf[10..16].copy_from_slice(&base_mac);
                                                buf[16..22].copy_from_slice(&NET_BSSID);
                                                let sc = ((seq as u16) & 0x0FFF) << 4;
                                                buf[22..24].copy_from_slice(&sc.to_le_bytes());
                                                buf[DOT11_HDR_LEN..DOT11_HDR_LEN + LINK_HDR_LEN]
                                                    .copy_from_slice(&lhdr);
                                                let ct = DOT11_HDR_LEN + LINK_HDR_LEN;
                                                buf[ct..ct + ip_len]
                                                    .copy_from_slice(&c1_state.pt_buf[..ip_len]);
                                                buf[ct + ip_len..total_len].copy_from_slice(&mic);
                                                dst
                                            });
                                            if pushed {
                                                STAT_IP_TX.fetch_add(1, Ordering::Relaxed);
                                            } else {
                                                STAT_TX_DROP.fetch_add(1, Ordering::Relaxed);
                                            }
                                        }
                                    }
                                    EthL3Action::LocalReply(n) if n > 0 => {
                                        local_reply_len = n;
                                        rx_ntb_skip = idx;
                                        paused = true;
                                        break;
                                    }
                                    _ => {}
                                }
                            }
                            if !paused {
                                rx_ntb_skip = 0;
                                release = true;
                            }
                        } else {
                            rx_ntb_skip = 0;
                            release = true;
                        }
                    }
                    if release {
                        ncm.release_rx_ntb();
                    }
                }
            }
        })
        .expect("start_app_core");

    let _ = writeln!(
        uart,
        "[wifi-ncm] Core 1 CDC-NCM + HW AES-128-CCM + CMAC session auth running"
    );

    let mut cmd_buf = [0u8; 48];
    let mut cmd_len = 0usize;
    let mut last_log = Instant::now();
    loop {
        // 0. Non-blocking UART0 command check (`ch <1..13>`, `rate <auto|mcs7|mcs5|ofdm24|ofdm6>`, `rekey`).
        if uart.read_ready() {
            let mut tmp = [0u8; 16];
            if let Ok(n) = uart.read_buffered(&mut tmp) {
                for &b in &tmp[..n] {
                    if b == b'\n' || b == b'\r' {
                        if cmd_len > 0 {
                            if let Ok(s) = core::str::from_utf8(&cmd_buf[..cmd_len]) {
                                handle_uart_cmd(s, &mut mac, &mut rate_ctrl, &mut uart);
                            }
                            cmd_len = 0;
                        }
                    } else if cmd_len < cmd_buf.len() {
                        cmd_buf[cmd_len] = b;
                        cmd_len += 1;
                    }
                }
            }
        }

        // 1. Drain all received hardware 802.11 frames matching our private `NET_BSSID`.
        let _ = mac.poll_rx(|_meta, mpdu| {
            if mpdu.len() < DOT11_HDR_LEN + LINK_HDR_LEN + CRYPT_MIC_LEN
                || mpdu.len() > MAX_AIR_FRAME
            {
                return;
            }
            if mpdu[0] != 0x08 || mpdu[16..22] != NET_BSSID || mpdu[10..16] == base_mac {
                return;
            }
            if !rx_prod.try_push_with(|slot| {
                let dst = slot.write(AirSlot::EMPTY);
                dst.len = mpdu.len() as u16;
                dst.data[..mpdu.len()].copy_from_slice(mpdu);
                dst
            }) {
                STAT_RX_DROP.fetch_add(1, Ordering::Relaxed);
            }
        });

        // 2. Transmit queued encrypted & handshake frames from Core 1 via hardware 802.11g/n MAC.
        for _ in 0..8 {
            if !tx_cons.is_ready() {
                break;
            }
            let _ = tx_cons.try_consume(|slot| {
                let len = usize::from(slot.len);
                let frame = &slot.data[..len];
                let is_unicast = len > 4 && (frame[4] & 1) == 0;
                let tx_rate = if is_unicast {
                    rate_ctrl.current()
                } else {
                    WifiRate::Ofdm6M
                };
                let ok = mac.tx_frame(frame, tx_rate);
                if is_unicast {
                    rate_ctrl.record_tx(ok, mac.last_tx_attempts);
                }
            });
        }

        if last_log.elapsed() >= Duration::from_secs(5) {
            // Keep telemetry strictly < 128 B so it fits in UART0's HW TX FIFO with zero CPU stall.
            let _ = writeln!(
                uart,
                "[wn] c={} {} s={:04x}/{} tx={}/{}/{} rx={}/{} {}d ip={}/{} d={}/{} r={} m={}",
                mac.channel(),
                rate_ctrl.current().label(),
                STAT_SESS_TAG.load(Ordering::Relaxed),
                STAT_HANDSHAKES.load(Ordering::Relaxed),
                mac.tx_ok,
                mac.tx_err,
                mac.tx_retries,
                mac.rx_ok,
                mac.rx_bad_fcs,
                mac.last_rssi,
                STAT_IP_TX.load(Ordering::Relaxed),
                STAT_IP_RX.load(Ordering::Relaxed),
                STAT_TX_DROP.load(Ordering::Relaxed),
                STAT_RX_DROP.load(Ordering::Relaxed),
                STAT_REPLAY_DROP.load(Ordering::Relaxed),
                STAT_MIC_FAIL.load(Ordering::Relaxed),
            );
            last_log = Instant::now();
        }
    }
}
