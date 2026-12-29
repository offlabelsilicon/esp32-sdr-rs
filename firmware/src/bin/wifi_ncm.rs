//! Driverless USB-OTG CDC-NCM 1.0 Ethernet NIC backed by ESP32-S3's bare-metal hardware
//! Wi-Fi MAC (`0x6003_3000` / `0x6003_42F8`) + bare-metal HW `AES-128-CCM`.
//!
//! Zero `libnet80211`, zero `libpp`, zero `esp-wifi`, and zero `unsafe` in this binary:
//! - **Core 0 (`WifiMac`):** Drives ESP32-S3's hardware 802.11g/n MAC directly (`MCS7 65 Mbps`
//!   / `54 Mbps`), transmitting full `1,280 B` encrypted IP packets in **one single 802.11
//!   frame** (~`220 us` airtime, zero SAR fragmentation!) and draining hardware-FCS-verified
//!   RX DMA descriptors directly into lock-free SPSC rings.
//! - **Core 1 (`UsbNcmDevice` + `EthL3Shim` + HW `AES-128-CCM`):** Presents a standard
//!   driverless OS Ethernet NIC (`cdc_ncm`) over native USB-OTG (`GPIO19`/`GPIO20`), wraps
//!   IPv4/IPv6 with hardware `AES-128-CCM` (RFC 3610 8 B MIC + per-peer monotonic `(epoch, seq)`
//!   anti-replay), and aggregates multi-datagram NTB-16 frames for wire-speed USB Bulk I/O.

#![no_std]
#![no_main]
#![deny(unsafe_code)]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, Ordering};

use esp_hal::clock::CpuClock;
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp32_sdr_fw::hal::esp32s3::usb_ncm::{USB_NCM_EP_OUT_BUF_LEN, UsbNcmDevice};
use esp32_sdr_fw::hal::esp32s3::wifi_mac::{WifiMac, WifiRate};
use esp32_sdr_fw::hal::pie::{Esp32S3Pie, init_hw_aes};
use esp32_sdr_fw::hal::spsc::SpscChannel;
use sdr_bridge::ncm::{
    ETH_HDR_LEN, EthL3Action, EthL3Shim, NCM_ETH_MAX_SEGMENT, Ntb16Builder, Ntb16Decoder,
};
use sdr_link::crypto::{ccm_decrypt_in_place_with, ccm_encrypt_in_place_with};
use static_cell::{ConstStaticCell, StaticCell};

/// Test-only AES-128 PSK (override with a unique key in production deployments).
const INSECURE_EXAMPLE_AES128_KEY: [u8; 16] = *b"esp32-sdr-wifi7!";

/// Maximum IPv4/IPv6 packet carried in a single 802.11 frame (matches CDC-NCM `1280 B` MTU, zero SAR!).
const MAX_IP_MTU: usize = 1_280;
const DOT11_HDR_LEN: usize = 24;
const LINK_HDR_LEN: usize = 14;
const CRYPT_MIC_LEN: usize = 8;
const MAX_AIR_FRAME: usize = DOT11_HDR_LEN + LINK_HDR_LEN + MAX_IP_MTU + CRYPT_MIC_LEN;
const AIR_SLOTS: usize = 16;

/// Private locally-administered BSSID (`Addr3`) identifying `wifi_ncm` frames on air.
const NET_BSSID: [u8; 6] = [0x02, 0x53, 0x44, 0x52, 0x57, 0x46]; // "SDRWF"
const MAGIC0: u8 = b'W';
const MAGIC1: u8 = b'N';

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
static TX_RING: SpscChannel<AirSlot, AIR_SLOTS> = SpscChannel::new();
/// Core 0 (802.11 RX MAC) -> Core 1 (HW AES + NCM).
static RX_RING: SpscChannel<AirSlot, AIR_SLOTS> = SpscChannel::new();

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

#[inline]
fn build_nonce(src_mac: &[u8; 6], epoch: u16, seq: u32) -> [u8; 13] {
    let mut n = [0u8; 13];
    n[0..6].copy_from_slice(src_mac);
    n[6] = 0x57; // 'W' domain separator
    n[7..9].copy_from_slice(&epoch.to_le_bytes());
    n[9..13].copy_from_slice(&seq.to_le_bytes());
    n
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
    .with_tx(peripherals.GPIO43);

    init_hw_aes(peripherals.AES);

    let base_mac_slice = esp_hal::efuse::base_mac_address();
    let raw_mac = base_mac_slice.as_bytes();
    let base_mac = [
        raw_mac[0], raw_mac[1], raw_mac[2], raw_mac[3], raw_mac[4], raw_mac[5],
    ];
    let shim = EthL3Shim::from_base_mac(base_mac);
    let boot_epoch = ((esp_hal::rng::Rng::new().random() & 0xFFFF) as u16).max(1);

    let _ = writeln!(
        uart,
        "\r\n[wifi-ncm] booting mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} ch={DEFAULT_CHANNEL} epoch={boot_epoch}",
        base_mac[0], base_mac[1], base_mac[2], base_mac[3], base_mac[4], base_mac[5],
    );

    let mut mac = WifiMac::new(base_mac, DEFAULT_CHANNEL).expect("WifiMac bringup");
    let tx_rate = WifiRate::HtMcs7;
    let _ = writeln!(
        uart,
        "[wifi-ncm] bare-metal 0x60033000 MAC online ch={} rate={} (zero libnet80211/libpp)",
        mac.channel(),
        tx_rate.label()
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
            let mut tx_seq = 1u32;
            let mut peer_mac: Option<[u8; 6]> = None;
            let mut peer_epoch = 0u16;
            let mut peer_seq = 0u32;
            let mut retired_epochs = [0u16; 8];
            let mut retired_idx = 0usize;
            let mut rx_ntb_skip = 0usize;
            let mut local_reply_len = 0usize;
            let mut pending_eth_len = 0usize;
            let t_boot = Instant::now();

            loop {
                let now_ms = t_boot.elapsed().as_millis() as u32;
                ncm.poll(now_ms);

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
                                let epoch = u16::from_le_bytes([lhdr[2], lhdr[3]]);
                                let pseq = u32::from_le_bytes([lhdr[4], lhdr[5], lhdr[6], lhdr[7]]);
                                let ip_len = usize::from(u16::from_le_bytes([lhdr[8], lhdr[9]]));
                                if ip_len == 0 || ip_len > MAX_IP_MTU {
                                    return;
                                }
                                let ct_start = DOT11_HDR_LEN + LINK_HDR_LEN;
                                let ct_end = ct_start + ip_len;
                                let mic_end = ct_end + CRYPT_MIC_LEN;
                                if mic_end > len {
                                    return;
                                }
                                // Replay and epoch-rollback check per peer:
                                // - Reject zero epoch/seq or non-increasing seq within the active epoch.
                                // - Reject any previously retired epoch or mid-stream epoch switch (`pseq > 8`)
                                //   so recorded frames from an old boot cannot reset the replay watermark,
                                //   while still allowing a genuinely rebooted peer (`pseq <= 8`) to re-sync.
                                if epoch == 0 || pseq == 0 {
                                    STAT_REPLAY_DROP.fetch_add(1, Ordering::Relaxed);
                                    return;
                                }
                                let epoch_changed =
                                    peer_mac == Some(src_mac) && epoch != peer_epoch;
                                if peer_mac == Some(src_mac) {
                                    if !epoch_changed && pseq <= peer_seq {
                                        STAT_REPLAY_DROP.fetch_add(1, Ordering::Relaxed);
                                        return;
                                    }
                                    if epoch_changed
                                        && (retired_epochs.contains(&epoch) || pseq > 8)
                                    {
                                        STAT_REPLAY_DROP.fetch_add(1, Ordering::Relaxed);
                                        return;
                                    }
                                }
                                c1_state.pt_buf[..ip_len].copy_from_slice(&frame[ct_start..ct_end]);
                                let mut mic = [0u8; CRYPT_MIC_LEN];
                                mic.copy_from_slice(&frame[ct_end..mic_end]);
                                let nonce = build_nonce(&src_mac, epoch, pseq);
                                if !ccm_decrypt_in_place_with(
                                    Esp32S3Pie,
                                    &INSECURE_EXAMPLE_AES128_KEY,
                                    &nonce,
                                    lhdr,
                                    &mut c1_state.pt_buf[..ip_len],
                                    &mic,
                                ) {
                                    STAT_MIC_FAIL.fetch_add(1, Ordering::Relaxed);
                                    return;
                                }
                                if epoch_changed && peer_epoch != 0 {
                                    retired_epochs[retired_idx] = peer_epoch;
                                    retired_idx = (retired_idx + 1) % retired_epochs.len();
                                } else if peer_mac != Some(src_mac) {
                                    retired_epochs = [0; 8];
                                    retired_idx = 0;
                                }
                                peer_mac = Some(src_mac);
                                peer_epoch = epoch;
                                peer_seq = pseq;

                                if let Some(eth_len) = eth_shim
                                    .wrap_rx_ip(&c1_state.pt_buf[..ip_len], &mut c1_state.eth_out)
                                    && eth_len >= ETH_HDR_LEN
                                {
                                    if builder.try_push(&c1_state.eth_out[..eth_len]) {
                                        STAT_IP_RX.fetch_add(1, Ordering::Relaxed);
                                    } else {
                                        // NTB-16 full: keep frame in `c1_state.eth_out` for the next NTB (zero drops!).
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

                // 2. Drain USB CDC-NCM OUT NTB -> ARP/ND shim or HW AES-128-CCM -> Core 0 802.11 TX ring.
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
                                        if !tx_prod.has_space() {
                                            rx_ntb_skip = idx - 1;
                                            paused = true;
                                            break;
                                        }
                                        let ip_len = ip.len();
                                        let seq = tx_seq;
                                        tx_seq = tx_seq.wrapping_add(1).max(1);
                                        let dst_mac = peer_mac.unwrap_or([0xFF; 6]);
                                        let mut lhdr = [0u8; LINK_HDR_LEN];
                                        lhdr[0] = MAGIC0;
                                        lhdr[1] = MAGIC1;
                                        lhdr[2..4].copy_from_slice(&boot_epoch.to_le_bytes());
                                        lhdr[4..8].copy_from_slice(&seq.to_le_bytes());
                                        lhdr[8..10].copy_from_slice(&(ip_len as u16).to_le_bytes());

                                        c1_state.pt_buf[..ip_len].copy_from_slice(ip);
                                        let nonce = build_nonce(&base_mac, boot_epoch, seq);
                                        if let Some(mic) = ccm_encrypt_in_place_with(
                                            Esp32S3Pie,
                                            &INSECURE_EXAMPLE_AES128_KEY,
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

    let _ = writeln!(uart, "[wifi-ncm] Core 1 CDC-NCM + HW AES-128-CCM running");

    let mut last_log = Instant::now();
    loop {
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

        // 2. Transmit queued encrypted frames from Core 1 via hardware 802.11n MCS7 (`65 Mbps`!).
        for _ in 0..8 {
            if !tx_cons.is_ready() {
                break;
            }
            let _ = tx_cons.try_consume(|slot| {
                let len = usize::from(slot.len);
                let _ = mac.tx_frame(&slot.data[..len], tx_rate);
            });
        }

        if last_log.elapsed() >= Duration::from_secs(5) {
            let _ = writeln!(
                uart,
                "[wifi-ncm] ch={} rate={} tx={}/{} rx={}/{} rssi={}dBm ip=({},{}) drop=({},{}) replay={} mic={}",
                mac.channel(),
                tx_rate.label(),
                mac.tx_ok,
                mac.tx_err,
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
