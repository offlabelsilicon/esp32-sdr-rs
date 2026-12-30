//! Bare-metal ESP32-S3 hardware Wi-Fi MAC (`0x6003_3000` / `0x6003_42F8`) driver,
//! reverse-engineered from ESP32-S3 `libpp.a` register analysis (`hal_mac.o`, `hal_mac_tx.o`, `hal_coex.o`).
//!
//! Drives the ESP32-S3 802.11b/g/n MAC DMA engine directly via MMIO with **zero**
//! `libnet80211`, **zero** `libpp`, and **zero** `esp-wifi` stack:
//! - Hardware RX DMA descriptor ring (`0x6003_3088` base, `0x6003_3C64[31:20] = 0x3FC` upper
//!   DRAM prefix, `0x6003_3084` enable/reload) with hardware IEEE CRC-32 verification and
//!   per-frame RSSI / rate metadata (`48 B` hardware `rx_ctrl` header).
//! - Hardware TX DMA slots (`PLCP0` at `0x6003_3D08 - 8*s`, `PLCP1`/`HT-SIG`/`PLCP2` at
//!   `0x6003_42F8 - 76*s`, completion status at `0x6003_3CA8[23:16]`, W1C at `0x6003_3CA4`)
//!   supporting 802.11b CCK, 802.11g OFDM (`6..54 Mbps`), and 802.11n HT (`MCS0..MCS7`,
//!   `6.5..65 Mbps` / `72.2 Mbps` SGI) with hardware FCS generation.
//! - Uses `esp-phy` once at boot for analog front-end calibration and `RFChannelSel` for
//!   20 MHz channel tuning (`ch 1..=13`).

#![allow(unsafe_code)]

use core::ptr::{addr_of_mut, read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, Ordering, fence};

use esp_hal::time::{Duration, Instant};

const MAC_BASE: usize = 0x6003_3000;
const COEX_BASE: usize = 0x6003_5000;

/// Hardware `wifi_pkt_rx_ctrl_t` prefix written by ESP32-S3 MAC DMA ahead of each 802.11 MPDU.
pub const WIFI_RX_CTRL_LEN: usize = 48;
/// Maximum raw 802.11 MPDU bytes (excluding 4-byte FCS) accepted by TX/RX rings.
pub const WIFI_MAX_MPDU: usize = 1_560;
const RX_BUF_SIZE: usize = WIFI_RX_CTRL_LEN + WIFI_MAX_MPDU + 16; // 1624 B (<= 4092 B 12-bit DMA limit)
const TX_BUF_SIZE: usize = WIFI_MAX_MPDU + 16;
const N_RX_DESC: usize = 20;
/// Settle wait after clearing `RTC_DIG_PWC` Wi-Fi power-down (`bit 17`) before un-isolating clocks.
const RTC_POWER_DOMAIN_SETTLE_US: u64 = 20;
/// Upper bound waiting for MAC clock domain wake-up ACK (`0x6003_3D14` bit 0 after setting bit 1).
const MAC_CLK_WAKE_TIMEOUT_MS: u64 = 20;
/// Per-attempt hardware TX slot poll ceiling (`1,560 B` @ `6 Mbps` OFDM is `~2.1 ms` + CCA/SIFS+ACK margin).
const TX_SLOT_POLL_TIMEOUT_MS: u64 = 6;

static TAKEN: AtomicBool = AtomicBool::new(false);

// SAFETY: `RFChannelSel` is exported by Espressif's linked `libphy.a` (`phy_hw_freq.o`)
// and called only while the Wi-Fi PHY is powered on via `esp_phy::enable_phy_with_wifi_rx()`.
unsafe extern "C" {
    /// `libphy.a` (`phy_hw_freq.o`) channel tuning helper (`chan: 1..=13`, `cbw40: 0` for 20 MHz).
    fn RFChannelSel(chan: i8, cbw40: i8);
}

/// Errors returned by [`WifiMac::new`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WifiMacError {
    /// Another `WifiMac` instance already owns the hardware MAC and DMA rings.
    AlreadyInitialized,
    /// Channel outside `1..=13`.
    InvalidChannel,
}

/// Hardware 802.11 PHY transmit rate for [`WifiMac::tx_frame`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WifiRate {
    /// 802.11g OFDM `6 Mbps` (BPSK 1/2).
    Ofdm6M,
    /// 802.11g OFDM `12 Mbps` (QPSK 1/2).
    Ofdm12M,
    /// 802.11g OFDM `24 Mbps` (16-QAM 1/2).
    Ofdm24M,
    /// 802.11g OFDM `36 Mbps` (16-QAM 3/4).
    Ofdm36M,
    /// 802.11g OFDM `48 Mbps` (64-QAM 2/3).
    Ofdm48M,
    /// 802.11g OFDM `54 Mbps` (64-QAM 3/4).
    Ofdm54M,
    /// 802.11n HT20 `MCS0` (`6.5 Mbps`).
    HtMcs0,
    /// 802.11n HT20 `MCS3` (`26.0 Mbps`).
    HtMcs3,
    /// 802.11n HT20 `MCS5` (`52.0 Mbps`).
    HtMcs5,
    /// 802.11n HT20 `MCS7` (`65.0 Mbps`, long GI).
    HtMcs7,
    /// 802.11n HT20 `MCS7` Short GI (`72.2 Mbps`).
    HtMcs7Sgi,
}

impl WifiRate {
    /// Hardware `PLCP1[16:12]` rate code, `sig_mode` (`true` = 802.11n HT), `sgi`, and `PLCP2[13:6]` L-SIG rate.
    #[must_use]
    const fn hw_fields(self) -> (u8, bool, bool, u8) {
        match self {
            Self::Ofdm6M => (0x0B, false, false, 0x0B),
            Self::Ofdm12M => (0x0A, false, false, 0x0A),
            Self::Ofdm24M => (0x09, false, false, 0x09),
            Self::Ofdm36M => (0x0D, false, false, 0x0B),
            Self::Ofdm48M => (0x08, false, false, 0x0B),
            Self::Ofdm54M => (0x0C, false, false, 0x0B),
            Self::HtMcs0 => (0x10, true, false, 0x0B),
            Self::HtMcs3 => (0x13, true, false, 0x09),
            Self::HtMcs5 => (0x15, true, false, 0x09),
            Self::HtMcs7 => (0x17, true, false, 0x09),
            Self::HtMcs7Sgi => (0x17, true, true, 0x09),
        }
    }

    /// Human-readable label for telemetry.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Ofdm6M => "6M",
            Self::Ofdm12M => "12M",
            Self::Ofdm24M => "24M",
            Self::Ofdm36M => "36M",
            Self::Ofdm48M => "48M",
            Self::Ofdm54M => "54M",
            Self::HtMcs0 => "MCS0(6.5M)",
            Self::HtMcs3 => "MCS3(26M)",
            Self::HtMcs5 => "MCS5(52M)",
            Self::HtMcs7 => "MCS7(65M)",
            Self::HtMcs7Sgi => "MCS7-SGI(72.2M)",
        }
    }
}

/// Hardware DMA linked-list descriptor (`12 bytes`, matches ESP32-S3 MAC DMA layout).
#[repr(C, align(4))]
struct DmaDesc {
    /// `[11:0] = size`, `[23:12] = length`, `[29] = sub_sof`, `[30] = eof`, `[31] = owner (1=HW)`.
    header: u32,
    buf: u32,
    next: u32,
}

impl DmaDesc {
    const ZERO: Self = Self {
        header: 0,
        buf: 0,
        next: 0,
    };
}

#[repr(C, align(4))]
struct AlignedBuf<const N: usize>([u8; N]);

static mut RX_DESCS: [DmaDesc; N_RX_DESC] = [const { DmaDesc::ZERO }; N_RX_DESC];
static mut RX_BUFS: [AlignedBuf<RX_BUF_SIZE>; N_RX_DESC] =
    [const { AlignedBuf([0u8; RX_BUF_SIZE]) }; N_RX_DESC];
static mut TX_DESC: DmaDesc = DmaDesc::ZERO;
static mut TX_BUF: AlignedBuf<TX_BUF_SIZE> = AlignedBuf([0u8; TX_BUF_SIZE]);

#[inline]
fn rd(addr: usize) -> u32 {
    // SAFETY: Caller passes a valid 32-bit-aligned ESP32-S3 Wi-Fi MAC / Coex / SYSCON / RTC MMIO address.
    unsafe { read_volatile(addr as *const u32) }
}

#[inline]
fn wr(addr: usize, val: u32) {
    // SAFETY: Caller passes a valid 32-bit-aligned ESP32-S3 Wi-Fi MAC / Coex / SYSCON / RTC MMIO address.
    unsafe { write_volatile(addr as *mut u32, val) }
}

#[inline]
fn mrd(off: usize) -> u32 {
    rd(MAC_BASE + off)
}

#[inline]
fn mwr(off: usize, val: u32) {
    wr(MAC_BASE + off, val);
}

/// Metadata parsed from ESP32-S3's 48-byte hardware `wifi_pkt_rx_ctrl_t`.
#[derive(Debug, Clone, Copy)]
pub struct RxFrameMeta {
    /// Received signal strength in dBm.
    pub rssi: i8,
    /// PHY mode (`0 = 11b/g`, `1 = 11n HT`).
    pub sig_mode: u8,
    /// Rate / MCS code reported by baseband.
    pub rate: u8,
}

/// Dynamic 802.11 rate controller stepping across `Ofdm6M -> Ofdm24M -> HtMcs5 -> HtMcs7`
/// based on hardware SIFS+ACK retry feedback.
#[derive(Debug, Clone, Copy)]
pub struct WifiRateController {
    tier: usize,
    fixed: Option<WifiRate>,
    clean_streak: u8,
    high_retry_streak: u8,
}

impl WifiRateController {
    const LADDER: [WifiRate; 4] = [
        WifiRate::Ofdm6M,
        WifiRate::Ofdm24M,
        WifiRate::HtMcs5,
        WifiRate::HtMcs7,
    ];

    /// Creates an auto-adapting rate controller starting at `HtMcs7 (65 Mbps)`.
    #[must_use]
    pub const fn new_auto() -> Self {
        Self {
            tier: 3,
            fixed: None,
            clean_streak: 0,
            high_retry_streak: 0,
        }
    }

    /// Locks to a specific [`WifiRate`], or restores automatic adaptation when `None`.
    pub fn set_fixed(&mut self, rate: Option<WifiRate>) {
        self.fixed = rate;
        if let Some(r) = rate
            && let Some(idx) = Self::LADDER.iter().position(|&x| x == r)
        {
            self.tier = idx;
        }
        self.clean_streak = 0;
        self.high_retry_streak = 0;
    }

    /// Returns the active [`WifiRate`] for the next unicast transmission.
    #[must_use]
    pub const fn current(&self) -> WifiRate {
        if let Some(r) = self.fixed {
            r
        } else {
            Self::LADDER[self.tier]
        }
    }

    /// Updates rate tier from a completed unicast TX `(ok, attempts_used)`.
    pub fn record_tx(&mut self, ok: bool, attempts: u8) {
        if self.fixed.is_some() {
            return;
        }
        if !ok {
            self.tier = self.tier.saturating_sub(1);
            self.clean_streak = 0;
            self.high_retry_streak = 0;
            return;
        }
        if attempts >= 3 {
            self.clean_streak = 0;
            self.high_retry_streak = self.high_retry_streak.saturating_add(1);
            if self.high_retry_streak >= 3 {
                self.tier = self.tier.saturating_sub(1);
                self.high_retry_streak = 0;
            }
        } else if attempts == 1 {
            self.high_retry_streak = 0;
            self.clean_streak = self.clean_streak.saturating_add(1);
            if self.clean_streak >= 32 {
                if self.tier + 1 < Self::LADDER.len() {
                    self.tier += 1;
                }
                self.clean_streak = 0;
            }
        } else {
            self.clean_streak = 0;
            self.high_retry_streak = 0;
        }
    }
}

/// Bare-metal ESP32-S3 hardware Wi-Fi MAC controller (`0x6003_3000`).
pub struct WifiMac {
    rx_idx: usize,
    channel: u8,
    /// Total frames transmitted by hardware MAC.
    pub tx_ok: u32,
    /// Total TX slot timeouts/errors.
    pub tx_err: u32,
    /// Total hardware MAC retransmission attempts across unicast frames.
    pub tx_retries: u32,
    /// Number of attempts used by the most recent [`Self::tx_frame`] call (`1..=4`).
    pub last_tx_attempts: u8,
    /// Total hardware-FCS-valid frames delivered to caller.
    pub rx_ok: u32,
    /// Total frames discarded due to bad FCS (`rx_state != 0`).
    pub rx_bad_fcs: u32,
    /// Last valid received RSSI in dBm.
    pub last_rssi: i8,
}

impl WifiMac {
    /// Powers up the ESP32-S3 Wi-Fi MAC (`0x6003_3000`) in raw promiscuous TX/RX mode on `channel` (`1..=13`).
    ///
    /// # Errors
    /// Returns [`WifiMacError::InvalidChannel`] if `channel` is outside `1..=13`, or
    /// [`WifiMacError::AlreadyInitialized`] if another [`WifiMac`] instance is already active.
    #[allow(clippy::too_many_lines)]
    pub fn new(own_mac: [u8; 6], channel: u8) -> Result<Self, WifiMacError> {
        const RTC_DIG_PWC: usize = 0x6000_8090;
        const RTC_DIG_ISO: usize = 0x6000_8094;
        const SYSCON_WIFI_CLK_EN: usize = 0x6002_6014;
        const SYSCON_WIFI_RST_EN: usize = 0x6002_6018;
        const RADIO_RESETS: u32 = 0b10_1010_0001_1111;

        if !(1..=13).contains(&channel) {
            return Err(WifiMacError::InvalidChannel);
        }
        TAKEN
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .map_err(|_| WifiMacError::AlreadyInitialized)?;

        // 1. Power up ESP32-S3 Wi-Fi domain (`RTC_DIG_PWC` bit 17 / `RTC_DIG_ISO` bit 28),
        //    enable Wi-Fi MAC + BB + FE clocks, pulse resets, and calibrate analog PHY.
        wr(RTC_DIG_PWC, rd(RTC_DIG_PWC) & !(1 << 17));
        let t_pd = Instant::now();
        while t_pd.elapsed() < Duration::from_micros(RTC_POWER_DOMAIN_SETTLE_US) {}
        wr(SYSCON_WIFI_CLK_EN, rd(SYSCON_WIFI_CLK_EN) | 0x00FB_9FCF);
        wr(SYSCON_WIFI_RST_EN, rd(SYSCON_WIFI_RST_EN) | RADIO_RESETS);
        wr(SYSCON_WIFI_RST_EN, rd(SYSCON_WIFI_RST_EN) & !RADIO_RESETS);
        wr(RTC_DIG_ISO, rd(RTC_DIG_ISO) & !(1 << 28));

        // Critical on ESP32-S3 combo PHY: `enable_phy_with_wifi_rx()` calls `phy_wifi_enable_set(1)`
        // so the Wi-Fi OFDM/HT baseband RX+TX path actually powers on!
        esp_phy::enable_phy_with_wifi_rx();
        wr(SYSCON_WIFI_CLK_EN, rd(SYSCON_WIFI_CLK_EN) | 0x00FB_9FCF);

        // 2. Wake up MAC clock domain (`hal_init`: 0x6003_3D14 bit 1 -> wait bit 0).
        mwr(0xD14, mrd(0xD14) | 2);
        let t0 = Instant::now();
        while (mrd(0xD14) & 1) == 0 && t0.elapsed() < Duration::from_millis(MAC_CLK_WAKE_TIMEOUT_MS)
        {
        }

        // 3. Disable and clear all MAC interrupts (`hal_init`).
        mwr(0xC34, 0);
        mwr(0xC40, 0xFFFF_FFFF);

        // 4. `mac_txrx_init` register bring-up (decoded from ESP32-S3 `hal_mac.o`).
        mwr(0xC6C, mrd(0xC6C) | 0x8080_A000);
        mwr(0xC6C, mrd(0xC6C) | 0x0000_0100);
        for i in 0..4usize {
            let off = 0x0D8 + i * 4;
            mwr(off, mrd(off) | 0x40);
            mwr(off, mrd(off) & !0x20);
        }
        mwr(0xC74, mrd(0xC74) | 0x08);
        for off in [0x100usize, 0x104, 0x108, 0x10C] {
            mwr(off, mrd(off) & 0x0000_FFFF);
        }
        mwr(0x100, mrd(0x100) | (1 << 24) | (1 << 26));
        mwr(0x104, mrd(0x104) | (1 << 24) | (1 << 26));
        mwr(0xC6C, mrd(0xC6C) | 0x0000_0200);
        mwr(0x114, mrd(0x114) & !0xF0);
        mwr(0x118, mrd(0x118) | (1 << 31));
        mwr(0x118, (mrd(0x118) & 0xF00F_FFFF) | (27 << 20));
        mwr(0xC78, mrd(0xC78) | 0x03);
        mwr(0xC10, (mrd(0xC10) & !0x0FFF) | 0x00F0);
        mwr(0xC10, mrd(0xC10) | (1 << 31) | (1 << 30));
        mwr(0xC14, (mrd(0xC14) & !0x0FFF) | 0x00F0);
        mwr(0xC18, (mrd(0xC18) & !0x0FFF) | 0x00F0);
        mwr(0xC94, (mrd(0xC94) & !0xF0) | 0x40);
        mwr(0xC54, mrd(0xC54) | 0xFFFF_0000);
        mwr(0xC88, mrd(0xC88) & 0xF0FF_FFFF);
        mwr(0x2B8, mrd(0x2B8) | 0x02);
        mwr(0x084, mrd(0x084) & 0x7FFF_FFFF);

        // 5. Interface filter defaults + `mac_rxbuf_init` upper DRAM prefix (`0x3FC0_0000`).
        for i in 0..4usize {
            let off = 0x0D8 + i * 4;
            mwr(off, (mrd(off) | 0x05) & 0xFFFF_F6FF);
        }
        mwr(0xC5C, (mrd(0xC5C) & 0xFFF0_0000) | (31 << 15));
        mwr(0xC60, (mrd(0xC60) & 0xFFF0_0000) | (33 << 14));
        // Critical ESP32-S3 MAC DMA high-12-bit DRAM prefix (`0x3FC0_0000`).
        mwr(0xC64, (mrd(0xC64) & 0x000F_FFFF) | 0x3FC0_0000);
        mwr(0x080, mrd(0x080) & 0xFFFF_FF00);

        // 5b. `mac_last_rxbuf_init` (decoded from `hal_mac.o`): RX buffer filter LUT + `0x309C[27]`.
        mwr(0x120, 0x0002_3006);
        mwr(0x13C, 0x0000_0608);
        mwr(0x158, 0x0000_FFFF);
        mwr(0x124, 0x0002_3006);
        mwr(0x140, 0x0000_0808);
        mwr(0x15C, 0x0000_FFFF);
        mwr(0x128, 0x0002_3006);
        mwr(0x144, 0x0000_8E88);
        mwr(0x160, 0x0000_FFFF);
        mwr(0x12C, 0x0002_301C);
        mwr(0x148, 0x4400_4300);
        mwr(0x164, 0xFFFF_FFFF);
        mwr(0x130, 0x0002_301C);
        mwr(0x14C, 0x4300_4400);
        mwr(0x168, 0xFFFF_FFFF);
        mwr(0x134, 0x0002_3011);
        mwr(0x150, 0x0000_0001);
        mwr(0x16C, 0x0000_00FF);
        mwr(0x11C, mrd(0x11C) | (63 << 8) | 0x7E);
        mwr(0x09C, mrd(0x09C) | (1 << 27));

        // 6. `hal_mac_init` (clear TXQ hold bits in 0xCA0), `hal_mac_rate_autoack_init`,
        //    `hal_mac_disable_low_rate`, `hal_crypto_init`, `hal_attenna_init`, `hal_coex_pti_init`.
        mwr(0xCA0, mrd(0xCA0) & !0x00FF_1000);
        mwr(0x418, 0);
        mwr(0x40C, 0x1919_1919);
        mwr(0x410, 0x0009_0A0B);
        mwr(0x414, 0x0005_0100);
        mwr(0x800, 0x0003_0000);
        mwr(0x804, 0x0003_0000);
        mwr(0x808, 0);
        mwr(0x80C, 0);
        mwr(0x810, 0);
        mwr(0x840, mrd(0x840) | 0x19);
        for s in 0..8usize {
            let plcp2 = 0x6003_4314usize - s * 76;
            wr(plcp2, (rd(plcp2) & !0x1F) | 0x20);
        }
        mwr(0x2A8, (mrd(0x2A8) & !0x07) | 0x20);
        mwr(0xC6C, mrd(0xC6C) | (1 << 28));
        mwr(0x09C, ((mrd(0x09C) & 0xFFFF_0000) | 0x0201) | (1 << 20));
        // Coex arbiter: grant Wi-Fi active priority (`hal_coex_pti_init`) + default/RX/ACK/TX PTI.
        wr(COEX_BASE + 0x084, rd(COEX_BASE + 0x084) | 0x02);
        wr(
            COEX_BASE + 0x094,
            (rd(COEX_BASE + 0x094) & !0x0F00) | 0x0F00,
        );
        mwr(0x2AC, (mrd(0x2AC) & !0xFF) | 0xF0);
        // Slot 0 config (`0x6003_3D04`): PTI=15 [31:28], AIFSN=1 [27:24], CW backoff=0 [21:12], timeout=500 ms [11:0].
        mwr(0xD04, (0x0F << 28) | (1 << 24) | 0x01F4);
        // Enable MAC interrupt status visibility (`0x19A8_79E0`).
        mwr(0xC34, 0x19A8_79E0);

        // 7. Program own MAC address in interface slot 0 (`0x6003_3040`/`+4` + mask `+0x20`/`+0x24`).
        let lo = u32::from_le_bytes([own_mac[0], own_mac[1], own_mac[2], own_mac[3]]);
        let hi = u32::from_le_bytes([own_mac[4], own_mac[5], 0, 0]);
        mwr(0x040, lo);
        mwr(0x044, hi);
        mwr(0x060, 0xFFFF_FFFF);
        mwr(0x064, 0x0001_FFFF);

        // 8. Enable promiscuous raw Data/Mgmt reception (`hal_sniffer_enable` + `hal_sniffer_set_promis_misc_pkt`).
        mwr(0x0E4, (mrd(0x0E4) & !0x0F) | (1 << 15) | 0xE0);
        mwr(0x0F4, (mrd(0x0F4) & 0xFFFF_0000) | (0x0F << 11) | 0xF8);
        mwr(0x0F8, (mrd(0x0F8) & 0xFFFF_0000) | (1 << 14) | 0xFF);
        // Accept Mgmt (bit 24) + Data (bit 26) frames into RX DMA regardless of BSSID.
        mwr(0x100, mrd(0x100) | (1 << 24) | (1 << 26));
        mwr(0x104, mrd(0x104) | (1 << 24) | (1 << 26));
        mwr(0x10C, (mrd(0x10C) & 0xFFFF) | (1 << 24) | (1 << 26));

        // 9. Populate circular 20-entry (`N_RX_DESC`) RX DMA descriptor ring in internal DRAM (`0x3FCx_xxxx`).
        // SAFETY: `TAKEN` guarantees single ownership; RX DMA is disabled until step 10 below.
        unsafe {
            let descs = addr_of_mut!(RX_DESCS).cast::<DmaDesc>();
            let bufs = addr_of_mut!(RX_BUFS).cast::<AlignedBuf<RX_BUF_SIZE>>();
            for i in 0..N_RX_DESC {
                let d = descs.add(i);
                let next = descs.add((i + 1) % N_RX_DESC);
                let buf_ptr = bufs.add(i).cast::<u8>() as u32;
                let sz = (RX_BUF_SIZE as u32) & 0x0FFF;
                write_volatile(
                    d,
                    DmaDesc {
                        header: sz | (sz << 12) | 0x8000_0000,
                        buf: buf_ptr,
                        next: next as u32,
                    },
                );
            }
        }
        fence(Ordering::SeqCst);

        // 10. Clear MAC soft resets (`0x6003_3C00 &= !0xF0`), load RX base, tune RF channel, start RX DMA!
        mwr(0xC00, mrd(0xC00) & !0xF0);
        let rx_head = addr_of_mut!(RX_DESCS) as u32;
        mwr(0x088, rx_head);

        // SAFETY: `channel` was range-checked to `1..=13` and `esp_phy` is enabled above.
        unsafe {
            RFChannelSel(channel as i8, 0);
        }

        // Clear any pending TX slot completion/timeout/collision flags (`0xCAC`, `0xCA4`, `0xC40`)
        // and start RX DMA (`0x6003_3084 bit 31`).
        mwr(0xCAC, 0x0F);
        mwr(0xCAC, 0);
        mwr(0xCA4, 0x00FF_07FF);
        mwr(0xCA4, 0);
        mwr(0xC40, 0xFFFF_FFFF);
        mwr(0x084, mrd(0x084) | 0x8000_0000);
        mwr(0x084, mrd(0x084) | 0x0000_0001);

        Ok(Self {
            rx_idx: 0,
            channel,
            tx_ok: 0,
            tx_err: 0,
            tx_retries: 0,
            last_tx_attempts: 0,
            rx_ok: 0,
            rx_bad_fcs: 0,
            last_rssi: -90,
        })
    }

    /// Returns the currently tuned 20 MHz Wi-Fi channel (`1..=13`).
    #[must_use]
    pub const fn channel(&self) -> u8 {
        self.channel
    }

    /// Retunes the Wi-Fi PHY/baseband to another 20 MHz channel (`1..=13`).
    ///
    /// # Errors
    /// Returns [`WifiMacError::InvalidChannel`] if `channel` is outside `1..=13`.
    pub fn set_channel(&mut self, channel: u8) -> Result<(), WifiMacError> {
        if !(1..=13).contains(&channel) {
            return Err(WifiMacError::InvalidChannel);
        }
        // SAFETY: `channel` is validated in `1..=13` and `WifiMac` holds exclusive MAC/PHY ownership.
        unsafe {
            RFChannelSel(channel as i8, 0);
        }
        self.channel = channel;
        Ok(())
    }

    /// Drains all completed hardware RX DMA descriptors, invoking `on_frame(meta, mpdu)` for
    /// each FCS-valid 802.11 frame (excluding the 4-byte trailing FCS). Returns frames delivered.
    pub fn poll_rx(&mut self, mut on_frame: impl FnMut(RxFrameMeta, &[u8])) -> usize {
        let mut delivered = 0usize;
        let mut recycled = false;

        for _ in 0..N_RX_DESC {
            let idx = self.rx_idx;
            // SAFETY: `idx < N_RX_DESC`; single `WifiMac` owns `RX_DESCS` and reads the volatile DMA header.
            let hdr = unsafe {
                let d = addr_of_mut!(RX_DESCS).cast::<DmaDesc>().add(idx);
                read_volatile(&raw const (*d).header)
            };
            // Hardware clears bit 31 (`owner=0`) and/or sets bit 30 (`eof=1`) on completed RX descriptors.
            // Stop at the first HW-owned descriptor so frames are always delivered strictly in FIFO order.
            if (hdr & 0x8000_0000) != 0 && (hdr & 0x4000_0000) == 0 {
                break;
            }
            fence(Ordering::Acquire);

            // SAFETY: Descriptor `idx` is CPU-owned (`owner=0` or `eof=1`) after the `Acquire` fence,
            // so hardware DMA will not write `RX_BUFS[idx]` until we hand ownership back below.
            let buf_slice = unsafe {
                let b = addr_of_mut!(RX_BUFS)
                    .cast::<AlignedBuf<RX_BUF_SIZE>>()
                    .add(idx);
                core::slice::from_raw_parts((*b).0.as_ptr(), RX_BUF_SIZE)
            };
            let w0 = u32::from_le_bytes([buf_slice[0], buf_slice[1], buf_slice[2], buf_slice[3]]);
            let w11 =
                u32::from_le_bytes([buf_slice[44], buf_slice[45], buf_slice[46], buf_slice[47]]);
            let rx_state = buf_slice[47];
            let sig_len = (w11 & 0x0FFF) as usize;
            let dma_len = ((hdr >> 12) & 0x0FFF) as usize;
            let dma_sz = (hdr & 0x0FFF) as usize;
            let effective_dma = dma_len.max(dma_sz);

            if rx_state == 0 && sig_len >= 14 {
                let mpdu_with_fcs = sig_len.min(effective_dma.saturating_sub(WIFI_RX_CTRL_LEN));
                let mpdu_len = mpdu_with_fcs.saturating_sub(4);
                if mpdu_len >= 10 && WIFI_RX_CTRL_LEN + mpdu_len <= RX_BUF_SIZE {
                    let rssi = buf_slice[0] as i8;
                    let sig_mode = ((w0 >> 14) & 0x03) as u8;
                    let rate = ((w0 >> 8) & 0x1F) as u8;
                    self.last_rssi = rssi;
                    self.rx_ok = self.rx_ok.wrapping_add(1);
                    on_frame(
                        RxFrameMeta {
                            rssi,
                            sig_mode,
                            rate,
                        },
                        &buf_slice[WIFI_RX_CTRL_LEN..WIFI_RX_CTRL_LEN + mpdu_len],
                    );
                    delivered += 1;
                }
            } else {
                self.rx_bad_fcs = self.rx_bad_fcs.wrapping_add(1);
            }

            // Hand descriptor back to hardware MAC DMA.
            let sz = (RX_BUF_SIZE as u32) & 0x0FFF;
            // SAFETY: `idx < N_RX_DESC` and `buf_slice` is no longer borrowed; returning `owner=1` to DMA.
            unsafe {
                let d = addr_of_mut!(RX_DESCS).cast::<DmaDesc>().add(idx);
                write_volatile(&raw mut (*d).header, sz | (sz << 12) | 0x8000_0000);
            }
            self.rx_idx = (idx + 1) % N_RX_DESC;
            recycled = true;
        }

        if recycled {
            fence(Ordering::Release);
            // `hal_mac_rx_set_dscr_reload`: strobe bit 0 of 0x6003_3084.
            mwr(0x084, mrd(0x084) | 0x0000_0001);
            // Clear RX done / overflow IRQ status bits so hardware stays clean.
            mwr(0xC40, 0x0000_007F);
        }
        delivered
    }

    /// Transmits one raw 802.11 MPDU (`frame` WITHOUT the 4-byte FCS; hardware appends CRC-32)
    /// via hardware TX slot 0 at `rate`. Blocks until the hardware MAC finishes TX (typically
    /// `~220 us` for a `1,350 B` frame at `MCS7 65 Mbps`).
    #[allow(clippy::too_many_lines)]
    pub fn tx_frame(&mut self, frame: &[u8], rate: WifiRate) -> bool {
        // Slot 0 hardware register addresses (decoded from `hal_mac.o` & `hal_mac_tx.o`).
        const PLCP0: usize = 0x6003_3D08;
        const PLCP1: usize = 0x6003_42F8;
        const PLCP1_EXT: usize = 0x6003_42FC;
        const HT_SIG: usize = 0x6003_4300;
        const HT_LEN: usize = 0x6003_4310;
        const PLCP2: usize = 0x6003_4314;
        const DUR_REG: usize = 0x6003_4318;
        const SLOT0_BIT: u32 = 1 << 0;

        if frame.len() < 10 || frame.len() > WIFI_MAX_MPDU {
            return false;
        }
        let len = frame.len();
        let len_with_fcs = (len + 4) as u32;
        // Unicast 802.11 frames (`Addr1` bit 0 == 0) request hardware SIFS+ACK (`PLCP0` bit 24)
        // with fast hardware retry on ACK timeout (`pmd[15:12] != 0`).
        let is_unicast = (frame[4] & 1) == 0;
        let max_attempts: u8 = if is_unicast { 4 } else { 1 };

        // Copy frame once into static aligned DRAM TX buffer.
        // SAFETY: `len <= WIFI_MAX_MPDU`, so `len + 4 <= TX_BUF_SIZE`; TX slot 0 is idle and `&mut self` is exclusive.
        let (buf_addr, desc_addr) = unsafe {
            let dst = addr_of_mut!(TX_BUF).cast::<u8>();
            core::ptr::copy_nonoverlapping(frame.as_ptr(), dst, len);
            core::ptr::write_bytes(dst.add(len), 0, 4);
            (dst as u32, addr_of_mut!(TX_DESC) as u32)
        };

        let l12 = len_with_fcs & 0x0FFF;
        let sz12 = ((len_with_fcs + 3) & !3) & 0x0FFF;
        let ack_bit = if is_unicast { 1 << 24 } else { 0 };
        let dur = u32::from(u16::from_le_bytes([frame[2], frame[3]]));

        self.last_tx_attempts = 0;
        for attempt in 0..max_attempts {
            self.last_tx_attempts = attempt + 1;
            if attempt > 0 {
                self.tx_retries = self.tx_retries.wrapping_add(1);
            }
            // Progressive retry fallback: try requested rate twice, then step down to robust OFDM.
            let cur_rate = match attempt {
                0 | 1 => rate,
                2 => WifiRate::Ofdm24M,
                _ => WifiRate::Ofdm6M,
            };
            let (rate_code, is_ht, is_sgi, lsig_rate) = cur_rate.hw_fields();

            // Set 802.11 Retry bit (`FC` byte 1 bit 3) on retransmissions and refresh TX DMA desc.
            // SAFETY: TX slot 0 is idle before `PLCP0` trigger; `frame.len() >= 10` so `dst.add(1)` is in bounds.
            unsafe {
                if attempt > 0 {
                    let dst = addr_of_mut!(TX_BUF).cast::<u8>();
                    write_volatile(dst.add(1), frame[1] | 0x08);
                }
                write_volatile(
                    addr_of_mut!(TX_DESC),
                    DmaDesc {
                        header: sz12 | (l12 << 12) | 0xC000_0000,
                        buf: buf_addr,
                        next: 0,
                    },
                );
            }
            fence(Ordering::SeqCst);

            // Clear stale TX complete (`0xCAC`), timeout/collision (`0xCA4`), and IRQ (`0xC40`) bits.
            mwr(0xCAC, SLOT0_BIT);
            mwr(0xCAC, 0);
            mwr(0xCA4, (SLOT0_BIT << 16) | SLOT0_BIT);
            mwr(0xCA4, 0);
            mwr(0xC40, (1 << 19) | (1 << 8) | (1 << 7));

            // Program PLCP2 (`0x6003_4314`), PLCP1 (`0x6003_42F8`), PLCP1_EXT (`0x6003_42FC`),
            // HT_LEN (`0x6003_4310`), HT_SIG (`0x6003_4300`), and DUR (`0x6003_4318`).
            let p2 = (rd(PLCP2) & 0xF03F_C03F) | (u32::from(lsig_rate) << 6) | (1 << 22) | 0x20;
            wr(PLCP2, p2);
            let p1 = (len_with_fcs & 0x0FFF)
                | (u32::from(rate_code & 0x1F) << 12)
                | (u32::from(is_ht) << 25);
            wr(PLCP1, p1);
            wr(PLCP1_EXT, u32::from(is_sgi) | 0x000F_FFF0);

            let mcs = u32::from(rate_code & 0x07);
            wr(
                HT_LEN,
                (len_with_fcs & 0x0007_FFFF) | (1 << 22) | (mcs << 28),
            );
            if is_ht {
                let htsig =
                    mcs | (u32::from(is_sgi) << 7) | ((len_with_fcs & 0xFFFF) << 8) | (0x07 << 24);
                wr(HT_SIG, htsig);
            }
            wr(DUR_REG, dur | (dur << 16));

            // Program PLCP0 (`0x6003_3D08`) + EDCA/PTI/timeout (`0x6003_3D04`), then trigger TX.
            let p0 = (desc_addr & 0x000F_FFFF) | (1 << 21) | ack_bit;
            wr(PLCP0, p0);
            let cw = u32::from(attempt) << 12;
            mwr(0xD04, (0x0F << 28) | (1 << 24) | cw | 0x01F4);
            wr(PLCP0, p0 | 0xC000_0000);

            let t0 = Instant::now();
            let mut completed = false;
            while t0.elapsed() < Duration::from_millis(TX_SLOT_POLL_TIMEOUT_MS) {
                let cb0 = mrd(0xCB0);
                let ca8 = mrd(0xCA8);
                if (cb0 & SLOT0_BIT) != 0 || (ca8 & ((SLOT0_BIT << 16) | SLOT0_BIT)) != 0 {
                    completed = true;
                    break;
                }
            }
            let cb0 = mrd(0xCB0);
            let pmd = rd(0x6003_4320);

            mwr(0xCAC, SLOT0_BIT);
            mwr(0xCAC, 0);
            mwr(0xCA4, (SLOT0_BIT << 16) | SLOT0_BIT);
            mwr(0xCA4, 0);
            mwr(0xC40, (1 << 19) | (1 << 8) | (1 << 7));

            if !completed {
                wr(PLCP0, p0 & !0xC000_0000);
                continue;
            }
            // `pmd[15:12] == 0` -> `lmacProcessTxSuccess` (ACK received for unicast!).
            if (cb0 & SLOT0_BIT) != 0 && (pmd & 0xF000) == 0 {
                self.tx_ok = self.tx_ok.wrapping_add(1);
                return true;
            }
        }

        self.tx_err = self.tx_err.wrapping_add(1);
        false
    }
}

impl Drop for WifiMac {
    fn drop(&mut self) {
        mwr(0x084, mrd(0x084) & 0x7FFF_FFFF);
        mwr(0xC34, 0);
        mwr(0xC40, 0xFFFF_FFFF);
        esp_phy::disable_phy_with_wifi_rx();
        TAKEN.store(false, Ordering::Release);
    }
}
