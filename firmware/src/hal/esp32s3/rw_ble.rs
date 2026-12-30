//! Bare-metal `ESP32-S3` RivieraWaves RW-BLE (`0x6003_1000`) hardware link-layer driver
//! for zero-CPU high-throughput point-to-point data links.
//!
//! Register map, Exchange Memory 56-page DRAM translation table, and event-sequencer
//! handshake build on MIT-licensed `esp-open-radio` silicon measurements (`E54`, `E67`,
//! `E68`, `E70`, `E83`, `E84`, `E91`, `E93`, `E114`, `E124`, `E165`, `E169`, `E170`),
//! with LE 2M and Coded PHY (`S=2` / `S=8` ECO) timing/register fields reverse-engineered
//! from ESP32-S3 `libbtdm_app.a`.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, Ordering, fence};

/// Enforces single ownership of `EM_MEM` and the RW-BLE MMIO block (`0x6003_1000`).
static TAKEN: AtomicBool = AtomicBool::new(false);

use esp_hal::delay::Delay;
use esp_hal::time::{Duration, Instant};
use esp_phy::PhyInitGuard;
use sdr_ble::csa::{FULL_CHMAP_37, count_chmap_bits, csa1_remap, csa2_channel};

const BLECORE_BASE: usize = 0x6003_1000;
const BTBB_BASE: usize = 0x6001_1000;
const COEX_BASE: usize = 0x6003_5000;

const O_RWBLECNTL: usize = 0x000;
const O_VERSION: usize = 0x004;
const O_INTCNTL: usize = 0x00C;
const O_INTSTAT: usize = 0x010;
const O_INTRAWSTAT: usize = 0x014;
const O_INTACK: usize = 0x018;
const O_BASETIMECNT: usize = 0x01C;
const O_FINETIMECNT: usize = 0x020;
const O_RXDESCPTR: usize = 0x024;
const O_EVTNEXT: usize = 0x0EC;
const O_EVTNEXTCFG: usize = 0x0F0;
const O_EVTPROG: usize = 0x100;
const O_EMVALID0: usize = 0x2C4;
const O_EMVALID1: usize = 0x2C8;
const O_EVTHANDSHAKE: usize = 0x2D8;
const O_PREFETCH: usize = 0x32C;
const O_INTACK2: usize = 0x38C;

const EXPECTED_VERSION: u32 = 0x0900_1B00;
const BASETIME_MASK: u32 = 0x07FF_FFFF;
const BASETIME_SAMP: u32 = 0x8000_0000;
const FINETIME_MASK: u32 = 0x03FF;
const FINE_PER_HS: u64 = 625;
const HS_WRAP: u64 = 1 << 27;

const INT_RX: u32 = 0x004;
const INT_EVTEND: u32 = 0x020;
const INT_CONN: u32 = 0x200;
const INT_EVT: u32 = 0x800;

/// 56 pages × 1,024 B = 57,344 B Exchange Memory backed by internal DRAM.
const EM_PAGE: usize = 1_024;
const EM_PAGES: usize = 56;
const EM_BYTES: usize = EM_PAGES * EM_PAGE;
const RAM_BASE: usize = 0x3FC0_0000;
const RAM_MASK: u32 = 0x0003_FFFF;

const EM_ET: usize = 0x0000;
const EM_CHANNEL: usize = 0x0100;
const EM_CS0: usize = 0x0400;
const EM_CS1: usize = EM_CS0 + 0x5A;
const EM_DESCLIST: usize = 0x1000;
const EM_TXDESC_ADV: usize = 0x1400;
const EM_TXDESC_ADV2: usize = 0x140E;
const EM_PAYLOAD_ADV: usize = 0x2400;
const EM_SRPAY_ADV: usize = 0x2440;
const EM_TXBUF: usize = 0x3000;
const EM_TXBUF_STRIDE: usize = 0x100;
const EM_TXBUF_SLOTS: usize = 16;
const EM_TXRING: usize = 0x4000;
const EM_LLDATA: usize = 0x7400;
const EM_RXBUF: usize = 0x7800;

const N_RX_DESC: usize = 10;
const N_RX_BUF: usize = 9;
const TXQ_N: usize = 16;
/// Maximum queued TX PDUs permitted concurrently (strictly `< TXQ_N` so ring wrap stays unambiguous).
const TXQ_MAX_ENQUEUE: usize = 14;

/// Maximum BLE DLE data-channel payload bytes per PDU (`1M`, `2M`, `Coded S=2`).
pub const BLE_MAX_PDU: usize = 251;
/// Maximum BLE PDU payload size on `LE Coded S=8` (`125 kbps`, `64 us/B`) that fits full-duplex
/// (TX + `T_IFS` + peer TX) inside one `15 ms` connection event (`fire_dur <= 12.5 ms`).
pub const BLE_MAX_PDU_S8: usize = 84;

const ADV_MAGIC: &[u8; 8] = b"ESPRWBLE";
const US_PREAMBLE_AA_1M: u64 = 40;
const US_PREAMBLE_AA_2M: u64 = 24;
/// LE Coded PHY preamble (80 us) + Access Address (256 us) + CI (16 us) + TERM1 (24 us).
const US_PREAMBLE_AA_CODED: u64 = 376;
const AFH_MIN_CHANNELS: usize = 12;
const AFH_MISS_THRESHOLD: u8 = 4;
const PHY_2M_SWITCH_COUNTER: u16 = 6;
const US_CONNECT_IND_TAIL: u64 = 312;
const US_ENTRY_BEFORE_WINDOW: u64 = 35;
const US_ENTRY_BEFORE_ANCHOR: u64 = 48;
const US_DUR_STEADY: u16 = 0x054F;
const ROOM_MARGIN_US: u32 = 2_200;
/// Settle wait after clearing `RTC_DIG_PWC` Wi-Fi/BT power-down bits before releasing isolation.
const RTC_POWER_DOMAIN_SETTLE_US: u32 = 20;
/// Settle wait after configuring `SYS_BT_LPCK_DIV_*` (`40 MHz / 40 = 1 MHz` BT low-power clock).
const BT_LPCK_DIV_SETTLE_US: u32 = 20;

#[repr(C, align(1024))]
struct EmBacking([u8; EM_BYTES]);

static mut EM_MEM: EmBacking = EmBacking([0u8; EM_BYTES]);

#[inline]
fn rd(off: usize) -> u32 {
    // SAFETY: Valid ESP32-S3 RW-BLE MMIO register offset.
    unsafe { read_volatile((BLECORE_BASE + off) as *const u32) }
}

#[inline]
fn wr(off: usize, val: u32) {
    // SAFETY: Valid ESP32-S3 RW-BLE MMIO register offset.
    unsafe { write_volatile((BLECORE_BASE + off) as *mut u32, val) }
}

#[inline]
fn bb_wr(off: usize, val: u32) {
    // SAFETY: Valid ESP32-S3 BT baseband MMIO register offset.
    unsafe { write_volatile((BTBB_BASE + off) as *mut u32, val) }
}

#[inline]
fn coex_wr(off: usize, val: u32) {
    // SAFETY: Valid ESP32-S3 Wi-Fi/BT coex arbiter MMIO register offset.
    unsafe { write_volatile((COEX_BASE + off) as *mut u32, val) }
}

#[inline]
fn sys_rd(addr: usize) -> u32 {
    // SAFETY: Valid ESP32-S3 RTC/SYSCON/SYSTEM MMIO register.
    unsafe { read_volatile(addr as *const u32) }
}

#[inline]
fn sys_wr(addr: usize, val: u32) {
    // SAFETY: Valid ESP32-S3 RTC/SYSCON/SYSTEM MMIO register.
    unsafe { write_volatile(addr as *mut u32, val) }
}

#[inline]
fn em_ptr() -> *mut u8 {
    // SAFETY: Single-owner `RwBleController` exclusively owns `EM_MEM` on Core 0.
    (&raw mut EM_MEM).cast::<u8>()
}

#[inline]
fn em_r16(off: usize) -> u16 {
    // SAFETY: `off + 1 < EM_BYTES` for all EM structure offsets.
    unsafe {
        let p = em_ptr().add(off);
        u16::from_le_bytes([read_volatile(p), read_volatile(p.add(1))])
    }
}

#[inline]
fn em_w16(off: usize, v: u16) {
    let b = v.to_le_bytes();
    // SAFETY: `off + 1 < EM_BYTES` for all EM structure offsets.
    unsafe {
        let p = em_ptr().add(off);
        write_volatile(p, b[0]);
        write_volatile(p.add(1), b[1]);
    }
}

#[inline]
fn em_w8(off: usize, v: u8) {
    // SAFETY: `off < EM_BYTES`.
    unsafe { write_volatile(em_ptr().add(off), v) }
}

#[inline]
fn em_r8(off: usize) -> u8 {
    // SAFETY: `off < EM_BYTES`.
    unsafe { read_volatile(em_ptr().add(off)) }
}

#[inline]
fn em_zero(off: usize, len: usize) {
    for i in 0..len {
        em_w8(off + i, 0);
    }
}

#[inline]
fn em_copy_in(off: usize, src: &[u8]) {
    for (i, &b) in src.iter().enumerate() {
        em_w8(off + i, b);
    }
}

#[inline]
fn em_copy_out(off: usize, dst: &mut [u8]) {
    for (i, b) in dst.iter_mut().enumerate() {
        *b = em_r8(off + i);
    }
}

#[inline]
fn em_publish() {
    fence(Ordering::SeqCst);
}

#[inline]
const fn txd(i: usize) -> usize {
    EM_TXRING + 14 * i
}

#[inline]
const fn half_us(hs: u32, fine: u16) -> u64 {
    (hs as u64) * FINE_PER_HS + (624u64.saturating_sub(fine as u64))
}

#[derive(Clone, Copy)]
struct BleTime {
    halfslot: u32,
    fine: u16,
}

fn time_now() -> Option<BleTime> {
    wr(O_BASETIMECNT, rd(O_BASETIMECNT) | BASETIME_SAMP);
    for _ in 0..100_000u32 {
        let v = rd(O_BASETIMECNT);
        if (v & BASETIME_SAMP) == 0 {
            return Some(BleTime {
                halfslot: v & BASETIME_MASK,
                fine: (rd(O_FINETIMECNT) & FINETIME_MASK) as u16,
            });
        }
    }
    None
}

fn now_hs() -> u32 {
    time_now().map_or(0, |t| t.halfslot)
}

/// Connection role of a live RW-BLE hardware link.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BleRole {
    /// Master / Central (initiated `CONNECT_IND`, drives event schedule).
    Central,
    /// Slave / Peripheral (received `CONNECT_IND`, re-anchors on Central RX).
    Peripheral,
}

/// Active Bluetooth 5.x physical layer modulation for [`RwBleController`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BleLinkPhy {
    /// LE 1M (`1 Mbps` uncoded GFSK; `CS + 0x04 = 0x1100`).
    Le1M,
    /// LE 2M (`2 Mbps` uncoded GFSK; `CS + 0x04 = 0x1105`).
    Le2M,
    /// LE Coded `S=2` (`500 kbps` FEC Long Range; `CS + 0x04 = 0x110B`: `TXRATE=3 (S=2), RXRATE=2 (Coded)`).
    LeCodedS2,
    /// LE Coded `S=8` (`125 kbps` FEC Long Range; `CS + 0x04 = 0x110A`: `TXRATE=2 (S=8), RXRATE=2 (Coded)`).
    LeCodedS8,
}

impl BleLinkPhy {
    /// Hardware RW-BLE v9 `CS + 0x04` (`THRCFG`/`TXRATE`/`RXRATE`) word.
    #[must_use]
    const fn cs_word(self) -> u16 {
        match self {
            Self::Le1M => 0x1100,
            Self::Le2M => 0x1105,
            Self::LeCodedS8 => 0x110A,
            Self::LeCodedS2 => 0x110B,
        }
    }

    #[must_use]
    const fn wire_code(self) -> u8 {
        match self {
            Self::Le1M => 0x01,
            Self::Le2M => 0x02,
            Self::LeCodedS8 => 0x04,
            Self::LeCodedS2 => 0x08,
        }
    }

    #[must_use]
    const fn from_wire_code(code: u8) -> Option<Self> {
        match code {
            0x01 => Some(Self::Le1M),
            0x02 => Some(Self::Le2M),
            0x04 => Some(Self::LeCodedS8),
            0x08 => Some(Self::LeCodedS2),
            _ => None,
        }
    }

    /// Human-readable PHY label for telemetry.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Le1M => "1M",
            Self::Le2M => "2M",
            Self::LeCodedS2 => "S2",
            Self::LeCodedS8 => "S8",
        }
    }
}

/// Errors returned during RW-BLE controller bring-up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RwBleError {
    /// Another [`RwBleController`] instance already owns the hardware and Exchange Memory.
    AlreadyInitialized,
    /// Core `VERSION` register did not match `0x0900_1B00`.
    BadVersion(u32),
    /// Static Exchange Memory buffer landed outside `0x3FC0_0000..0x3FCF_FFFC`.
    EmOutOfRange(usize),
}

/// Bare-metal ESP32-S3 RW-BLE link-layer controller (`0x6003_1000`).
#[allow(clippy::struct_excessive_bools)]
pub struct RwBleController {
    _phy: PhyInitGuard<'static>,
    own_addr: [u8; 6],
    slot: u32,
    rx_desc: usize,
    rx_empty: usize,
    connected: bool,
    role: BleRole,
    cs: usize,
    interval: u16,
    hop: u8,
    aa: u32,
    crcinit: u32,
    chmap: [u8; 5],
    /// `true` when the active connection uses Bluetooth 5.0 CSA #2 (`ChSel = 1`), `false` for CSA #1.
    csa2: bool,
    /// CSA #1 unmapped channel state (`(last_unmapped + hop) % 37`) for per-channel AFH tracking.
    csa1_unmapped: u8,
    /// Per-channel consecutive miss streak (`0..36`) for environment-agnostic dynamic AFH.
    ch_miss: [u8; 37],
    /// Pending `LL_CHANNEL_MAP_IND` update `(new_chmap, instant, min_tx_acked)`.
    pending_afh: Option<([u8; 5], u16, u32)>,
    /// Pending `LL_PHY_UPDATE_IND` update `(new_phy, instant, min_tx_acked)`.
    pending_phy: Option<(BleLinkPhy, u16, u32)>,
    /// Currently active hardware PHY (`Le1M`, `Le2M`, `LeCodedS2`, or `LeCodedS8`).
    active_phy: BleLinkPhy,
    /// Preferred post-connect PHY (defaults to `Le2M`).
    target_phy: BleLinkPhy,
    /// Event counter when the active non-1M PHY was entered (for safe fallback to 1M on failure).
    phy_switch_counter: u16,
    entry_half_us: u64,
    next_t: u32,
    next_fine: u16,
    dur_us: u16,
    counter: u16,
    synced: bool,
    q_head: usize,
    q_n: usize,
    q_com: usize,
    q_act: usize,
    q_len: [u8; TXQ_N],
    txbuf_slot: usize,
    miss_run: u16,
    /// Total hardware connection events executed.
    pub events: u32,
    /// Total events with at least one valid hardware-CRC RX packet.
    pub rx_events: u32,
    /// Total data PDUs acknowledged by hardware SN/NESN.
    pub tx_acked: u32,
    /// Total data PDUs delivered to caller.
    pub rx_pdus: u32,
    /// Last received RSSI byte.
    pub last_rssi: i8,
    /// Total valid scan RX packets seen during discovery.
    pub dbg_scan_rx: u32,
    /// Total peer `"ESPRWBLE"` advertisements detected.
    pub dbg_magic_rx: u32,
    /// Total initiator `CONNECT_IND` handshakes completed.
    pub dbg_init_ok: u32,
    /// Total `CONNECT_IND` packets received while advertising.
    pub dbg_ci_rx: u32,
    /// Last Exchange Table slot status byte after an adv/init event.
    pub dbg_adv_st: u8,
    disc_round: u32,
}

impl RwBleController {
    /// Powers on ESP32-S3 BT/Wi-Fi domains, enables `esp-phy`, maps the 56 KiB Exchange
    /// Memory page table, and initializes the RW-BLE core (`0x6003_1000`).
    ///
    /// # Errors
    /// Returns [`RwBleError::AlreadyInitialized`] if an instance is already live,
    /// [`RwBleError::BadVersion`] if `VERSION != 0x0900_1B00`, or
    /// [`RwBleError::EmOutOfRange`] if Exchange Memory falls outside `0x3FC0_0000..0x3FCF_FFFC`.
    #[allow(clippy::too_many_lines)]
    pub fn new(own_addr: [u8; 6]) -> Result<Self, RwBleError> {
        const RTC_DIG_PWC: usize = 0x6000_8090;
        const RTC_DIG_ISO: usize = 0x6000_8094;
        const SYSCON_WIFI_CLK_EN: usize = 0x6002_6014;
        const SYSCON_WIFI_RST_EN: usize = 0x6002_6018;
        const SYS_BT_LPCK_DIV_INT: usize = 0x600C_0028;
        const SYS_BT_LPCK_DIV_FRAC: usize = 0x600C_002C;

        TAKEN
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .map_err(|_| RwBleError::AlreadyInitialized)?;

        // 1. Power up Wi-Fi + BT domains and release isolation.
        sys_wr(RTC_DIG_PWC, sys_rd(RTC_DIG_PWC) & !((1 << 17) | (1 << 11)));
        Delay::new().delay_micros(RTC_POWER_DOMAIN_SETTLE_US);
        sys_wr(RTC_DIG_ISO, sys_rd(RTC_DIG_ISO) & !((1 << 28) | (1 << 22)));

        // 2. Enable BT + Wi-Fi common, BT MAC, BT BB, and BT LC clocks and pulse reset.
        sys_wr(SYSCON_WIFI_CLK_EN, 0xFFFF_DFDF);
        sys_wr(SYSCON_WIFI_RST_EN, 0x0000_0000);

        // 3. Configure 40 MHz XTAL / 40 = 1 MHz BT low-power clock (S3 S15 measured values).
        sys_wr(SYS_BT_LPCK_DIV_INT, 40);
        sys_wr(SYS_BT_LPCK_DIV_FRAC, 0x0400_1000);
        Delay::new().delay_micros(BT_LPCK_DIV_SETTLE_US);

        let ver = rd(O_VERSION);
        if ver != EXPECTED_VERSION {
            TAKEN.store(false, Ordering::Release);
            return Err(RwBleError::BadVersion(ver));
        }

        // 4. Bring up analog RF calibration via esp-phy.
        let phy = esp_phy::enable_phy();

        // 5. Map 56 x 1 KiB Exchange Memory pages in internal DRAM.
        let em_base = em_ptr() as usize;
        if em_base < RAM_BASE || em_base + EM_BYTES > RAM_BASE + 0x0010_0000 {
            TAKEN.store(false, Ordering::Release);
            return Err(RwBleError::EmOutOfRange(em_base));
        }
        em_zero(0, EM_BYTES);
        for i in 0..EM_PAGES {
            let ram = em_base + i * EM_PAGE;
            let reg_off = if i < 48 {
                0x204 + i * 4
            } else {
                0x2E0 + (i - 48) * 4
            };
            let entry = ((((i * EM_PAGE) >> 2) as u32) << 18)
                | ((((ram - RAM_BASE) >> 2) as u32) & RAM_MASK);
            wr(reg_off, entry);
        }
        let mut lo = 0u32;
        let mut hi = 0u32;
        for i in 0..EM_PAGES {
            if i < 32 {
                lo |= 1u32 << i;
            } else {
                hi |= 1u32 << (i - 32);
            }
        }
        wr(O_EMVALID0, lo);
        wr(O_EMVALID1, hi);

        // 6. Core, BT baseband, and coex arbiter init (esp-open-radio E70/E99b sequence).
        em_publish();
        wr(0x080, 0x0064_0064);
        wr(0x0E0, 0x01BE_00FA);
        wr(0x070, 0x0000_0000);
        wr(0x074, 0x0000_1020);
        bb_wr(0x00C, 0x0199_A1A8);
        bb_wr(0x008, 0x0200_0000);
        coex_wr(0x09C, 0x0014_0064);
        coex_wr(0x084, 0x0000_3C03);
        coex_wr(0x084, 0x0C00_3C03);
        wr(0x120, 0xFFFF_02D9);
        wr(0x130, 0x000C_0C00);
        wr(O_RXDESCPTR, EM_DESCLIST as u32);
        bb_wr(0x04C, 0xC339_0214);
        wr(0x178, 0x801D_6FC6);
        wr(0x17C, 0x802A_0C8A);
        wr(O_RWBLECNTL, 0x8010_070F);
        wr(0x150, 0x0000_0013);
        wr(0x0F8, 0x0000_0331);
        wr(0x150, 0x0000_00F3);
        wr(0x048, 0x0003_FFF7);
        // RADIOPWRUPDN0..3 (1M, 2M, Coded) + RADIOTXRXTIM0..3 turnaround timing (`r_rf_rw_v9_le_init`).
        // Programming `0x084` (`RADIOPWRUPDN1 = 0x0064_0064`) unlocks hardware LE 2M TX+RX on ESP32-S3!
        for &(off, val) in &[
            (0x080usize, 0x0064_0064u32),
            (0x084, 0x0064_0064),
            (0x088, 0x0064_0064),
            (0x08C, 0x0064_0064),
            (0x090, 0x0020_0408),
            (0x094, 0x0002_0202),
            (0x098, 0x0F02_0202),
            (0x09C, 0x0F02_0202),
            (0x0E0, 0x0190_012C),
            (0x134, 0x0000_0C00),
            (0x138, 0x000C_0C00),
            (0x13C, 0x0000_0C00),
            (0x15C, 0x8888_888F),
            (0x160, 0x0000_0000),
            (0x170, 0x000A_0C60),
        ] {
            wr(off, val);
        }

        let mut ctrl = Self {
            _phy: phy,
            own_addr,
            slot: rd(O_EVTPROG) & 0x0F,
            rx_desc: 0,
            rx_empty: N_RX_DESC - 1,
            connected: false,
            role: BleRole::Peripheral,
            cs: EM_CS1,
            // 12 x 1.25 ms = 15.0 ms -> zero-disconnect full-duplex multi-PDU schedule (~315 kbps UDP / ~262 kbps TCP, ~55 ms RTT).
            interval: 12,
            hop: 7,
            aa: 0x5065_5372,
            crcinit: 0x0055_AA33,
            chmap: FULL_CHMAP_37,
            csa2: true,
            csa1_unmapped: 0,
            ch_miss: [0; 37],
            pending_afh: None,
            pending_phy: None,
            active_phy: BleLinkPhy::Le1M,
            target_phy: BleLinkPhy::Le2M,
            phy_switch_counter: 0,
            entry_half_us: 0,
            next_t: 0,
            next_fine: 0x0270,
            dur_us: US_DUR_STEADY,
            counter: 0,
            synced: false,
            q_head: 0,
            q_n: 0,
            q_com: 0,
            q_act: 0,
            q_len: [0; TXQ_N],
            txbuf_slot: 0,
            miss_run: 0,
            events: 0,
            rx_events: 0,
            tx_acked: 0,
            rx_pdus: 0,
            last_rssi: -90,
            dbg_scan_rx: 0,
            dbg_magic_rx: 0,
            dbg_init_ok: 0,
            dbg_ci_rx: 0,
            dbg_adv_st: 0,
            disc_round: 0,
        };
        ctrl.init_rx_ring();
        Ok(ctrl)
    }

    /// Returns `true` when an active hardware BLE connection is running.
    #[must_use]
    pub const fn is_connected(&self) -> bool {
        self.connected
    }

    /// Returns the active role (`Central` or `Peripheral`).
    #[must_use]
    pub const fn role(&self) -> BleRole {
        self.role
    }

    /// Returns free TX PDU slots available in the hardware TX ring (`0..=14`).
    #[must_use]
    pub const fn tx_free_slots(&self) -> usize {
        if !self.connected {
            return 0;
        }
        TXQ_MAX_ENQUEUE.saturating_sub(self.q_n)
    }

    /// Number of currently enabled BLE data channels in the active AFH channel map (`1..=37`).
    #[must_use]
    pub fn active_channel_count(&self) -> u8 {
        count_chmap_bits(&self.chmap) as u8
    }

    /// True if the hardware link is currently running on LE 2M PHY (`2 Mbps` GFSK).
    #[must_use]
    pub const fn is_2m_phy(&self) -> bool {
        matches!(self.active_phy, BleLinkPhy::Le2M)
    }

    /// Returns the currently active hardware PHY (`Le1M`, `Le2M`, `LeCodedS2`, or `LeCodedS8`).
    #[must_use]
    pub const fn active_phy(&self) -> BleLinkPhy {
        self.active_phy
    }

    /// Returns the PHY that TX packetization should size PDUs for: returns the pending Coded PHY
    /// (`S=2` or `S=8`) as soon as a switch is scheduled so Core 1 shrinks fragments before the instant.
    #[must_use]
    pub const fn effective_tx_phy(&self) -> BleLinkPhy {
        match self.pending_phy {
            Some((p @ (BleLinkPhy::LeCodedS2 | BleLinkPhy::LeCodedS8), _, _)) => p,
            _ => self.active_phy,
        }
    }

    /// Computes a future connection-event instant guaranteed to leave >= 12 events of retry
    /// headroom after every currently queued TX PDU drains (even at 1 PDU/event on Coded PHYs).
    #[inline]
    fn ctrl_instant(&self, extra_events: u16) -> u16 {
        let min_drain = (self.q_n as u16).saturating_add(1);
        self.counter
            .wrapping_add(min_drain.saturating_add(12).saturating_add(extra_events))
    }

    /// Requests a synchronized hardware PHY switch (`LL_PHY_UPDATE_IND`, opcode `0x18`)
    /// to `phy` (`1M`, `2M`, `Coded S=2`, or `Coded S=8`).
    ///
    /// On the Central side while connected, enqueues an `LL_PHY_UPDATE_IND` control PDU
    /// into the reserved LL-control capacity with an instant derived from current TX queue
    /// depth so both ends switch `CS + 0x04` on the exact same event even under Coded TX load.
    pub fn request_phy(&mut self, phy: BleLinkPhy) -> bool {
        self.target_phy = phy;
        if !self.connected || self.role != BleRole::Central || self.pending_phy.is_some() {
            return false;
        }
        if self.active_phy == phy {
            return true;
        }
        let instant = self.ctrl_instant(0);
        let code = phy.wire_code();
        let mut pdu = [0u8; 5];
        pdu[0] = 0x18; // LL_PHY_UPDATE_IND
        pdu[1] = code;
        pdu[2] = code;
        pdu[3..5].copy_from_slice(&instant.to_le_bytes());
        if self.enqueue_pdu_llid(0x0003, &pdu) {
            let ack_target = self.tx_acked.wrapping_add(self.q_n as u32);
            self.pending_phy = Some((phy, instant, ack_target));
            true
        } else {
            false
        }
    }

    /// Applies ESP32-S3's RW-BLE Coded PHY hardware ECO register (`0x6003_132C + 4 * link_id`,
    /// decoded from `r_lld_con_evt_start_cbk_eco`): sets bits `[3:0]=0xE` and `bit 29=1` for
    /// `LeCodedS2`/`LeCodedS8`, and clears them for `Le1M`/`Le2M`.
    fn apply_phy_hw(&mut self, phy: BleLinkPhy) {
        em_w16(self.cs + 0x04, phy.cs_word());
        let link_id = usize::from(self.role == BleRole::Peripheral);
        let reg_off = 0x32C + 4 * link_id;
        let cur = rd(reg_off) & !0x2000_000F;
        let coded_bits = match phy {
            BleLinkPhy::LeCodedS2 | BleLinkPhy::LeCodedS8 => 0x2000_000E,
            BleLinkPhy::Le1M | BleLinkPhy::Le2M => 0,
        };
        wr(reg_off, cur | coded_bits);
        self.active_phy = phy;
    }

    fn on_disconnect(&mut self) {
        self.connected = false;
        self.apply_phy_hw(BleLinkPhy::Le1M);
        self.pending_phy = None;
        self.pending_afh = None;
        self.chmap = FULL_CHMAP_37;
        self.ch_miss = [0; 37];
        self.init_rx_ring();
    }

    fn init_rx_ring(&mut self) {
        const NEXT: [u16; N_RX_DESC] = [
            0x1014, 0x1028, 0x103C, 0x1050, 0x1064, 0x1078, 0x108C, 0x10A0, 0x10B4, 0x1000,
        ];
        for (k, &next) in NEXT.iter().enumerate() {
            let d = EM_DESCLIST + k * 0x14;
            em_zero(d, 0x14);
            em_w16(d, if k == 9 { 0x9000 } else { next });
            em_w16(d + 2, 0x8000);
            em_w16(
                d + 0x12,
                if k < N_RX_BUF {
                    (EM_RXBUF + k * 0x400 + 5) as u16
                } else {
                    0
                },
            );
        }
        em_publish();
        wr(O_RXDESCPTR, EM_DESCLIST as u32);
        self.rx_desc = 0;
        self.rx_empty = N_RX_DESC - 1;
    }

    fn drain_rx_raw(&mut self, mut on_pkt: impl FnMut(u16, u16, u32, u16, &[u8])) -> usize {
        let _ = rd(O_INTSTAT);
        wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
        wr(O_INTACK, INT_RX);
        let mut count = 0usize;
        let mut scratch = [0u8; 256];
        for _ in 0..N_RX_DESC {
            let d = EM_DESCLIST + self.rx_desc * 0x14;
            let own = em_r16(d + 2);
            let ptr = em_r16(d + 0x12) as usize;
            if (own & 0x8000) != 0 || ptr == 0 {
                break;
            }
            let hdr = em_r16(d + 4);
            let chrssi = em_r16(d + 6);
            let rx_hs = u32::from(em_r16(d + 8)) | (u32::from(em_r16(d + 10)) << 16);
            let rx_fine = em_r16(d + 12) & 0x03FF;
            let len = usize::from((hdr >> 8) as u8);
            self.last_rssi = (chrssi & 0xFF) as i8;
            // Ignore only miss-marker (bit 0) and bad-CRC (bit 3) per esp-open-radio E98b/ctrl.c.
            let ok = (own & 0x0009) == 0;
            if ok && ptr + len <= EM_BYTES {
                em_copy_out(ptr, &mut scratch[..len]);
                on_pkt(hdr, chrssi, rx_hs, rx_fine, &scratch[..len]);
                count += 1;
            }
            // Recycle descriptor & buffer onto the previous chain end.
            em_w16(d + 0x12, 0);
            em_w16(d, em_r16(d) | 0x8000);
            em_w16(d + 2, 0x9000);
            let e = EM_DESCLIST + self.rx_empty * 0x14;
            em_w16(e + 0x12, ptr as u16);
            em_w16(e, em_r16(e) & 0x7FFF);
            self.rx_empty = self.rx_desc;
            self.rx_desc = (self.rx_desc + 1) % N_RX_DESC;
        }
        em_publish();
        for k in 0..4 {
            wr(
                O_PREFETCH,
                if k != 0 { 0x4000_0000 } else { rd(O_PREFETCH) },
            );
        }
        count
    }

    fn wait_int(mask: u32, timeout_us: u64) -> bool {
        let t0 = Instant::now();
        let limit = Duration::from_micros(timeout_us);
        while (rd(O_INTRAWSTAT) & mask) == 0 {
            if t0.elapsed() >= limit {
                return false;
            }
        }
        true
    }

    /// Runs one symmetric peer-discovery round: scans briefly for `"ESPRWBLE"`; if a peer
    /// with a lower MAC is seen, initiates a `15 ms` connection as `Central`; otherwise
    /// advertises `"ESPRWBLE"` to accept a connection as `Peripheral`.
    pub fn auto_discover_step(&mut self, budget_ms: u64) -> bool {
        // Stagger scan vs advertise windows using own MAC + round counter so two boards
        // booting simultaneously never stay in phase lockstep.
        self.disc_round = self.disc_round.wrapping_add(1);
        let bias = u64::from(
            (self.own_addr[5] ^ self.own_addr[4]).wrapping_add(self.disc_round as u8) & 0x07,
        );
        let scan_ms = 70 + bias * 25;
        let adv_ms = budget_ms.saturating_sub(scan_ms / 2).max(120);
        if let Some(peer) = self.scan_for_magic(scan_ms) {
            if self.own_addr > peer {
                return self.initiate_to_peer(peer, 300);
            }
            // Lower MAC: advertise immediately so the higher-MAC peer can initiate right away.
            return self.peripheral_advertise_step(450);
        }
        self.peripheral_advertise_step(adv_ms)
    }

    /// Runs one discovery round (`advertise` if `is_peripheral`, or `scan + initiate` if
    /// `is_central`) for up to `budget_ms`. Returns `true` once a hardware BLE connection is live!
    pub fn discover_step(
        &mut self,
        act_as_central: bool,
        peer_hint: Option<[u8; 6]>,
        budget_ms: u64,
    ) -> bool {
        if act_as_central {
            self.central_discover_and_connect(peer_hint, budget_ms)
        } else {
            self.peripheral_advertise_step(budget_ms)
        }
    }

    #[allow(clippy::too_many_lines)]
    fn peripheral_advertise_step(&mut self, budget_ms: u64) -> bool {
        const ET_ADV: [u8; 16] = [
            0x02, 0x28, 0, 0, 0, 0, 0x70, 0x02, 0x00, 0x02, 0xF7, 0x0A, 0x00, 0x0C, 0x00, 0x0F,
        ];
        const CS0_ADV: [u8; 0x34] = [
            0x04, 0x04, 0x00, 0x08, 0x00, 0x00, 0, 0, 0, 0, 0, 0, 0xD6, 0xBE, 0x89, 0x8E, 0x55,
            0x55, 0x55, 0x00, 0x00, 0x00, 0x27, 0x80, 0x0B, 0x00, 0x00, 0x00, 0x00, 0x14, 0x00,
            0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];

        for s in 0..16 {
            em_w8(EM_ET + s * 16, 0x18);
            em_w8(EM_ET + s * 16 + 1, 0x00);
        }
        for n in 0..12 {
            em_w16(EM_CS0 + n * 0x5A + 2, n as u16);
        }
        em_copy_in(EM_CS0, &CS0_ADV);
        for i in 0..40 {
            em_w8(EM_CHANNEL + i, (2 * i) as u8);
        }
        for i in 0..6 {
            em_w8(EM_CS0 + 6 + i, self.own_addr[5 - i]);
        }
        // ADV_IND with ChSel=1 (`0x20`), len = 6 (AdvA) + 8 (magic) = 14.
        let hdr = 0x0020u16 | (14u16 << 8);
        em_w16(EM_TXDESC_ADV, EM_TXDESC_ADV2 as u16);
        em_w16(EM_TXDESC_ADV + 2, hdr);
        em_w16(EM_TXDESC_ADV + 4, EM_PAYLOAD_ADV as u16);
        em_w16(EM_TXDESC_ADV + 0x0A, 0x0D00);
        em_w16(EM_TXDESC_ADV2, EM_TXDESC_ADV as u16);
        em_w16(EM_TXDESC_ADV2 + 2, 0x0004 | (6u16 << 8));
        em_w16(EM_TXDESC_ADV2 + 4, EM_SRPAY_ADV as u16);
        em_w16(EM_TXDESC_ADV2 + 0x0A, 0x0D00);
        em_zero(EM_PAYLOAD_ADV, 32);
        em_copy_in(EM_PAYLOAD_ADV, ADV_MAGIC);
        em_zero(EM_SRPAY_ADV, 32);
        em_publish();
        self.slot = rd(O_EVTPROG) & 0x0F;

        let t_end = Instant::now() + Duration::from_millis(budget_ms);
        let mut fire_hs = now_hs().wrapping_add(16) & BASETIME_MASK;
        while Instant::now() < t_end {
            wr(O_EVTNEXT, fire_hs);
            wr(O_EVTNEXTCFG, 0x0270);
            wr(O_INTACK, INT_EVT | INT_EVTEND);
            wr(O_INTACK2, 0x800);
            wr(O_INTCNTL, rd(O_INTCNTL) | INT_EVT);

            if !Self::wait_int(INT_EVT, 40_000) {
                fire_hs = now_hs().wrapping_add(16) & BASETIME_MASK;
                continue;
            }
            let _ = rd(O_INTSTAT);
            wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
            wr(O_INTACK, INT_EVT | INT_EVTEND);
            let cntl = rd(O_INTCNTL) & !INT_EVT;
            wr(O_INTCNTL, cntl);
            wr(O_INTACK2, 0x800);
            let _ = now_hs();
            for _ in 0..3 {
                wr(O_PREFETCH, 0x0D);
                let _ = rd(O_PREFETCH);
            }
            wr(O_PREFETCH, 0x4000_000D);

            self.slot = (self.slot + 1) & 0x0F;
            let t_start = fire_hs.wrapping_add(3) & BASETIME_MASK;
            let off = EM_ET + (self.slot as usize) * 16;
            em_w16(off + 2, (t_start & 0xFFFF) as u16);
            em_w16(off + 4, ((t_start >> 16) & 0x0FFF) as u16);
            for k in (6..16).step_by(2) {
                em_w16(off + k, u16::from_le_bytes([ET_ADV[k], ET_ADV[k + 1]]));
            }
            em_w16(off + 6, 0x0270);
            em_w16(off + 8, (EM_CS0 / 2) as u16);
            em_w16(off, u16::from_le_bytes([ET_ADV[0], ET_ADV[1]]));
            em_publish();
            let _ = now_hs();
            wr(O_EVTPROG, self.slot | 0x8000_0000);
            let _ = now_hs();
            wr(O_INTCNTL, cntl);
            wr(O_INTACK2, 0x800);

            let _ = Self::wait_int(INT_EVTEND, 10_000);
            wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
            wr(O_INTACK, INT_EVTEND);
            self.dbg_adv_st = em_r8(EM_ET + (self.slot as usize) * 16);

            let mut conn_ind: Option<(u8, u32, u16, [u8; 34])> = None;
            let mut saw_ci = false;
            self.drain_rx_raw(|hdr, _chrssi, rx_hs, rx_fine, body| {
                let pdu_type = (hdr & 0x0F) as u8;
                if pdu_type == 5 && body.len() >= 34 {
                    saw_ci = true;
                    let mut p = [0u8; 34];
                    p.copy_from_slice(&body[..34]);
                    conn_ind = Some(((hdr & 0xFF) as u8, rx_hs, rx_fine, p));
                }
            });
            if saw_ci {
                self.dbg_ci_rx = self.dbg_ci_rx.wrapping_add(1);
            }
            if let Some((hdr_lo, rx_hs, rx_fine, payload)) = conn_ind
                && self.start_peripheral_conn(&payload, hdr_lo, rx_hs, rx_fine)
            {
                return true;
            }
            // Advertise every ~25 ms (80 half-slots) for fast connect.
            fire_hs = fire_hs.wrapping_add(80) & BASETIME_MASK;
        }
        false
    }

    fn central_discover_and_connect(&mut self, peer_hint: Option<[u8; 6]>, budget_ms: u64) -> bool {
        let peer = if let Some(p) = peer_hint {
            p
        } else {
            let Some(found) = self.scan_for_magic(budget_ms / 2) else {
                return false;
            };
            found
        };
        self.initiate_to_peer(peer, budget_ms / 2)
    }

    fn scan_for_magic(&mut self, budget_ms: u64) -> Option<[u8; 6]> {
        self.program_scan_or_init(false, [0; 6], &[0; 22], 20_000);
        let t_end = Instant::now() + Duration::from_millis(budget_ms);
        let mut fire_hs = now_hs().wrapping_add(8) & BASETIME_MASK;
        while Instant::now() < t_end {
            self.arm_scan_fire(fire_hs, false, 20_000);
            let _ = Self::wait_int(INT_EVTEND, 25_000);
            let mut found: Option<[u8; 6]> = None;
            let n_rx = self.drain_rx_raw(|hdr, _chrssi, _hs, _fine, body| {
                let pdu_type = (hdr & 0x0F) as u8;
                if pdu_type == 0 && body.len() >= 6 + ADV_MAGIC.len() && &body[6..14] == ADV_MAGIC {
                    let mut addr = [0u8; 6];
                    for i in 0..6 {
                        addr[i] = body[5 - i];
                    }
                    found = Some(addr);
                }
            });
            self.dbg_scan_rx = self.dbg_scan_rx.wrapping_add(n_rx as u32);
            Self::end_scan_window(false);
            if found.is_some() {
                self.dbg_magic_rx = self.dbg_magic_rx.wrapping_add(1);
                return found;
            }
            fire_hs = now_hs().wrapping_add(6) & BASETIME_MASK;
        }
        None
    }

    fn initiate_to_peer(&mut self, peer: [u8; 6], budget_ms: u64) -> bool {
        // Reset to all 37 standard BLE data channels on each new connection; dynamic AFH prunes noisy ones automatically.
        self.chmap = FULL_CHMAP_37;
        // Build 22-byte LLData: AA, CRCInit, WinSize=2 (2.5 ms), WinOffset=2, Interval=12 (15 ms),
        // Latency=0, Timeout=100 (1.0 s), ChMap (all 37 channels), Hop=7 | SCA=0.
        let mut ll = [0u8; 22];
        ll[0..4].copy_from_slice(&self.aa.to_le_bytes());
        ll[4..7].copy_from_slice(&self.crcinit.to_le_bytes()[..3]);
        ll[7] = 2; // WinSize = 2.5 ms
        ll[8..10].copy_from_slice(&2u16.to_le_bytes()); // WinOffset
        ll[10..12].copy_from_slice(&self.interval.to_le_bytes()); // 12 = 15 ms
        ll[12..14].copy_from_slice(&0u16.to_le_bytes()); // Latency = 0
        ll[14..16].copy_from_slice(&100u16.to_le_bytes()); // Supervision timeout = 1.0 s
        ll[16..21].copy_from_slice(&self.chmap);
        ll[21] = self.hop & 0x1F;

        self.program_scan_or_init(true, peer, &ll, 30_000);
        let t_end = Instant::now() + Duration::from_millis(budget_ms);
        let mut fire_hs = now_hs().wrapping_add(8) & BASETIME_MASK;
        while Instant::now() < t_end {
            self.arm_scan_fire(fire_hs, true, 30_000);
            let _ = Self::wait_int(INT_EVTEND, 35_000);
            let mut connected_adv: Option<(u32, u16, u8)> = None;
            self.drain_rx_raw(|hdr, _chrssi, rx_hs, rx_fine, body| {
                let pdu_type = (hdr & 0x0F) as u8;
                if pdu_type == 0 && body.len() >= 6 {
                    let mut addr = [0u8; 6];
                    for i in 0..6 {
                        addr[i] = body[5 - i];
                    }
                    if addr == peer {
                        connected_adv = Some((rx_hs, rx_fine, (hdr >> 8) as u8));
                    }
                }
            });
            // Hardware sets bit 15 (`0x8000`) on `EM_TXDESC_ADV` when CONNECT_IND went on air (E165).
            let ci_sent = (em_r16(EM_TXDESC_ADV) & 0x8000) != 0;
            let st = em_r8(EM_ET + (self.slot as usize) * 16);
            self.dbg_adv_st = st;
            if let Some((adv_hs, adv_fine, adv_len)) = connected_adv
                && ci_sent
                && self.start_central_conn(&ll, adv_hs, adv_fine, adv_len)
            {
                self.dbg_init_ok = self.dbg_init_ok.wrapping_add(1);
                return true;
            }
            Self::end_scan_window(true);
            fire_hs = now_hs().wrapping_add(6) & BASETIME_MASK;
        }
        false
    }

    fn program_scan_or_init(&mut self, init: bool, peer: [u8; 6], lldata: &[u8; 22], _win_us: u16) {
        for s in 0..16 {
            em_w8(EM_ET + s * 16, 0x18);
            em_w8(EM_ET + s * 16 + 1, 0x00);
        }
        for n in 0..12 {
            em_w16(EM_CS0 + n * 0x5A + 2, n as u16);
        }
        em_zero(EM_CS0, 0x5A);
        for i in 0..40 {
            em_w8(EM_CHANNEL + i, (2 * i) as u8);
        }
        em_w16(EM_CS0 + 0x0C, 0xBED6);
        em_w16(EM_CS0 + 0x0E, 0x8E89);
        em_w16(EM_CS0 + 0x10, 0x5555);
        em_w16(EM_CS0 + 0x12, 0x0055);
        em_w16(EM_CS0 + 0x46, 0);
        em_w16(EM_CS0 + 0x14, 0);
        em_w16(EM_CS0 + 0x16, 0x8027);
        em_w16(EM_CS0 + 0x28, 0);
        em_w16(EM_CS0 + 0x2A, 0);
        em_w16(EM_CS0 + 0x02, 0x0800);
        for i in 0..6 {
            em_w8(EM_CS0 + 6 + i, self.own_addr[5 - i]);
        }
        let txd_ptr = if init { EM_TXDESC_ADV as u16 } else { 0 };
        em_w16(EM_CS0 + 0x1C, txd_ptr);
        em_w16(EM_CS0 + 0x34, txd_ptr);
        em_w16(EM_CS0 + 0x18, 0);
        em_w16(EM_CS0 + 0x18, 0x000B);
        em_w16(EM_CS0, 0x0228);
        em_w16(EM_CS0 + 0x04, 0x1000);
        em_w16(EM_CS0 + 0x20, 0x0010);
        em_w16(EM_CS0 + 0x1A, 0x8010);
        if init {
            let ival = u16::from_le_bytes([lldata[10], lldata[11]]);
            em_w16(EM_CS0, 0x060E);
            em_w16(EM_CS0 + 0x04, 0x2000);
            em_w16(EM_CS0 + 0x20, 0x0030);
            em_w16(EM_CS0 + 0x22, ival);
            em_w16(EM_CS0 + 0x1A, 0x8030);
            em_w16(EM_CS0 + 0x1E, 0x0002);
            for i in 0..6 {
                em_w8(EM_CS0 + 0x2C + i, peer[5 - i]);
            }
            em_w16(EM_CS0 + 0x32, 0);
            em_w16(EM_CS0 + 0x36, 0x0002);
            em_w16(EM_CS0 + 0x38, ival);
            em_w16(EM_CS0 + 0x3A, 0x0002);
            em_w16(EM_CS0 + 0x3C, ival);
            em_zero(EM_TXDESC_ADV, 16);
            em_w16(EM_TXDESC_ADV + 2, 0x2225); // CONNECT_IND, ChSel=1, len=34
            em_w16(EM_TXDESC_ADV + 4, EM_LLDATA as u16);
            em_copy_in(EM_LLDATA, lldata);
        }
        self.init_rx_ring();
        wr(0x124, 0x0001_0001);
        wr(0x364, rd(0x364));
        self.slot = rd(O_EVTPROG) & 0x0F;
    }

    fn arm_scan_fire(&mut self, fire_hs: u32, init: bool, win_us: u16) {
        wr(O_EVTNEXT, fire_hs);
        wr(O_EVTNEXTCFG, 0x0270);
        wr(O_INTACK, INT_EVT | INT_EVTEND);
        wr(O_INTACK2, 0x800);
        wr(O_INTCNTL, rd(O_INTCNTL) | INT_EVT);
        let _ = Self::wait_int(INT_EVT, 15_000);

        let _ = rd(O_INTSTAT);
        wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
        wr(O_INTACK, INT_EVT);
        let cntl = rd(O_INTCNTL) & !INT_EVT;
        wr(O_INTCNTL, cntl);
        wr(O_INTACK2, 0x800);

        em_w16(EM_CS0 + 0x14, 0);
        let cs0_w0 = if init { 0x060E } else { 0x0208 };
        em_w16(EM_CS0, cs0_w0);
        em_w16(EM_CS0, cs0_w0);
        em_w16(EM_CS0 + 0x18, 0x000B);

        self.slot = (self.slot + 1) & 0x0F;
        let t_start = now_hs().wrapping_add(2) & BASETIME_MASK;
        let off = EM_ET + (self.slot as usize) * 16;
        em_w16(off + 2, (t_start & 0xFFFF) as u16);
        em_w16(off + 4, ((t_start >> 16) & 0x0FFF) as u16);
        em_w16(off + 6, 0x0270);
        em_w16(off + 8, (EM_CS0 / 2) as u16);
        em_w16(off + 10, win_us);
        em_w16(off + 12, 0x0C00);
        em_w16(off + 14, 0x0F00);
        em_w16(off, if init { 0x5002 } else { 0x2802 });
        em_publish();
        let _ = now_hs();
        wr(O_EVTPROG, self.slot | 0x8000_0000);
        wr(O_INTCNTL, cntl);
        wr(O_INTACK2, 0x800);
        let _ = rd(O_EVTHANDSHAKE);
    }

    fn end_scan_window(init: bool) {
        let _ = rd(O_INTSTAT);
        wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
        wr(O_INTACK, INT_EVTEND);
        let _ = em_r16(EM_CS0 + 0x18);
        let _ = em_r16(EM_DESCLIST);
        em_w16(EM_CS0 + 0x04, if init { 0x2000 } else { 0x1000 });
        em_w16(EM_CS0 + 0x20, if init { 0x0030 } else { 0x0010 });
        em_w16(EM_CS0 + 0x1A, if init { 0x8030 } else { 0x8010 });
        em_w16(EM_CS0 + 0x46, 0);
        em_w16(EM_CS0 + 0x14, 0);
        em_w16(EM_CS0, em_r16(EM_CS0));
        em_publish();
    }

    fn set_entry_time(&mut self, t_half_us: u64) {
        let t = t_half_us % (HS_WRAP * FINE_PER_HS);
        self.entry_half_us = t;
        self.next_t = (t / FINE_PER_HS) as u32;
        self.next_fine = (624 - (t % FINE_PER_HS)) as u16;
    }

    fn arm_conn(&self) {
        wr(O_EVTNEXT, self.next_t.wrapping_sub(3) & BASETIME_MASK);
        wr(O_EVTNEXTCFG, u32::from(self.next_fine));
        wr(O_INTACK, INT_EVT);
        wr(O_INTACK2, 0x800);
        wr(O_INTCNTL, rd(O_INTCNTL) | INT_EVT);
    }

    fn reset_tx_ring(&mut self) {
        for i in 0..TXQ_N {
            let next = txd((i + 1) % TXQ_N) as u16;
            em_w16(txd(i), 0x8000 | next);
            em_w16(txd(i) + 2, 0);
            em_w16(txd(i) + 4, 0);
        }
        em_w16(self.cs + 0x1C, txd(0) as u16);
        self.q_head = 0;
        self.q_n = 0;
        self.q_com = 0;
        self.q_act = 0;
        self.txbuf_slot = 0;
    }

    fn start_peripheral_conn(
        &mut self,
        payload: &[u8; 34],
        hdr_lo: u8,
        rx_hs: u32,
        rx_fine: u16,
    ) -> bool {
        let ll = &payload[12..34];
        let aa = u32::from_le_bytes([ll[0], ll[1], ll[2], ll[3]]);
        let crcinit = u32::from_le_bytes([ll[4], ll[5], ll[6], 0]);
        let winsize = ll[7];
        let winoffset = u16::from_le_bytes([ll[8], ll[9]]);
        let interval = u16::from_le_bytes([ll[10], ll[11]]);
        let hop = ll[21] & 0x1F;
        if interval < 6 || winoffset > interval || hop < 5 {
            return false;
        }
        self.role = BleRole::Peripheral;
        self.cs = EM_CS1;
        self.aa = aa;
        self.crcinit = crcinit;
        self.interval = interval;
        self.hop = hop;
        self.chmap.copy_from_slice(&ll[16..21]);
        self.csa1_unmapped = 0;
        self.ch_miss = [0; 37];
        self.pending_afh = None;
        self.pending_phy = None;
        self.phy_switch_counter = 0;
        self.counter = 0;
        self.synced = false;
        self.miss_run = 0;
        self.events = 0;
        self.rx_events = 0;

        let csa1 = (hdr_lo & 0x20) == 0;
        self.csa2 = !csa1;
        let twoint = 2u16.wrapping_mul(interval).wrapping_sub(4);
        em_w16(self.cs, 0x0003);
        self.apply_phy_hw(BleLinkPhy::Le1M);
        em_w16(self.cs + 0x02, 0x0801);
        em_w16(self.cs + 0x0C, aa as u16);
        em_w16(self.cs + 0x0E, (aa >> 16) as u16);
        em_w16(self.cs + 0x10, crcinit as u16);
        em_w16(self.cs + 0x12, (crcinit >> 16) as u16);
        em_w16(
            self.cs + 0x16,
            if csa1 {
                0x8000 | (u16::from(hop) << 8)
            } else {
                0xCE00
            },
        );
        em_w16(self.cs + 0x18, 0x0000);
        em_w16(self.cs + 0x18, 0x000B);
        em_w16(self.cs + 0x20, twoint);
        em_w16(self.cs + 0x1E, twoint);
        em_w16(self.cs + 0x28, BLE_MAX_PDU as u16);
        em_w16(self.cs + 0x2A, 0x0000);
        em_w16(self.cs + 0x1A, 0x001E);
        em_w16(self.cs + 0x22, u16::from_le_bytes([ll[16], ll[17]]));
        em_w16(self.cs + 0x24, u16::from_le_bytes([ll[18], ll[19]]));
        em_w16(self.cs + 0x26, u16::from(ll[20]) | (u16::from(hop) << 8));
        self.reset_tx_ring();
        em_w16(self.cs + 0x50, 0x0000);
        em_publish();

        let rx = half_us(rx_hs, rx_fine);
        let window = rx + 2 * (US_CONNECT_IND_TAIL + 1_250 * (1 + u64::from(winoffset)));
        self.set_entry_time(window - 2 * US_ENTRY_BEFORE_WINDOW);
        self.dur_us = US_DUR_STEADY + 1_250u16 * u16::from(winsize) - 25;

        let Some(now) = time_now() else {
            return false;
        };
        let lead = self.next_t.wrapping_sub(3).wrapping_sub(now.halfslot) & BASETIME_MASK;
        if lead > (1 << 20) || (lead == 0 && now.fine <= self.next_fine) {
            return false;
        }
        wr(O_INTACK, INT_CONN);
        wr(O_INTACK2, INT_CONN);
        wr(O_INTCNTL, rd(O_INTCNTL) | INT_CONN);
        self.arm_conn();
        self.connected = true;
        true
    }

    fn start_central_conn(
        &mut self,
        ll: &[u8; 22],
        adv_hs: u32,
        adv_fine: u16,
        adv_len: u8,
    ) -> bool {
        let winoffset = em_r16(EM_CS0 + 0x44);
        let winsize = ll[7];
        self.role = BleRole::Central;
        self.cs = EM_CS0;
        self.csa2 = true;
        self.csa1_unmapped = 0;
        self.ch_miss = [0; 37];
        self.pending_afh = None;
        self.pending_phy = None;
        self.active_phy = BleLinkPhy::Le1M;
        self.phy_switch_counter = 0;
        self.counter = 0;
        self.synced = false;
        self.miss_run = 0;
        self.events = 0;
        self.rx_events = 0;

        let t = half_us(adv_hs, adv_fine)
            + 2 * (8 * (2 + u64::from(adv_len) + 3) + 150 + 40 + US_CONNECT_IND_TAIL)
            + 2 * 1_250 * (1 + u64::from(winoffset))
            + 1_250 * u64::from(winsize);
        self.set_entry_time(((t + 624) / FINE_PER_HS) * FINE_PER_HS);
        self.dur_us = 0x04E2;

        let Some(now) = time_now() else {
            return false;
        };
        let lead = self.next_t.wrapping_sub(3).wrapping_sub(now.halfslot) & BASETIME_MASK;
        if !(2..=(1 << 20)).contains(&lead) {
            return false;
        }
        let twoint = 2u16.wrapping_mul(self.interval).wrapping_sub(4);
        em_w16(self.cs, 0x0002);
        self.apply_phy_hw(BleLinkPhy::Le1M);
        em_w16(self.cs + 0x0C, self.aa as u16);
        em_w16(self.cs + 0x0E, (self.aa >> 16) as u16);
        em_w16(self.cs + 0x10, self.crcinit as u16);
        em_w16(self.cs + 0x12, (self.crcinit >> 16) as u16);
        em_w16(self.cs + 0x16, 0xCA00);
        em_w16(self.cs + 0x1A, 0x001E);
        em_w16(self.cs + 0x1E, twoint);
        em_w16(self.cs + 0x20, twoint);
        em_w16(self.cs + 0x22, u16::from_le_bytes([ll[16], ll[17]]));
        em_w16(self.cs + 0x24, u16::from_le_bytes([ll[18], ll[19]]));
        em_w16(
            self.cs + 0x26,
            u16::from(ll[20]) | (u16::from(self.hop) << 8),
        );
        em_w16(self.cs + 0x28, BLE_MAX_PDU as u16);
        em_w16(self.cs + 0x56, 0x0101);
        self.reset_tx_ring();
        em_w16(self.cs + 0x50, 0x0000);
        em_publish();
        self.slot = rd(O_EVTPROG) & 0x0F;
        wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
        wr(O_INTACK, INT_EVTEND);
        self.arm_conn();
        self.connected = true;
        true
    }

    fn enqueue_pdu_llid(&mut self, llid: u16, payload: &[u8]) -> bool {
        // Reserve slot 15 (`TXQ_N - 1`) strictly for LL control PDUs (`LLID = 3`) so PHY and
        // AFH updates can always enqueue even when data PDUs saturate `TXQ_MAX_ENQUEUE` (14).
        let cap = if (llid & 0x03) == 3 {
            TXQ_N - 1
        } else {
            TXQ_MAX_ENQUEUE
        };
        if !self.connected || payload.is_empty() || payload.len() > BLE_MAX_PDU || self.q_n >= cap {
            return false;
        }
        let buf = EM_TXBUF + self.txbuf_slot * EM_TXBUF_STRIDE;
        self.txbuf_slot = (self.txbuf_slot + 1) % EM_TXBUF_SLOTS;
        let idx = (self.q_head + self.q_n) % TXQ_N;
        self.q_len[idx] = payload.len() as u8;
        em_copy_in(buf, payload);

        let desc = txd(idx);
        em_w16(desc + 2, ((payload.len() as u16) << 8) | (llid & 0x03));
        em_w16(desc + 4, buf as u16);
        self.q_n += 1;
        true
    }

    /// Enqueues one data-channel PDU (`1..=251 B`) into the hardware TX descriptor ring.
    pub fn enqueue_tx_pdu(&mut self, payload: &[u8]) -> bool {
        self.enqueue_pdu_llid(0x0002, payload)
    }

    /// Runs one scheduled hardware connection event (`15 ms` period), pumping queued TX PDUs
    /// onto the air and delivering every hardware-CRC-verified RX data PDU via `on_rx`.
    /// Returns `false` if the link timed out (caller should re-enter discovery).
    #[allow(clippy::too_many_lines)]
    pub fn step_conn_event(&mut self, mut on_rx: impl FnMut(&[u8])) -> bool {
        if !self.connected {
            return false;
        }
        let interval_us = u32::from(self.interval) * 1_250;
        if !Self::wait_int(INT_EVT, u64::from(interval_us) + 25_000) {
            self.on_disconnect();
            return false;
        }

        // 1. Timer-fire handshake + announce as many queued PDUs as fit inside this 15 ms event.
        let _ = rd(O_INTSTAT);
        wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
        wr(O_INTACK, INT_EVT);
        let cntl = rd(O_INTCNTL) & !INT_EVT;
        wr(O_INTCNTL, cntl);
        wr(O_INTACK2, 0x800);

        // Apply any scheduled dynamic AFH channel-map update at its exact connection instant,
        // ONLY if the peer has ACKed `LL_CHANNEL_MAP_IND` (on Central `ack_target != 0`).
        if let Some((new_map, instant, ack_target)) = self.pending_afh
            && instant.wrapping_sub(self.counter).cast_signed() <= 0
        {
            self.pending_afh = None;
            if self.counter == instant
                && (ack_target == 0 || self.tx_acked.wrapping_sub(ack_target) < 0x8000_0000)
            {
                self.chmap = new_map;
                em_w16(self.cs + 0x22, u16::from_le_bytes([new_map[0], new_map[1]]));
                em_w16(self.cs + 0x24, u16::from_le_bytes([new_map[2], new_map[3]]));
                em_w16(
                    self.cs + 0x26,
                    u16::from(new_map[4]) | (u16::from(self.hop) << 8),
                );
            }
        }

        // Apply any scheduled synchronized `LL_PHY_UPDATE_IND` (`1M`, `2M`, `Coded S=2`, `Coded S=8`),
        // ONLY if the peer has ACKed `LL_PHY_UPDATE_IND` (on Central `ack_target != 0`).
        if let Some((new_phy, instant, ack_target)) = self.pending_phy
            && instant.wrapping_sub(self.counter).cast_signed() <= 0
        {
            self.pending_phy = None;
            if self.counter == instant
                && (ack_target == 0 || self.tx_acked.wrapping_sub(ack_target) < 0x8000_0000)
            {
                self.apply_phy_hw(new_phy);
                self.phy_switch_counter = self.counter;
            }
        }

        // Initial synchronous hardware PHY upgrade at `PHY_2M_SWITCH_COUNTER` (default `Le2M`,
        // derived from ESP32-S3 `r_lld_con_evt_start_cbk` `0x342..0x3e5`).
        if self.target_phy != BleLinkPhy::Le1M
            && self.active_phy == BleLinkPhy::Le1M
            && self.pending_phy.is_none()
            && self.counter == PHY_2M_SWITCH_COUNTER
        {
            let target = self.target_phy;
            self.apply_phy_hw(target);
            self.phy_switch_counter = self.counter;
        }

        // Track current data channel (CSA #2 on `ChSel=1` links, CSA #1 fallback) for AFH assessment.
        let active_ch = if self.csa2 {
            csa2_channel(self.counter, self.aa, &self.chmap) as usize
        } else {
            let unmapped = (self.csa1_unmapped + self.hop) % 37;
            self.csa1_unmapped = unmapped;
            csa1_remap(unmapped, &self.chmap) as usize
        };

        // On Coded S=8 (125 kbps = 64 us/B), a stale >84 B PDU queued before the switch instant
        // cannot fit full-duplex in a 15 ms event; drop it cleanly instead of stalling the TX ring.
        if self.active_phy == BleLinkPhy::LeCodedS8 {
            while self.q_n > 0 && usize::from(self.q_len[self.q_head]) > BLE_MAX_PDU_S8 {
                let idx = self.q_head;
                em_w16(txd(idx), 0x8000);
                em_w16(txd(idx) + 2, 0);
                self.q_head = (idx + 1) % TXQ_N;
                self.q_n -= 1;
                self.q_com = self.q_com.saturating_sub(1);
            }
        }

        let room = interval_us.saturating_sub(ROOM_MARGIN_US);
        let mut dur = u32::from(self.dur_us);
        let mut n_commit = usize::from(self.q_n > 0);
        let (max_chain, us_per_byte, peer_reply_us): (usize, u32, u32) = match self.active_phy {
            BleLinkPhy::Le2M => (10, 4, 1_060),
            BleLinkPhy::Le1M => (6, 8, 2_120),
            // S=2 251 B PDU is 4.50 ms one-way (9.15 ms full-duplex): 1 PDU/direction fits 15 ms cleanly.
            BleLinkPhy::LeCodedS2 => (1, 16, 4_600),
            BleLinkPhy::LeCodedS8 => (1, 64, 6_000),
        };
        for k in 1..self.q_n.min(max_chain) {
            let idx = (self.q_head + k) % TXQ_N;
            // Conservative full-duplex air time per chained PDU (TX PDU + 2*T_IFS + worst-case 251 B peer reply).
            let add_us = (u32::from(self.q_len[idx]) + 14) * us_per_byte + 350 + peer_reply_us;
            if dur + add_us > room {
                break;
            }
            dur += add_us;
            n_commit += 1;
        }
        if n_commit < self.q_com {
            n_commit = self.q_com;
        }
        for k in self.q_com..n_commit {
            let i = (self.q_head + k) % TXQ_N;
            em_w16(txd(i), txd((i + 1) % TXQ_N) as u16);
        }
        // Set `MD=1` ONLY on descriptors followed by another committed PDU in this event, and
        // strictly clear `MD=0` on the final committed PDU so Coded S=2 / S=8 close cleanly on time!
        for k in 0..n_commit {
            let i = (self.q_head + k) % TXQ_N;
            let hdr = em_r16(txd(i) + 2);
            if k + 1 < n_commit {
                em_w16(txd(i) + 2, hdr | 0x0010);
            } else {
                em_w16(txd(i) + 2, hdr & !0x0010);
            }
        }
        self.q_act = n_commit;
        self.q_com = n_commit;
        if n_commit > 0 {
            em_w16(self.cs + 0x1C, txd(self.q_head) as u16);
        }

        // 2. Per-event Control Structure update.
        em_w16(self.cs + 0x50, self.counter);
        match self.role {
            BleRole::Central => {
                em_w16(self.cs, if self.q_act > 0 { 0x0602 } else { 0x0002 });
            }
            BleRole::Peripheral => {
                // E143 (BLECORE_KEEP_PARITY): let RW-BLE hardware preserve its own SN/NESN
                // parity word in CS1 +0x18 after event 0 so ACKed PDUs are never re-sent.
                if self.counter == 0 {
                    em_w16(self.cs + 0x18, 0x500B);
                    wr(0x330, 0x0000_0000);
                    wr(0x330, 0x0000_0050);
                    wr(0x330, 0x0005_0050);
                    wr(0x330, 0x0085_0050);
                }
                wr(0x330, 0x8085_0050);
                let cs0_w = if self.q_act > 0 { 0x0603 } else { 0x0003 };
                em_w16(self.cs, cs0_w);
                em_w16(self.cs, cs0_w);
                let rxwin = if !self.synced {
                    0x0787
                } else if matches!(
                    self.active_phy,
                    BleLinkPhy::LeCodedS2 | BleLinkPhy::LeCodedS8
                ) {
                    0x00A0
                } else if (self.counter & 1) != 0 {
                    0x0045
                } else {
                    0x0046
                };
                em_w16(self.cs + 0x1A, rxwin);
            }
        }

        // 3. Program Exchange Table slot and trigger hardware sequencer.
        self.slot = (self.slot + 1) & 0x0F;
        let off = EM_ET + (self.slot as usize) * 16;
        em_w16(off + 2, (self.next_t & 0xFFFF) as u16);
        em_w16(off + 4, ((self.next_t >> 16) & 0x07FF) as u16);
        em_w16(off + 6, self.next_fine);
        em_w16(off + 8, (self.cs / 2) as u16);
        // Allow full multi-PDU MD=1 bursts (or full-duplex S=8 76 B PDUs) while keeping >= 2.5 ms before EVTNEXT.
        let fire_dur = room.max(u32::from(self.dur_us)).min(12_500) as u16;
        em_w16(off + 10, fire_dur);
        em_w16(off + 12, 0x0000);
        em_w16(off + 14, 0x0F00);
        em_w16(off, if self.synced { 0x7002 } else { 0xF802 });
        if self.role == BleRole::Central {
            self.synced = true;
        }
        em_publish();
        wr(O_EVTPROG, self.slot | 0x8000_0000);
        wr(O_INTCNTL, cntl);
        wr(O_INTACK2, 0x800);

        // 4. Wait for event end, drain RX descriptors (delivering non-empty data PDUs), and retire ACKed TXDs.
        if !Self::wait_int(INT_EVTEND, u64::from(interval_us) + 15_000) {
            self.on_disconnect();
            return false;
        }
        wr(O_EVTHANDSHAKE, rd(O_EVTHANDSHAKE) | 1);
        wr(O_INTACK, INT_EVTEND);

        let mut got_rx = false;
        let mut anchor_hs = 0u32;
        let mut anchor_fine = 0u16;
        let mut rx_data_cnt = 0u32;
        let mut rx_afh: Option<([u8; 5], u16)> = None;
        let mut rx_phy: Option<(BleLinkPhy, u16)> = None;
        self.drain_rx_raw(|hdr, _chrssi, rx_hs, rx_fine, body| {
            if !got_rx {
                got_rx = true;
                anchor_hs = rx_hs;
                anchor_fine = rx_fine;
            }
            let llid = (hdr & 0x03) as u8;
            if llid == 3 && body.len() >= 8 && body[0] == 0x01 {
                // Standard BLE `LL_CHANNEL_MAP_IND`: opcode 0x01, ChM[5], Instant[2].
                let mut m = [0u8; 5];
                m.copy_from_slice(&body[1..6]);
                let inst = u16::from_le_bytes([body[6], body[7]]);
                rx_afh = Some((m, inst));
            } else if llid == 3
                && body.len() >= 5
                && body[0] == 0x18
                && let Some(p) = BleLinkPhy::from_wire_code(body[1])
            {
                // Synchronized `LL_PHY_UPDATE_IND`: opcode 0x18, TX_PHY, RX_PHY, Instant[2].
                let inst = u16::from_le_bytes([body[3], body[4]]);
                rx_phy = Some((p, inst));
            } else if (llid == 1 || llid == 2) && !body.is_empty() {
                on_rx(body);
                rx_data_cnt += 1;
            }
        });
        // BLE Core Spec Vol 6, Part B, §5.5.1: ignore any control instant that has already
        // passed (`(inst - counter) as i16 <= 0`, since `counter` increments at the end of this
        // event so `counter + 1` is the earliest upcoming event).
        if let Some((m, inst)) = rx_afh
            && inst.wrapping_sub(self.counter).cast_signed() > 0
        {
            self.pending_afh = Some((m, inst, 0));
        }
        if let Some((p, inst)) = rx_phy
            && inst.wrapping_sub(self.counter).cast_signed() > 0
        {
            self.pending_phy = Some((p, inst, 0));
        }
        self.rx_pdus = self.rx_pdus.wrapping_add(rx_data_cnt);

        for _ in 0..self.q_act {
            let idx = self.q_head;
            if (em_r16(txd(idx)) & 0x8000) == 0 {
                break;
            }
            em_w16(txd(idx) + 2, em_r16(txd(idx) + 2) & !0x0010);
            self.q_head = (idx + 1) % TXQ_N;
            self.q_n -= 1;
            self.q_com -= 1;
            self.tx_acked = self.tx_acked.wrapping_add(1);
        }
        self.q_act = 0;

        self.events = self.events.wrapping_add(1);
        if got_rx {
            self.rx_events = self.rx_events.wrapping_add(1);
            self.miss_run = 0;
            if active_ch < 37 {
                self.ch_miss[active_ch] = 0;
            }
        } else {
            self.miss_run = self.miss_run.saturating_add(1);
            // If a newly switched non-1M PHY fails to receive on its first 4 events, fall back cleanly to LE 1M!
            if self.active_phy != BleLinkPhy::Le1M
                && self.counter >= self.phy_switch_counter
                && self.counter < self.phy_switch_counter.wrapping_add(6)
                && self.miss_run >= 4
            {
                self.apply_phy_hw(BleLinkPhy::Le1M);
            }
            if active_ch < 37 && self.rx_events >= 20 {
                self.ch_miss[active_ch] = self.ch_miss[active_ch].saturating_add(1);
                if self.role == BleRole::Central
                    && self.pending_afh.is_none()
                    && self.ch_miss[active_ch] >= AFH_MISS_THRESHOLD
                    && count_chmap_bits(&self.chmap) > AFH_MIN_CHANNELS
                {
                    let mut next_map = self.chmap;
                    next_map[active_ch / 8] &= !(1u8 << (active_ch % 8));
                    // `+1` accounts for the end-of-event `self.counter += 1` immediately below.
                    let instant = self.ctrl_instant(1);
                    let mut pdu = [0u8; 8];
                    pdu[0] = 0x01; // LL_CHANNEL_MAP_IND
                    pdu[1..6].copy_from_slice(&next_map);
                    pdu[6..8].copy_from_slice(&instant.to_le_bytes());
                    if self.enqueue_pdu_llid(0x0003, &pdu) {
                        let ack_target = self.tx_acked.wrapping_add(self.q_n as u32);
                        self.pending_afh = Some((next_map, instant, ack_target));
                        self.ch_miss[active_ch] = 0;
                    }
                }
            }
            if self.miss_run >= 80 {
                self.on_disconnect();
                return false;
            }
        }

        // 5. Advance schedule for the next 15 ms connection event.
        if got_rx {
            let d = (half_us(anchor_hs, anchor_fine) + HS_WRAP * FINE_PER_HS - self.entry_half_us)
                % (HS_WRAP * FINE_PER_HS);
            let max_d = if self.synced {
                2 * 1_200
            } else {
                2 * (u64::from(fire_dur) + 1_500)
            };
            if d > max_d {
                got_rx = false;
            }
        }
        match self.role {
            BleRole::Central => {
                self.set_entry_time(self.entry_half_us + 2 * u64::from(interval_us));
                self.dur_us = US_DUR_STEADY;
            }
            BleRole::Peripheral => {
                if got_rx {
                    let pre_aa = match self.active_phy {
                        BleLinkPhy::Le1M => US_PREAMBLE_AA_1M,
                        BleLinkPhy::Le2M => US_PREAMBLE_AA_2M,
                        BleLinkPhy::LeCodedS2 | BleLinkPhy::LeCodedS8 => US_PREAMBLE_AA_CODED,
                    };
                    let anchor = half_us(anchor_hs, anchor_fine).saturating_sub(2 * pre_aa);
                    let next = anchor + 2 * (u64::from(interval_us) - US_ENTRY_BEFORE_ANCHOR);
                    self.set_entry_time(next);
                    self.synced = true;
                    self.dur_us = US_DUR_STEADY;
                } else {
                    self.set_entry_time(self.entry_half_us + 2 * u64::from(interval_us));
                }
            }
        }
        self.counter = self.counter.wrapping_add(1);
        self.arm_conn();
        true
    }
}

impl Drop for RwBleController {
    fn drop(&mut self) {
        wr(O_INTCNTL, 0);
        wr(O_INTACK, 0xFFFF_FFFF);
        TAKEN.store(false, Ordering::Release);
    }
}
