//! Bare-metal `ESP32-S3` Full-Speed (`12 Mbps`) USB-OTG **CDC-NCM 1.0** network interface driver.
//!
//! Presents a driverless OS Ethernet NIC (`cdc_ncm` on Linux, native CDC-NCM on macOS and
//! Windows) over the Synopsys DWC2 USB-OTG peripheral (`GPIO19` D-, `GPIO20` D+) using the
//! same zero-executor polled [`embassy_usb_driver`] design as [`super::usb_otg`].
//!
//! Key properties:
//! - Standard USB CDC-NCM 1.0 descriptors (IAD + Comm interface 0 + Data interface 1 Alt 0/1,
//!   `wMaxSegmentSize = 1,294 B` for `1,280 B` IPv4/IPv6 MTU, eFuse-derived MAC string).
//! - Sends `NETWORK_CONNECTION(true)` and `CONNECTION_SPEED_CHANGE` on `EP1 IN` Interrupt
//!   immediately upon `SET_INTERFACE(1, 1)` so host kernels bring carrier UP automatically.
//! - **Hardware NAK backpressure:** stops re-arming `EP2 OUT` while a received NTB-16 is still
//!   being drained into the RF TX queue, pushing flow control straight into the host OS qdisc.
//! - Zero heap allocation and zero extra copies (single `2,048 B` RX NTB + single `2,048 B` TX NTB).

use core::future::Future;
use core::task::{Context, Poll, Waker};

use embassy_usb_driver::{
    Bus as _, Direction, Driver as _, EndpointAddress, EndpointConfig, EndpointError,
    EndpointIn as _, EndpointInterval, EndpointOut as _, EndpointType, Event,
};
use esp_hal::peripherals::{GPIO19, GPIO20, USB_FS};
use esp_hal::usb::otg::Usb;
use esp_hal::usb::otg::embassy_usb_device::{Bus, Config, Driver};
use sdr_bridge::ncm::{
    EthL3Shim, NCM_ETH_MAX_SEGMENT, NCM_NTB_MAX_SIZE, Ntb16Params, encode_network_connection,
    encode_speed_change, peek_ntb16_block_len,
};
use static_cell::StaticCell;

/// Caller-owned endpoint OUT scratch buffer size for [`UsbNcmDevice::new`].
pub const USB_NCM_EP_OUT_BUF_LEN: usize = 512;

/// USB Full-Speed control endpoint max packet size.
const CONTROL_MPS: u16 = 64;
/// USB Full-Speed Bulk endpoint max packet size.
const BULK_MPS: usize = 64;
/// USB Full-Speed Interrupt IN max packet size (`CONNECTION_SPEED_CHANGE` is 16 bytes).
const INT_NOTIFY_MPS: u16 = 16;
/// Interrupt IN polling interval in milliseconds.
const INT_NOTIFY_INTERVAL_MS: u8 = 16;

/// Maximum bus events drained per [`UsbNcmDevice::poll`] call.
const EVENTS_PER_POLL: usize = 4;
/// Maximum 64-byte Bulk OUT packets drained per [`UsbNcmDevice::poll`] call.
const RX_DRAIN_LIMIT: usize = 36;

/// Control IN response buffer size (holds the 94-byte Configuration Descriptor).
const CTRL_IN_BUF_LEN: usize = 128;
/// Control OUT payload buffer size (4 bytes for `SET_NTB_INPUT_SIZE`).
const CTRL_OUT_BUF_LEN: usize = 8;

/// USB endpoints for CDC-NCM.
const EP1_IN: EndpointAddress = EndpointAddress::from_parts(1, Direction::In);
const EP2_OUT: EndpointAddress = EndpointAddress::from_parts(2, Direction::Out);
const EP2_IN: EndpointAddress = EndpointAddress::from_parts(2, Direction::In);

/// Standard USB request codes.
const REQ_GET_STATUS: u8 = 0;
const REQ_CLEAR_FEATURE: u8 = 1;
const REQ_SET_FEATURE: u8 = 3;
const REQ_SET_ADDRESS: u8 = 5;
const REQ_GET_DESCRIPTOR: u8 = 6;
const REQ_SET_CONFIGURATION: u8 = 9;
const REQ_GET_INTERFACE: u8 = 10;
const REQ_SET_INTERFACE: u8 = 11;

/// Standard USB descriptor types.
const DESC_DEVICE: u8 = 1;
const DESC_CONFIGURATION: u8 = 2;
const DESC_STRING: u8 = 3;

/// CDC-ECM / CDC-NCM class request codes (USB CDC-NCM 1.0 Table 6-2).
const NCM_SET_ETH_PACKET_FILTER: u8 = 0x43;
const NCM_GET_NTB_PARAMETERS: u8 = 0x80;
const NCM_GET_NTB_FORMAT: u8 = 0x83;
const NCM_SET_NTB_FORMAT: u8 = 0x84;
const NCM_GET_NTB_INPUT_SIZE: u8 = 0x85;
const NCM_SET_NTB_INPUT_SIZE: u8 = 0x86;
const NCM_GET_MAX_DATAGRAM_SIZE: u8 = 0x87;
const NCM_SET_MAX_DATAGRAM_SIZE: u8 = 0x88;

/// DWC2 `DIEPCTL0` register offset within the OTG register block (`DIEPCTL(n) = +n*32`).
const DIEPCTL0_OFFSET: usize = 0x0900;
/// DWC2 `DIEPTSIZ0` register offset within the OTG register block (`DIEPTSIZ(n) = +n*32`).
const DIEPTSIZ0_OFFSET: usize = 0x0910;
/// DWC2 `DTXFSTS0` register offset within the OTG register block (`DTXFSTS(n) = +n*32`).
const DTXFSTS0_OFFSET: usize = 0x0918;
/// DWC2 `DFIFO(n)` register offset within the OTG register block (`+0x1000 + n*0x1000`).
const DFIFO0_OFFSET: usize = 0x1000;
/// DWC2 `DIEPCTL.CNAK` bit.
const DIEPCTL_CNAK: u32 = 1 << 26;
/// DWC2 `DIEPCTL.EPENA` bit.
const DIEPCTL_EPENA: u32 = 1 << 31;

/// Default nominal link speed reported via `CONNECTION_SPEED_CHANGE` (bps).
const DEFAULT_LINK_SPEED_BPS: u32 = 400_000;

/// USB 2.0 Device Descriptor: VID `0x303A`, PID `0x4002` (distinct from CDC-ACM `0x4001`).
#[rustfmt::skip]
const DEVICE_DESC: [u8; 18] = [
    18,         // bLength
    0x01,       // bDescriptorType = DEVICE
    0x00, 0x02, // bcdUSB = 2.00
    0xEF,       // bDeviceClass = Miscellaneous
    0x02,       // bDeviceSubClass = Common Class
    0x01,       // bDeviceProtocol = Interface Association Descriptor
    64,         // bMaxPacketSize0
    0x3A, 0x30, // idVendor = 0x303A (Espressif)
    0x02, 0x40, // idProduct = 0x4002 (CDC-NCM NIC)
    0x00, 0x01, // bcdDevice = 1.00
    1,          // iManufacturer
    2,          // iProduct
    3,          // iSerialNumber
    1,          // bNumConfigurations
];

/// USB 2.0 Configuration Descriptor set for CDC-NCM 1.0 (94 bytes total).
#[rustfmt::skip]
const CONFIG_DESC: [u8; 94] = [
    // Configuration Descriptor (9 B)
    9,          // bLength
    0x02,       // bDescriptorType = CONFIGURATION
    94, 0,      // wTotalLength = 94
    2,          // bNumInterfaces = 2 (Comm 0 + Data 1)
    1,          // bConfigurationValue = 1
    0,          // iConfiguration
    0x80,       // bmAttributes = bus-powered
    250,        // bMaxPower = 500 mA

    // Interface Association Descriptor (8 B)
    8,          // bLength
    0x0B,       // bDescriptorType = INTERFACE_ASSOCIATION
    0,          // bFirstInterface = 0
    2,          // bInterfaceCount = 2
    0x02,       // bFunctionClass = CDC
    0x0D,       // bFunctionSubClass = NCM
    0x00,       // bFunctionProtocol = none
    0,          // iFunction

    // Interface 0 Alt 0: CDC NCM Communication (9 B)
    9,          // bLength
    0x04,       // bDescriptorType = INTERFACE
    0,          // bInterfaceNumber = 0
    0,          // bAlternateSetting = 0
    1,          // bNumEndpoints = 1 (EP1 IN Interrupt)
    0x02,       // bInterfaceClass = CDC
    0x0D,       // bInterfaceSubClass = NCM
    0x00,       // bInterfaceProtocol = none
    0,          // iInterface

    // CDC Header Functional Descriptor (5 B)
    5, 0x24, 0x00, 0x20, 0x01, // bcdCDC = 1.20

    // CDC Union Functional Descriptor (5 B)
    5, 0x24, 0x06, 0, 1, // bControlInterface = 0, bSubordinateInterface0 = 1

    // CDC Ethernet Networking Functional Descriptor (13 B)
    13,         // bLength
    0x24,       // bDescriptorType = CS_INTERFACE
    0x0F,       // bDescriptorSubtype = Ethernet Networking
    4,          // iMACAddress = String Descriptor #4
    0, 0, 0, 0, // bmEthernetStatistics = 0
    (NCM_ETH_MAX_SEGMENT & 0xFF) as u8,
    (NCM_ETH_MAX_SEGMENT >> 8) as u8, // wMaxSegmentSize = 1294 (1280 IP MTU + 14 Eth)
    0, 0,       // wNumberMCFilters = 0
    0,          // bNumberPowerFilters = 0

    // CDC NCM Functional Descriptor (6 B)
    6,          // bLength
    0x24,       // bDescriptorType = CS_INTERFACE
    0x1A,       // bDescriptorSubtype = NCM
    0x00, 0x01, // bcdNcmVersion = 1.00
    0x00,       // bmNetworkCapabilities = none (NTB-16)

    // Endpoint Descriptor: EP1 IN Interrupt (7 B)
    7,          // bLength
    0x05,       // bDescriptorType = ENDPOINT
    0x81,       // bEndpointAddress = EP1 IN
    0x03,       // bmAttributes = Interrupt
    INT_NOTIFY_MPS as u8, 0, // wMaxPacketSize = 16
    INT_NOTIFY_INTERVAL_MS,  // bInterval = 16 ms

    // Interface 1 Alt 0: CDC Data (idle, 0 endpoints — required by CDC-NCM 1.0 §5.2.3) (9 B)
    9,          // bLength
    0x04,       // bDescriptorType = INTERFACE
    1,          // bInterfaceNumber = 1
    0,          // bAlternateSetting = 0
    0,          // bNumEndpoints = 0
    0x0A,       // bInterfaceClass = CDC Data
    0x00,       // bInterfaceSubClass = 0
    0x01,       // bInterfaceProtocol = Network Transfer Block (NTB)
    0,          // iInterface

    // Interface 1 Alt 1: CDC Data (active, 2 Bulk endpoints) (9 B)
    9,          // bLength
    0x04,       // bDescriptorType = INTERFACE
    1,          // bInterfaceNumber = 1
    1,          // bAlternateSetting = 1
    2,          // bNumEndpoints = 2
    0x0A,       // bInterfaceClass = CDC Data
    0x00,       // bInterfaceSubClass = 0
    0x01,       // bInterfaceProtocol = Network Transfer Block (NTB)
    0,          // iInterface

    // Endpoint Descriptor: EP2 OUT Bulk (7 B)
    7,          // bLength
    0x05,       // bDescriptorType = ENDPOINT
    0x02,       // bEndpointAddress = EP2 OUT
    0x02,       // bmAttributes = Bulk
    BULK_MPS as u8, 0, // wMaxPacketSize = 64
    0,          // bInterval

    // Endpoint Descriptor: EP2 IN Bulk (7 B)
    7,          // bLength
    0x05,       // bDescriptorType = ENDPOINT
    0x82,       // bEndpointAddress = EP2 IN
    0x02,       // bmAttributes = Bulk
    BULK_MPS as u8, 0, // wMaxPacketSize = 64
    0,          // bInterval
];

const _: () = {
    let total = u16::from_le_bytes([CONFIG_DESC[2], CONFIG_DESC[3]]) as usize;
    assert!(total == CONFIG_DESC.len());
    assert!(CONFIG_DESC.len() <= CTRL_IN_BUF_LEN);
};

/// String Descriptor 0: English (US) `0x0409`.
const LANG_DESC: [u8; 4] = [4, 0x03, 0x09, 0x04];

/// Encodes an ASCII string into a USB UTF-16LE String Descriptor at compile time.
const fn utf16_string_desc<const N: usize, const OUT: usize>(s: &[u8; N]) -> [u8; OUT] {
    let mut out = [0u8; OUT];
    out[0] = OUT as u8;
    out[1] = 0x03;
    let mut i = 0;
    while i < N {
        out[2 + i * 2] = s[i];
        i += 1;
    }
    out
}

const MANUFACTURER_DESC: [u8; 2 + 12 * 2] = utf16_string_desc(b"esp32-sdr-rs");
const PRODUCT_DESC: [u8; 2 + 24 * 2] = utf16_string_desc(b"ESP32-S3 SDR CDC-NCM NIC");

type OtgEpOut<'d> = <Driver<'d> as embassy_usb_driver::Driver<'d>>::EndpointOut;
type OtgEpIn<'d> = <Driver<'d> as embassy_usb_driver::Driver<'d>>::EndpointIn;

/// Polls a future once with a no-op waker and returns its value if immediately ready.
#[inline]
fn poll_once<F: Future>(future: F) -> Option<F::Output> {
    let mut cx = Context::from_waker(Waker::noop());
    let mut pinned = core::pin::pin!(future);
    match pinned.as_mut().poll(&mut cx) {
        Poll::Ready(val) => Some(val),
        Poll::Pending => None,
    }
}

/// Returns available TX FIFO bytes when IN endpoint `ep` is idle (`DIEPCTL.EPENA == 0`),
/// or `None` while a transfer is still active.
///
/// Checking both `EPENA == 0` and `DTXFSTS.INEPTFSAV` before calling
/// `poll_once(ep.write_transfer(..))` guarantees `wait_fifo_space` never returns `Pending`
/// after `start_in_transfer`, preventing `InXferGuard::drop` from running `abort_in_endpoint`
/// (which busy-waits 1–10 ms and causes Core 0 RF DMA overruns).
#[inline]
fn ep_in_idle_fifo_bytes(ep: usize) -> Option<usize> {
    let base = core::ptr::from_ref(esp_hal::peripherals::USB_FS::regs()).cast::<u32>();
    // SAFETY: `USB_FS` is initialized by `UsbNcmDevice::new`; `DIEPCTL(ep)` (`+0x900 + ep*32`)
    // and `DTXFSTS(ep)` (`+0x918 + ep*32`) are 4-byte-aligned 32-bit DWC2 status registers.
    unsafe {
        let ctl = core::ptr::read_volatile(base.add((DIEPCTL0_OFFSET + ep * 32) / 4));
        if ctl & DIEPCTL_EPENA != 0 {
            return None;
        }
        let fsts = core::ptr::read_volatile(base.add((DTXFSTS0_OFFSET + ep * 32) / 4));
        Some(((fsts & 0xFFFF) as usize) * 4)
    }
}

/// Returns `true` while the DWC2 core is actively transmitting on `EP0` IN.
#[inline]
fn ep0_in_busy() -> bool {
    ep_in_idle_fifo_bytes(0).is_none()
}

/// Starts a single multi-packet DWC2 IN transfer of `total_len` bytes on `ep` (`EPENA` must be 0).
#[inline]
fn ep_in_start_transfer(ep: usize, total_len: usize) {
    let base = core::ptr::from_ref(esp_hal::peripherals::USB_FS::regs()).cast::<u32>();
    let packets = total_len.div_ceil(BULK_MPS).max(1) as u32;
    let tsiz = (1u32 << 29) | ((packets & 0x3FF) << 19) | ((total_len as u32) & 0x0007_FFFF);
    // SAFETY: `USB_FS` is initialized and `DIEPCTL(ep).EPENA == 0` was verified by the caller.
    // Masking interrupts on the owning core prevents the DWC2 ISR from interleaving register writes.
    esp_hal::xtensa_lx::interrupt::free(|| unsafe {
        core::ptr::write_volatile(base.add((DIEPTSIZ0_OFFSET + ep * 32) / 4).cast_mut(), tsiz);
        let ctl_ptr = base.add((DIEPCTL0_OFFSET + ep * 32) / 4).cast_mut();
        let ctl = core::ptr::read_volatile(ctl_ptr);
        core::ptr::write_volatile(ctl_ptr, ctl | DIEPCTL_CNAK | DIEPCTL_EPENA);
    });
}

/// Pushes one `<= 64 B` packet into DWC2 `DFIFO(ep)` if enough TX FIFO words are free.
/// Returns `true` if the packet was written, `false` if the TX FIFO does not yet have room.
#[inline]
fn ep_in_try_push_packet(ep: usize, pkt: &[u8]) -> bool {
    let base = core::ptr::from_ref(esp_hal::peripherals::USB_FS::regs()).cast::<u32>();
    let words_needed = pkt.len().div_ceil(4);
    // SAFETY: `USB_FS` is initialized and `ep` has an active transfer started by
    // `ep_in_start_transfer`; masking local interrupts satisfies the DWC2 FIFO-access errata.
    unsafe {
        let fsts = core::ptr::read_volatile(base.add((DTXFSTS0_OFFSET + ep * 32) / 4));
        if ((fsts & 0xFFFF) as usize) < words_needed {
            return false;
        }
        let fifo = base.add((DFIFO0_OFFSET + ep * 0x1000) / 4).cast_mut();
        esp_hal::xtensa_lx::interrupt::free(|| {
            let (chunks, rem) = pkt.as_chunks::<4>();
            for &c in chunks {
                core::ptr::write_volatile(fifo, u32::from_ne_bytes(c));
            }
            if !rem.is_empty() {
                let mut tail = [0u8; 4];
                tail[..rem.len()].copy_from_slice(rem);
                core::ptr::write_volatile(fifo, u32::from_ne_bytes(tail));
            }
        });
    }
    true
}

/// Returns `true` if `addr` is an endpoint declared in [`CONFIG_DESC`].
#[inline]
fn is_valid_ep(addr: EndpointAddress) -> bool {
    match addr.index() {
        0 | 2 => true,
        1 => addr.direction() == Direction::In,
        _ => false,
    }
}

#[derive(Clone, Copy)]
struct Setup {
    dir_in: bool,
    kind: u8,
    recipient: u8,
    request: u8,
    value: u16,
    index: u16,
    length: u16,
}

impl Setup {
    fn parse(raw: [u8; 8]) -> Self {
        Self {
            dir_in: raw[0] & 0x80 != 0,
            kind: (raw[0] >> 5) & 0x03,
            recipient: raw[0] & 0x1F,
            request: raw[1],
            value: u16::from_le_bytes([raw[2], raw[3]]),
            index: u16::from_le_bytes([raw[4], raw[5]]),
            length: u16::from_le_bytes([raw[6], raw[7]]),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CtrlOut {
    Idle,
    SetNtbInputSize,
    SetMaxDatagramSize,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingAccept {
    None,
    Accept,
    SetAddress(u8),
}

struct ControlState {
    out: CtrlOut,
    in_len: usize,
    in_off: usize,
    in_zlp: bool,
    accept: PendingAccept,
}

impl ControlState {
    const fn new() -> Self {
        Self {
            out: CtrlOut::Idle,
            in_len: 0,
            in_off: 0,
            in_zlp: false,
            accept: PendingAccept::None,
        }
    }

    fn clear(&mut self) {
        self.out = CtrlOut::Idle;
        self.in_len = 0;
        self.in_off = 0;
        self.in_zlp = false;
        self.accept = PendingAccept::None;
    }
}

/// Polled USB-OTG CDC-NCM 1.0 network device with hardware NAK backpressure.
#[allow(clippy::struct_excessive_bools)]
pub struct UsbNcmDevice<'d> {
    bus: Bus<'d>,
    ep_int: OtgEpIn<'d>,
    ep_out: OtgEpOut<'d>,
    ep_in: OtgEpIn<'d>,
    configured: bool,
    data_alt: u8,
    notify_stage: u8,
    last_notify_ms: u32,
    link_speed_bps: u32,
    ntb_in_max_size: usize,
    max_datagram_size: u16,
    tx_seq: u16,
    mac_desc: [u8; 26],
    rx_ntb: [u8; NCM_NTB_MAX_SIZE],
    rx_ntb_len: usize,
    rx_ntb_ready: bool,
    rx_drops: u32,
    tx_ntb: [u8; NCM_NTB_MAX_SIZE],
    tx_ntb_len: usize,
    tx_ntb_off: usize,
    tx_ntb_started: bool,
    tx_ntb_zlp: bool,
    ctrl: ControlState,
    ctrl_out_buf: [u8; CTRL_OUT_BUF_LEN],
    ctrl_in_buf: [u8; CTRL_IN_BUF_LEN],
}

/// Unpolled handle to a statically initialized [`UsbNcmDevice`] that may be moved across
/// cores before the DWC2 `USB` interrupt is bound.
///
/// [`UsbNcmDevice`] itself is `!Send` so safe code can never call [`UsbNcmDevice::poll`] on
/// Core 0 (binding `otg_fs_device_interrupt` there) and then send the device to Core 1.
/// Calling [`Self::into_device`] on the target core yields `&mut UsbNcmDevice`, ensuring the
/// first `poll()` binds the interrupt strictly on the owning core.
pub struct UnstartedUsbNcm<'d>(&'d mut UsbNcmDevice<'d>);

// SAFETY: `UnstartedUsbNcm` can only be constructed by [`UsbNcmDevice::init_unstarted`]
// before any `poll()` call has run `Bus::ensure_init()` / `bind_device_interrupt()`, and it
// owns the unique `&mut` reference to the `USB_FS` peripheral state with no active IRQ.
unsafe impl Send for UnstartedUsbNcm<'_> {}

impl<'d> UnstartedUsbNcm<'d> {
    /// Consumes the unstarted handle on the owning core, returning the `!Send` device.
    #[must_use]
    pub fn into_device(self) -> &'d mut UsbNcmDevice<'d> {
        self.0
    }
}

impl UsbNcmDevice<'static> {
    /// Initializes a [`UsbNcmDevice`] into `cell` without polling or binding interrupts yet,
    /// returning a [`Send`] [`UnstartedUsbNcm`] handle that can be moved to another core
    /// without copying the struct onto that core's stack.
    #[must_use]
    pub fn init_unstarted(
        cell: &'static StaticCell<Self>,
        usb: USB_FS<'static>,
        dp: GPIO20<'static>,
        dm: GPIO19<'static>,
        ep_out_buf: &'static mut [u8],
        shim: &EthL3Shim,
    ) -> UnstartedUsbNcm<'static> {
        UnstartedUsbNcm(cell.init(Self::new(usb, dp, dm, ep_out_buf, shim)))
    }
}

impl<'d> UsbNcmDevice<'d> {
    /// Creates a new polled USB-OTG CDC-NCM 1.0 network device using `shim`'s MAC address.
    ///
    /// # Panics
    /// Panics if `ep_out_buf` is smaller than [`USB_NCM_EP_OUT_BUF_LEN`] or if the DWC2
    /// core rejects the fixed endpoint layout.
    #[must_use]
    pub fn new(
        usb: USB_FS<'d>,
        dp: GPIO20<'d>,
        dm: GPIO19<'d>,
        ep_out_buf: &'d mut [u8],
        shim: &EthL3Shim,
    ) -> Self {
        let peri = Usb::new_fs(usb, dp, dm);
        let mut driver = Driver::new(peri, ep_out_buf, Config::default());

        let ep_int = driver
            .alloc_endpoint_in(&EndpointConfig::new(
                Some(EP1_IN),
                EndpointType::Interrupt,
                INT_NOTIFY_MPS,
                EndpointInterval::from_ms(INT_NOTIFY_INTERVAL_MS),
            ))
            .expect("USB-NCM EP1 IN interrupt allocation failed");
        let ep_out = driver
            .alloc_endpoint_out(&EndpointConfig::new(
                Some(EP2_OUT),
                EndpointType::Bulk,
                BULK_MPS as u16,
                EndpointInterval::NONE,
            ))
            .expect("USB-NCM EP2 OUT bulk allocation failed");
        let ep_in = driver
            .alloc_endpoint_in(&EndpointConfig::new(
                Some(EP2_IN),
                EndpointType::Bulk,
                BULK_MPS as u16,
                EndpointInterval::NONE,
            ))
            .expect("USB-NCM EP2 IN bulk allocation failed");

        let bus = driver.start(CONTROL_MPS);

        Self {
            bus,
            ep_int,
            ep_out,
            ep_in,
            configured: false,
            data_alt: 0,
            notify_stage: 0,
            last_notify_ms: 0,
            link_speed_bps: DEFAULT_LINK_SPEED_BPS,
            ntb_in_max_size: NCM_NTB_MAX_SIZE,
            max_datagram_size: NCM_ETH_MAX_SEGMENT,
            tx_seq: 0,
            mac_desc: shim.encode_mac_string_desc(),
            rx_ntb: [0; NCM_NTB_MAX_SIZE],
            rx_ntb_len: 0,
            rx_ntb_ready: false,
            rx_drops: 0,
            tx_ntb: [0; NCM_NTB_MAX_SIZE],
            tx_ntb_len: 0,
            tx_ntb_off: 0,
            tx_ntb_started: false,
            tx_ntb_zlp: false,
            ctrl: ControlState::new(),
            ctrl_out_buf: [0; CTRL_OUT_BUF_LEN],
            ctrl_in_buf: [0; CTRL_IN_BUF_LEN],
        }
    }

    /// Advances USB enumeration, control requests, Interrupt IN notifications, and Bulk NTB I/O.
    ///
    /// `now_ms` is a monotonic millisecond counter used to periodically re-announce carrier
    /// status on `EP1 IN` so host kernels latch link-up even when `ip link set up` runs well
    /// after USB probe.
    pub fn poll(&mut self, now_ms: u32) {
        self.poll_bus();
        self.poll_control_out();
        self.poll_control_in();
        self.poll_accept();
        if self.configured && self.data_alt == 1 {
            if self.notify_stage >= 2 && now_ms.wrapping_sub(self.last_notify_ms) >= 1_000 {
                self.notify_stage = 0;
            }
            self.poll_int_in(now_ms);
            self.poll_rx();
            self.poll_tx();
        }
    }

    /// Returns `true` when the host has activated Data Interface Alt 1 (`SET_INTERFACE(1, 1)`).
    #[must_use]
    pub const fn is_link_up(&self) -> bool {
        self.configured && self.data_alt == 1
    }

    /// Updates the reported link speed (`CONNECTION_SPEED_CHANGE`) when adaptive MCS changes.
    pub fn set_link_speed_bps(&mut self, bps: u32) {
        if bps != self.link_speed_bps {
            self.link_speed_bps = bps;
            if self.notify_stage >= 2 {
                self.notify_stage = 1;
            }
        }
    }

    /// Returns the received complete NTB-16 bytes if one is waiting to be drained.
    ///
    /// While this returns `Some`, `EP2 OUT` is intentionally left unarmed so the DWC2 hardware
    /// NAKs the host USB controller until [`Self::release_rx_ntb`] is called.
    #[must_use]
    pub fn rx_ntb(&self) -> Option<&[u8]> {
        if self.rx_ntb_ready {
            Some(&self.rx_ntb[..self.rx_ntb_len])
        } else {
            None
        }
    }

    /// Releases the received NTB-16 buffer and re-enables `EP2 OUT` reception.
    pub fn release_rx_ntb(&mut self) {
        self.rx_ntb_len = 0;
        self.rx_ntb_ready = false;
    }

    /// Returns `true` when the TX NTB-16 staging buffer is idle and ready for a new NTB.
    #[must_use]
    pub const fn tx_ready(&self) -> bool {
        self.is_link_up() && self.tx_ntb_len == 0 && !self.tx_ntb_zlp
    }

    /// Returns `(buffer, max_ntb_in_size, next_seq)` for zero-copy NTB-16 construction when
    /// [`Self::tx_ready`] is `true`.
    #[must_use]
    pub fn tx_ntb_mut(&mut self) -> Option<(&mut [u8], usize, u16)> {
        if !self.tx_ready() {
            return None;
        }
        let max_sz = self.ntb_in_max_size.min(NCM_NTB_MAX_SIZE);
        let seq = self.tx_seq;
        Some((&mut self.tx_ntb[..max_sz], max_sz, seq))
    }

    /// Commits `len` bytes previously written into [`Self::tx_ntb_mut`] for Bulk IN transfer
    /// and immediately pumps the first FIFO-sized chunk onto `EP2 IN`.
    pub fn commit_tx_ntb(&mut self, len: usize) {
        if len == 0 || len > self.ntb_in_max_size.min(NCM_NTB_MAX_SIZE) {
            return;
        }
        self.tx_seq = self.tx_seq.wrapping_add(1);
        self.tx_ntb_len = len;
        self.tx_ntb_off = 0;
        self.tx_ntb_started = false;
        self.tx_ntb_zlp = false;
        self.poll_tx();
    }

    /// Returns the cumulative count of malformed/oversized RX NTB transfers dropped.
    #[must_use]
    pub const fn rx_drops(&self) -> u32 {
        self.rx_drops
    }

    fn poll_bus(&mut self) {
        for _ in 0..EVENTS_PER_POLL {
            match poll_once(self.bus.poll()) {
                Some(Event::Setup(raw)) => self.handle_setup(raw),
                Some(Event::Reset(_) | Event::PowerRemoved) => self.on_bus_reset(),
                Some(_) => {}
                None => break,
            }
        }
    }

    fn on_bus_reset(&mut self) {
        self.configured = false;
        self.data_alt = 0;
        self.notify_stage = 0;
        self.ntb_in_max_size = NCM_NTB_MAX_SIZE;
        self.max_datagram_size = NCM_ETH_MAX_SEGMENT;
        self.tx_seq = 0;
        self.rx_ntb_len = 0;
        self.rx_ntb_ready = false;
        self.tx_ntb_len = 0;
        self.tx_ntb_off = 0;
        self.tx_ntb_started = false;
        self.tx_ntb_zlp = false;
        self.ctrl.clear();
    }

    /// Emits `NETWORK_CONNECTION(true)` and `CONNECTION_SPEED_CHANGE` on `EP1 IN`.
    fn poll_int_in(&mut self, now_ms: u32) {
        match self.notify_stage {
            0 => {
                let msg = encode_network_connection(true, 0);
                if ep_in_idle_fifo_bytes(1).is_some_and(|avail| avail >= msg.len())
                    && matches!(
                        poll_once(self.ep_int.write_transfer(&msg, false)),
                        Some(Ok(()))
                    )
                {
                    self.notify_stage = 1;
                }
            }
            1 => {
                let msg = encode_speed_change(self.link_speed_bps, self.link_speed_bps, 0);
                if ep_in_idle_fifo_bytes(1).is_some_and(|avail| avail >= msg.len())
                    && matches!(
                        poll_once(self.ep_int.write_transfer(&msg, false)),
                        Some(Ok(()))
                    )
                {
                    self.notify_stage = 2;
                    self.last_notify_ms = now_ms;
                }
            }
            _ => {}
        }
    }

    /// Assembles one incoming NTB-16 from `EP2 OUT` packets; pauses (HW NAK) once complete.
    fn poll_rx(&mut self) {
        if self.rx_ntb_ready {
            return;
        }
        let mut packet = [0u8; BULK_MPS];
        for _ in 0..RX_DRAIN_LIMIT {
            match poll_once(self.ep_out.read_transfer(&mut packet)) {
                Some(Ok(0)) => {
                    if self.rx_ntb_len > 0 {
                        self.rx_ntb_ready = true;
                        break;
                    }
                }
                Some(Ok(len)) => {
                    if self.rx_ntb_len + len > NCM_NTB_MAX_SIZE {
                        self.rx_ntb_len = 0;
                        self.rx_drops = self.rx_drops.wrapping_add(1);
                        break;
                    }
                    self.rx_ntb[self.rx_ntb_len..self.rx_ntb_len + len]
                        .copy_from_slice(&packet[..len]);
                    self.rx_ntb_len += len;

                    let complete_by_hdr = peek_ntb16_block_len(&self.rx_ntb[..self.rx_ntb_len])
                        .is_some_and(|blk| blk > 0 && self.rx_ntb_len >= blk);
                    if len < BULK_MPS || complete_by_hdr || self.rx_ntb_len >= NCM_NTB_MAX_SIZE {
                        self.rx_ntb_ready = true;
                        break;
                    }
                }
                Some(Err(_)) | None => break,
            }
        }
    }

    /// Streams the staged TX NTB-16 out `EP2 IN` as a single continuous DWC2 multi-packet
    /// transfer, topping up `DFIFO(2)` non-blockingly as packets clock out over USB FS.
    fn poll_tx(&mut self) {
        if self.tx_ntb_zlp {
            if ep_in_idle_fifo_bytes(2).is_some()
                && matches!(
                    poll_once(self.ep_in.write_transfer(&[], false)),
                    Some(Ok(()))
                )
            {
                self.tx_ntb_zlp = false;
                self.tx_ntb_len = 0;
                self.tx_ntb_off = 0;
                self.tx_ntb_started = false;
            }
            return;
        }
        if self.tx_ntb_len == 0 || self.tx_ntb_off >= self.tx_ntb_len {
            self.tx_ntb_len = 0;
            self.tx_ntb_off = 0;
            self.tx_ntb_started = false;
            return;
        }
        if !self.tx_ntb_started {
            if ep_in_idle_fifo_bytes(2).is_none() {
                return;
            }
            ep_in_start_transfer(2, self.tx_ntb_len);
            self.tx_ntb_started = true;
        }
        while self.tx_ntb_off < self.tx_ntb_len {
            let end = (self.tx_ntb_off + BULK_MPS).min(self.tx_ntb_len);
            if !ep_in_try_push_packet(2, &self.tx_ntb[self.tx_ntb_off..end]) {
                break;
            }
            self.tx_ntb_off = end;
        }
        if self.tx_ntb_off >= self.tx_ntb_len {
            self.tx_ntb_started = false;
            // Per CDC-NCM 1.0 §3.3.1, terminate exact-multiple NTBs shorter than
            // `dwNtbInMaxSize` with a ZLP so the host does not wait for more packets.
            if self.tx_ntb_len < self.ntb_in_max_size && (self.tx_ntb_len & (BULK_MPS - 1)) == 0 {
                self.tx_ntb_zlp = true;
            } else {
                self.tx_ntb_len = 0;
                self.tx_ntb_off = 0;
            }
        }
    }

    fn poll_control_out(&mut self) {
        let expected = match self.ctrl.out {
            CtrlOut::Idle => return,
            CtrlOut::SetNtbInputSize => 4,
            CtrlOut::SetMaxDatagramSize => 2,
        };
        let result = {
            let bus = &mut self.bus;
            poll_once(bus.control_data_out(&mut self.ctrl_out_buf[..expected]))
        };
        match result {
            Some(Ok(n)) if n == expected => {
                let mut accepted = true;
                match self.ctrl.out {
                    CtrlOut::SetNtbInputSize => {
                        let req = u32::from_le_bytes([
                            self.ctrl_out_buf[0],
                            self.ctrl_out_buf[1],
                            self.ctrl_out_buf[2],
                            self.ctrl_out_buf[3],
                        ]) as usize;
                        // Per USB CDC-NCM 1.0 §6.2.5, `dwNtbInMaxSize` must be >= 2,048 B.
                        if req < NCM_NTB_MAX_SIZE {
                            accepted = false;
                        } else {
                            self.ntb_in_max_size = req.min(NCM_NTB_MAX_SIZE);
                        }
                    }
                    CtrlOut::SetMaxDatagramSize => {
                        let req = u16::from_le_bytes([self.ctrl_out_buf[0], self.ctrl_out_buf[1]]);
                        self.max_datagram_size = req.clamp(64, NCM_ETH_MAX_SEGMENT);
                    }
                    CtrlOut::Idle => {}
                }
                self.ctrl.out = CtrlOut::Idle;
                if accepted {
                    self.issue_accept();
                } else {
                    self.issue_reject();
                }
            }
            Some(Ok(_) | Err(EndpointError::BufferOverflow)) => {
                self.ctrl.out = CtrlOut::Idle;
                self.issue_reject();
            }
            Some(Err(_)) => {
                self.ctrl.out = CtrlOut::Idle;
            }
            None => {}
        }
    }

    fn poll_control_in(&mut self) {
        if self.ctrl.in_off >= self.ctrl.in_len && !self.ctrl.in_zlp {
            return;
        }
        if ep0_in_busy() {
            return;
        }
        let remaining = self.ctrl.in_len.saturating_sub(self.ctrl.in_off);
        let chunk_len = remaining.min(BULK_MPS);
        let result = if chunk_len == 0 {
            let bus = &mut self.bus;
            poll_once(bus.control_data_in(&[], false))
        } else {
            let start = self.ctrl.in_off;
            let bus = &mut self.bus;
            let chunk = &self.ctrl_in_buf[start..start + chunk_len];
            poll_once(bus.control_data_in(chunk, false))
        };
        match result {
            Some(Ok(())) | None => {
                if chunk_len == 0 {
                    self.ctrl.in_zlp = false;
                } else {
                    self.ctrl.in_off += chunk_len;
                }
            }
            Some(Err(_)) => {
                self.ctrl.in_off = 0;
                self.ctrl.in_len = 0;
                self.ctrl.in_zlp = false;
            }
        }
    }

    fn poll_accept(&mut self) {
        match self.ctrl.accept {
            PendingAccept::None => {}
            PendingAccept::Accept => {
                if poll_once(self.bus.control_accept()).is_some() {
                    self.ctrl.accept = PendingAccept::None;
                }
            }
            PendingAccept::SetAddress(addr) => {
                if poll_once(self.bus.control_accept_set_address(addr)).is_some() {
                    self.ctrl.accept = PendingAccept::None;
                }
            }
        }
    }

    fn issue_accept(&mut self) {
        self.ctrl.accept = PendingAccept::Accept;
        self.poll_accept();
    }

    fn issue_accept_set_address(&mut self, addr: u8) {
        self.ctrl.accept = PendingAccept::SetAddress(addr);
        self.poll_accept();
    }

    fn issue_reject(&mut self) {
        let _ = poll_once(self.bus.control_reject());
    }

    fn queue_control_in(&mut self, data: &[u8], w_length: u16) {
        let requested = w_length as usize;
        let len = data.len().min(requested).min(CTRL_IN_BUF_LEN);
        if len == 0 {
            self.issue_accept();
            return;
        }
        self.ctrl_in_buf[..len].copy_from_slice(&data[..len]);
        self.ctrl.in_len = len;
        self.ctrl.in_off = 0;
        self.ctrl.in_zlp = len < requested && (len & (BULK_MPS - 1)) == 0;
        self.poll_control_in();
    }

    fn handle_setup(&mut self, raw: [u8; 8]) {
        self.ctrl.clear();
        let setup = Setup::parse(raw);
        match setup.kind {
            0 => self.handle_standard(setup),
            1 => self.handle_class(setup),
            _ => self.issue_reject(),
        }
    }

    fn handle_standard(&mut self, setup: Setup) {
        match setup.request {
            REQ_GET_STATUS => self.standard_get_status(setup),
            REQ_CLEAR_FEATURE => self.standard_feature(setup, false),
            REQ_SET_FEATURE => self.standard_feature(setup, true),
            REQ_SET_ADDRESS => {
                if setup.dir_in || setup.recipient != 0 || setup.length != 0 || setup.value > 127 {
                    self.issue_reject();
                } else {
                    self.issue_accept_set_address(setup.value as u8);
                }
            }
            REQ_GET_DESCRIPTOR => self.standard_get_descriptor(setup),
            REQ_SET_CONFIGURATION => self.standard_set_configuration(setup),
            REQ_GET_INTERFACE => self.standard_get_interface(setup),
            REQ_SET_INTERFACE => self.standard_set_interface(setup),
            _ => self.issue_reject(),
        }
    }

    fn standard_get_descriptor(&mut self, setup: Setup) {
        if !setup.dir_in || setup.recipient != 0 {
            self.issue_reject();
            return;
        }
        let desc_type = (setup.value >> 8) as u8;
        let desc_index = (setup.value & 0xFF) as u8;
        match (desc_type, desc_index) {
            (DESC_DEVICE, 0) => self.queue_control_in(&DEVICE_DESC, setup.length),
            (DESC_CONFIGURATION, 0) => self.queue_control_in(&CONFIG_DESC, setup.length),
            (DESC_STRING, 0) => self.queue_control_in(&LANG_DESC, setup.length),
            (DESC_STRING, 1) => self.queue_control_in(&MANUFACTURER_DESC, setup.length),
            (DESC_STRING, 2) => self.queue_control_in(&PRODUCT_DESC, setup.length),
            (DESC_STRING, 3 | 4) => {
                let mac = self.mac_desc;
                self.queue_control_in(&mac, setup.length);
            }
            _ => self.issue_reject(),
        }
    }

    fn standard_set_configuration(&mut self, setup: Setup) {
        if setup.dir_in || setup.recipient != 0 || setup.length != 0 {
            self.issue_reject();
            return;
        }
        match setup.value {
            0 => {
                self.configured = false;
                self.data_alt = 0;
                self.notify_stage = 0;
                self.rx_ntb_len = 0;
                self.rx_ntb_ready = false;
                self.tx_ntb_len = 0;
                self.tx_ntb_off = 0;
                self.tx_ntb_started = false;
                self.tx_ntb_zlp = false;
                let _ = poll_once(self.bus.endpoint_set_enabled(EP1_IN, false));
                let _ = poll_once(self.bus.endpoint_set_enabled(EP2_IN, false));
                self.issue_accept();
            }
            1 => {
                self.configured = true;
                self.data_alt = 0;
                self.notify_stage = 0;
                let _ = poll_once(self.bus.endpoint_set_enabled(EP1_IN, true));
                self.issue_accept();
            }
            _ => self.issue_reject(),
        }
    }

    fn standard_get_interface(&mut self, setup: Setup) {
        if !setup.dir_in || setup.recipient != 1 || setup.index > 1 {
            self.issue_reject();
            return;
        }
        let alt = if setup.index == 1 { self.data_alt } else { 0 };
        self.queue_control_in(&[alt], setup.length);
    }

    fn standard_set_interface(&mut self, setup: Setup) {
        if setup.dir_in || setup.recipient != 1 || setup.length != 0 {
            self.issue_reject();
            return;
        }
        match (setup.index, setup.value) {
            (0, 0) => self.issue_accept(),
            (1, 0) => {
                self.data_alt = 0;
                self.notify_stage = 0;
                self.rx_ntb_len = 0;
                self.rx_ntb_ready = false;
                self.tx_ntb_len = 0;
                self.tx_ntb_off = 0;
                self.tx_ntb_started = false;
                self.tx_ntb_zlp = false;
                let _ = poll_once(self.bus.endpoint_set_enabled(EP2_IN, false));
                self.issue_accept();
            }
            (1, 1) => {
                self.data_alt = 1;
                self.notify_stage = 0;
                self.rx_ntb_len = 0;
                self.rx_ntb_ready = false;
                self.tx_ntb_len = 0;
                self.tx_ntb_off = 0;
                self.tx_ntb_started = false;
                self.tx_ntb_zlp = false;
                // Do not re-enable `EP1_IN` here: it belongs to Comm Interface 0 and was
                // enabled on `SET_CONFIGURATION(1)`; re-enabling resets its DATA0 toggle.
                let _ = poll_once(self.bus.endpoint_set_enabled(EP2_OUT, true));
                let _ = poll_once(self.bus.endpoint_set_enabled(EP2_IN, true));
                // Drain any stale packet left in EP2 OUT before activation.
                let mut junk = [0u8; BULK_MPS];
                let _ = poll_once(self.ep_out.read_transfer(&mut junk));
                self.issue_accept();
            }
            _ => self.issue_reject(),
        }
    }

    fn standard_get_status(&mut self, setup: Setup) {
        if !setup.dir_in {
            self.issue_reject();
            return;
        }
        let status: [u8; 2] = match setup.recipient {
            0 => [0, 0],
            1 if setup.index <= 1 => [0, 0],
            2 => {
                let addr = EndpointAddress::from((setup.index & 0xFF) as u8);
                if !is_valid_ep(addr) {
                    self.issue_reject();
                    return;
                }
                [u8::from(self.bus.endpoint_is_stalled(addr)), 0]
            }
            _ => {
                self.issue_reject();
                return;
            }
        };
        self.queue_control_in(&status, setup.length);
    }

    fn standard_feature(&mut self, setup: Setup, set: bool) {
        if setup.dir_in || setup.length != 0 {
            self.issue_reject();
            return;
        }
        match setup.recipient {
            2 if setup.value == 0 => {
                let addr = EndpointAddress::from((setup.index & 0xFF) as u8);
                if !is_valid_ep(addr) || (set && addr.index() == 0) {
                    self.issue_reject();
                    return;
                }
                if addr.index() != 0 {
                    let _ = poll_once(self.bus.endpoint_set_stalled(addr, set));
                    if !set && addr == EP2_OUT && self.is_link_up() {
                        let _ = poll_once(self.bus.endpoint_set_enabled(EP2_OUT, true));
                    }
                }
                self.issue_accept();
            }
            0 if !set && setup.value == 1 => self.issue_accept(),
            _ => self.issue_reject(),
        }
    }

    fn handle_class(&mut self, setup: Setup) {
        if setup.recipient != 1 || setup.index > 1 {
            self.issue_reject();
            return;
        }
        match setup.request {
            NCM_GET_NTB_PARAMETERS if setup.dir_in => {
                let params = Ntb16Params::STANDARD.encode_response();
                self.queue_control_in(&params, setup.length);
            }
            NCM_GET_NTB_FORMAT if setup.dir_in => {
                self.queue_control_in(&0u16.to_le_bytes(), setup.length);
            }
            NCM_SET_NTB_FORMAT if !setup.dir_in && setup.length == 0 && setup.value == 0 => {
                self.issue_accept();
            }
            NCM_GET_NTB_INPUT_SIZE if setup.dir_in => {
                let sz = (self.ntb_in_max_size as u32).to_le_bytes();
                self.queue_control_in(&sz, setup.length);
            }
            NCM_SET_NTB_INPUT_SIZE if !setup.dir_in && setup.length == 4 => {
                self.ctrl.out = CtrlOut::SetNtbInputSize;
                self.poll_control_out();
            }
            NCM_GET_MAX_DATAGRAM_SIZE if setup.dir_in => {
                let sz = self.max_datagram_size.to_le_bytes();
                self.queue_control_in(&sz, setup.length);
            }
            NCM_SET_MAX_DATAGRAM_SIZE if !setup.dir_in && setup.length == 2 => {
                self.ctrl.out = CtrlOut::SetMaxDatagramSize;
                self.poll_control_out();
            }
            NCM_SET_ETH_PACKET_FILTER if !setup.dir_in && setup.length == 0 => {
                if self.is_link_up() {
                    self.notify_stage = 0;
                }
                self.issue_accept();
            }
            _ => self.issue_reject(),
        }
    }
}
