//! Bare-metal `ESP32-S3` Full-Speed (`12 Mbps`) USB-OTG CDC-ACM serial driver.
//!
//! Wraps `esp-hal`'s [`esp_hal::usb::otg::embassy_usb_device`] driver (Synopsys DWC2
//! OTG core) and drives it synchronously from a polled loop with no async executor.
//! Every `embassy-usb-driver` future is polled once per [`UsbOtgSerial::poll`] call
//! with [`core::task::Waker::noop`], and all persistent transfer state lives in this
//! driver or in the hardware registers.
//!
//! Data path:
//! - Bulk OUT (`EP2`) packets are drained into a 4,096-byte RX ring buffer.
//! - Bulk IN (`EP2`) packets are pumped from a 4,096-byte TX ring buffer, emitting a
//!   zero-length packet when a full 64-byte chunk empties the ring.

use core::future::Future;
use core::task::{Context, Poll, Waker};

use embassy_usb_driver::{
    Bus as _, Direction, Driver as _, EndpointAddress, EndpointConfig, EndpointError,
    EndpointIn as _, EndpointInterval, EndpointOut as _, EndpointType, Event,
};
use esp_hal::peripherals::{GPIO19, GPIO20, USB_FS};
use esp_hal::usb::otg::Usb;
use esp_hal::usb::otg::embassy_usb_device::{Bus, Config, Driver};
use static_cell::StaticCell;

/// Recommended caller-owned endpoint OUT buffer size for [`UsbOtgSerial::new`].
///
/// The driver needs 128 bytes for the control (`EP0`) and Bulk OUT (`EP2`) packets;
/// 512 bytes leaves headroom and matches the `StaticCell`/`ConstStaticCell` pattern
/// used by the rest of the HAL.
pub const USB_OTG_EP_OUT_BUF_LEN: usize = 512;

/// Size of the internal RX and TX ring buffers, in bytes (power of two).
const RING_LEN: usize = 4_096;
/// Mask for wrapping power-of-two ring indices.
const RING_MASK: usize = RING_LEN - 1;

/// USB Full-Speed control endpoint max packet size.
const CONTROL_MPS: u16 = 64;
/// USB Full-Speed Bulk endpoint max packet size.
const BULK_MPS: usize = 64;
/// USB Full-Speed Interrupt IN notification endpoint max packet size.
const CDC_NOTIFY_MPS: u16 = 8;
/// USB Full-Speed Interrupt IN notification endpoint polling interval, in milliseconds.
const CDC_NOTIFY_INTERVAL_MS: u8 = 16;

/// Maximum number of bus events processed in one [`UsbOtgSerial::poll`] call.
const EVENTS_PER_POLL: usize = 4;
/// Maximum number of Bulk OUT packets drained in one [`UsbOtgSerial::poll`] call.
const RX_DRAIN_LIMIT: usize = 16;

/// CDC line coding payload length (`dwDTERate` + format + parity + data bits).
const LINE_CODING_LEN: usize = 7;
/// Staging buffer capacity for control IN responses (the 75-byte configuration
/// descriptor is the largest response).
const CTRL_IN_BUF_LEN: usize = 80;

/// Default CDC line coding: 9,600 baud, 1 stop bit, no parity, 8 data bits.
const DEFAULT_LINE_CODING: [u8; LINE_CODING_LEN] = [0x80, 0x25, 0x00, 0x00, 0x00, 0x00, 0x08];

/// USB endpoint addresses used by the CDC-ACM interface.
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

/// CDC-ACM class request codes (PSTN subclass).
const CDC_SET_LINE_CODING: u8 = 0x20;
const CDC_GET_LINE_CODING: u8 = 0x21;
const CDC_SET_CONTROL_LINE_STATE: u8 = 0x22;
const CDC_SEND_BREAK: u8 = 0x23;

/// DWC2 `DIEPCTL0` register offset within the OTG register block (`DIEPCTL(n) = +n*32`).
const DIEPCTL0_OFFSET: usize = 0x0900;
/// DWC2 `DTXFSTS0` register offset within the OTG register block (`DTXFSTS(n) = +n*32`).
const DTXFSTS0_OFFSET: usize = 0x0918;
/// DWC2 `DIEPCTL.EPENA` bit (endpoint enable / active).
const DIEPCTL_EPENA: u32 = 1 << 31;

/// USB 2.0 device descriptor: VID `0x303A`, PID `0x4001`, CDC-ACM IAD triple.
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
    0x01, 0x40, // idProduct = 0x4001
    0x00, 0x01, // bcdDevice = 1.00
    1,          // iManufacturer
    2,          // iProduct
    3,          // iSerialNumber
    1,          // bNumConfigurations
];

/// USB 2.0 configuration descriptor set: IAD + CDC Communication interface
/// (`EP1` Interrupt IN) + CDC Data interface (`EP2` Bulk OUT/IN). Total: 75 bytes.
#[rustfmt::skip]
const CONFIG_DESC: [u8; 75] = [
    // Configuration descriptor (9 bytes)
    9, 0x02, 75, 0x00, // wTotalLength = 75
    2,    // bNumInterfaces
    1,    // bConfigurationValue
    0,    // iConfiguration
    0x80, // bmAttributes: bus powered, no remote wakeup
    0xFA, // bMaxPower: 500 mA
    // Interface Association Descriptor (8 bytes)
    8, 0x0B, 0, 2, 0x02, 0x02, 0x01, 0,
    // Interface 0: CDC Communication Class (9 bytes)
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    // CDC Header Functional Descriptor (5 bytes)
    5, 0x24, 0x00, 0x10, 0x01,
    // CDC Call Management Functional Descriptor (5 bytes)
    5, 0x24, 0x01, 0x00, 0x01,
    // CDC ACM Functional Descriptor (4 bytes): line coding + control line state + break
    4, 0x24, 0x02, 0x06,
    // CDC Union Functional Descriptor (5 bytes): control IF 0, data IF 1
    5, 0x24, 0x06, 0x00, 0x01,
    // Endpoint 1 IN: Interrupt, 8 bytes, 16 ms (7 bytes)
    7, 0x05, 0x81, 0x03, 8, 0x00, 16,
    // Interface 1: CDC Data Class (9 bytes)
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    // Endpoint 2 OUT: Bulk, 64 bytes (7 bytes)
    7, 0x05, 0x02, 0x02, 64, 0x00, 0,
    // Endpoint 2 IN: Bulk, 64 bytes (7 bytes)
    7, 0x05, 0x82, 0x02, 64, 0x00, 0,
];

/// String descriptor 0: English (United States), `0x0409`.
const LANG_DESC: [u8; 4] = [4, 0x03, 0x09, 0x04];

/// String descriptor 1: manufacturer `"esp32-sdr-rs"`.
const MANUFACTURER_DESC: [u8; 26] = [
    26, 0x03, b'e', 0, b's', 0, b'p', 0, b'3', 0, b'2', 0, b'-', 0, b's', 0, b'd', 0, b'r', 0,
    b'-', 0, b'r', 0, b's', 0,
];

/// String descriptor 2: product `"ESP32-S3 SDR CDC"`.
const PRODUCT_DESC: [u8; 34] = [
    34, 0x03, b'E', 0, b'S', 0, b'P', 0, b'3', 0, b'2', 0, b'-', 0, b'S', 0, b'3', 0, b' ', 0,
    b'S', 0, b'D', 0, b'R', 0, b' ', 0, b'C', 0, b'D', 0, b'C', 0,
];

/// Encodes a 6-byte MAC address as a 12-char UTF-16LE USB string descriptor (26 bytes).
fn encode_mac_serial_desc(mac: [u8; 6]) -> [u8; 26] {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut desc = [0u8; 26];
    desc[0] = 26;
    desc[1] = DESC_STRING;
    for (i, &b) in mac.iter().enumerate() {
        desc[2 + i * 4] = HEX[(b >> 4) as usize];
        desc[2 + i * 4 + 2] = HEX[(b & 0x0F) as usize];
    }
    desc
}

/// Compile-time check that the largest control IN response fits in the staging buffer.
const _: () = assert!(CONFIG_DESC.len() <= CTRL_IN_BUF_LEN);

/// Type-erased IN endpoint handle for the ESP32-S3 USB-OTG driver.
type OtgEpIn<'d> = <Driver<'d> as embassy_usb_driver::Driver<'d>>::EndpointIn;
/// Type-erased OUT endpoint handle for the ESP32-S3 USB-OTG driver.
type OtgEpOut<'d> = <Driver<'d> as embassy_usb_driver::Driver<'d>>::EndpointOut;

/// Polls `future` exactly once using the zero-cost no-op waker.
///
/// Returns `Some(output)` if the future completed, or `None` if it is still pending.
/// Every call site in this module is cancel-safe while pending (see the individual
/// helper methods for the hardware-state invariants).
fn poll_once<F: Future>(future: F) -> Option<F::Output> {
    let mut future = core::pin::pin!(future);
    let mut cx = Context::from_waker(Waker::noop());
    match future.as_mut().poll(&mut cx) {
        Poll::Ready(output) => Some(output),
        Poll::Pending => None,
    }
}

/// Returns available TX FIFO bytes when IN endpoint `ep` is idle (`DIEPCTL.EPENA == 0`),
/// or `None` while a transfer is still active.
#[inline]
fn ep_in_idle_fifo_bytes(ep: usize) -> Option<usize> {
    // SAFETY: `USB_FS::PTR` is the memory-mapped DWC2 OTG register block for the ESP32-S3;
    // `DIEPCTL(ep)` (`+0x900 + ep*32`) and `DTXFSTS(ep)` (`+0x918 + ep*32`) are 32-bit
    // status-readable registers with no read side effects.
    unsafe {
        let base = USB_FS::<'static>::PTR.cast_mut().cast::<u32>();
        let ctl = base.add((DIEPCTL0_OFFSET + ep * 32) / 4).read_volatile();
        if ctl & DIEPCTL_EPENA != 0 {
            return None;
        }
        let fsts = base.add((DTXFSTS0_OFFSET + ep * 32) / 4).read_volatile();
        Some(((fsts & 0xFFFF) as usize) * 4)
    }
}

/// Returns `true` while endpoint 0 IN still has an armed packet in flight.
fn ep0_in_busy() -> bool {
    ep_in_idle_fifo_bytes(0).is_none()
}

/// Power-of-two byte ring buffer with a fixed 4 KiB backing array.
struct ByteRing {
    buf: [u8; RING_LEN],
    head: usize,
    tail: usize,
    len: usize,
}

impl ByteRing {
    /// Discards all queued bytes.
    fn clear(&mut self) {
        self.head = 0;
        self.tail = 0;
        self.len = 0;
    }

    /// Returns `true` when no bytes are queued.
    const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Copies as many bytes as fit, counting overflow bytes in `drops`.
    fn push_bytes(&mut self, data: &[u8], drops: &mut u32) {
        let accepted = self.write_chunk(data);
        let dropped = data.len() - accepted;
        if dropped > 0 {
            *drops = drops.saturating_add(dropped as u32);
        }
    }

    /// Copies up to the free capacity of the ring and returns bytes accepted.
    fn write_chunk(&mut self, data: &[u8]) -> usize {
        let free = RING_LEN - self.len;
        let take = data.len().min(free);
        for &byte in &data[..take] {
            self.buf[self.head] = byte;
            self.head = (self.head + 1) & RING_MASK;
        }
        self.len += take;
        take
    }

    /// Pops one byte, if any.
    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let byte = self.buf[self.tail];
        self.tail = (self.tail + 1) & RING_MASK;
        self.len -= 1;
        Some(byte)
    }

    /// Pops up to `dst.len()` bytes into `dst` and returns the count.
    fn pop_into(&mut self, dst: &mut [u8]) -> usize {
        let take = dst.len().min(self.len);
        for slot in &mut dst[..take] {
            *slot = self.buf[self.tail];
            self.tail = (self.tail + 1) & RING_MASK;
        }
        self.len -= take;
        take
    }
}

/// Parsed USB 2.0 SETUP packet.
#[derive(Clone, Copy)]
struct Setup {
    /// Request direction (`bmRequestType` bit 7): `true` = device-to-host.
    dir_in: bool,
    /// Request type (`bmRequestType` bits 6..5): 0 standard, 1 class, 2 vendor.
    kind: u8,
    /// Request recipient (`bmRequestType` bits 4..0): 0 device, 1 interface, 2 endpoint.
    recipient: u8,
    /// `bRequest`.
    request: u8,
    /// `wValue` (little-endian).
    value: u16,
    /// `wIndex` (little-endian).
    index: u16,
    /// `wLength` (little-endian).
    length: u16,
}

impl Setup {
    /// Parses a raw 8-byte SETUP packet.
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

/// In-progress control OUT data stage (currently only `SET_LINE_CODING`).
#[derive(Clone, Copy, PartialEq, Eq)]
enum CtrlOut {
    /// No control OUT data stage in progress.
    Idle,
    /// Waiting for the 7-byte `SET_LINE_CODING` payload.
    SetLineCoding,
}

/// Pending control status stage that needs to be armed on `EP0` IN.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingAccept {
    /// No status stage pending.
    None,
    /// Arm a zero-length status IN packet (`control_accept`).
    Accept,
    /// Update the device address and then arm the status IN packet.
    SetAddress(u8),
}

/// Persistent EP0 control-transfer state machine.
struct ControlState {
    /// Pending control OUT data stage.
    out: CtrlOut,
    /// Total bytes of the current control IN data stage.
    in_len: usize,
    /// Bytes of the control IN data stage already handed to the endpoint.
    in_off: usize,
    /// Whether a zero-length packet must follow the control IN data.
    in_zlp: bool,
    /// Pending control status stage.
    accept: PendingAccept,
}

impl ControlState {
    /// Returns an idle control state.
    const fn new() -> Self {
        Self {
            out: CtrlOut::Idle,
            in_len: 0,
            in_off: 0,
            in_zlp: false,
            accept: PendingAccept::None,
        }
    }

    /// Abandons any control transfer in progress.
    fn clear(&mut self) {
        self.out = CtrlOut::Idle;
        self.in_len = 0;
        self.in_off = 0;
        self.in_zlp = false;
        self.accept = PendingAccept::None;
    }
}

/// Polled USB-OTG CDC-ACM serial device.
///
/// All state is stored inline so the value can live in static `.bss`
/// (`ConstStaticCell`) or be owned by Core 0. The driver has no heap usage and
/// never blocks.
pub struct UsbOtgSerial<'d> {
    bus: Bus<'d>,
    ep_out: OtgEpOut<'d>,
    ep_in: OtgEpIn<'d>,
    configured: bool,
    rx: ByteRing,
    tx: ByteRing,
    tx_stage: [u8; BULK_MPS],
    tx_stage_len: usize,
    tx_zlp: bool,
    dropped_rx: u32,
    line_coding: [u8; LINE_CODING_LEN],
    control_line_state: u8,
    break_ms: u16,
    serial_desc: [u8; 26],
    ctrl: ControlState,
    ctrl_out_buf: [u8; LINE_CODING_LEN],
    ctrl_in_buf: [u8; CTRL_IN_BUF_LEN],
}

/// Unpolled handle to a statically initialized [`UsbOtgSerial`] that may be moved across
/// cores before the DWC2 `USB` interrupt is bound.
///
/// [`UsbOtgSerial`] itself is `!Send` so safe code can never call [`UsbOtgSerial::poll`] on
/// Core 0 and then send the driver to Core 1. Calling [`Self::into_device`] on the target
/// core yields `&mut UsbOtgSerial`, ensuring the first `poll()` binds the interrupt strictly
/// on the owning core.
pub struct UnstartedUsbOtg<'d>(&'d mut UsbOtgSerial<'d>);

// SAFETY: `UnstartedUsbOtg` can only be constructed by [`UsbOtgSerial::init_unstarted`]
// before any `poll()` call has run `Bus::ensure_init()` / `bind_device_interrupt()`, and it
// owns the unique `&mut` reference to the `USB_FS` peripheral state with no active IRQ.
unsafe impl Send for UnstartedUsbOtg<'_> {}

impl<'d> UnstartedUsbOtg<'d> {
    /// Consumes the unstarted handle on the owning core, returning the `!Send` serial driver.
    #[must_use]
    pub fn into_device(self) -> &'d mut UsbOtgSerial<'d> {
        self.0
    }
}

impl UsbOtgSerial<'static> {
    /// Initializes a [`UsbOtgSerial`] into `cell` without polling or binding interrupts yet,
    /// returning a [`Send`] [`UnstartedUsbOtg`] handle that can be moved to another core
    /// without copying the struct onto that core's stack.
    #[must_use]
    pub fn init_unstarted(
        cell: &'static StaticCell<Self>,
        usb: USB_FS<'static>,
        dp: GPIO20<'static>,
        dm: GPIO19<'static>,
        ep_out_buf: &'static mut [u8],
    ) -> UnstartedUsbOtg<'static> {
        UnstartedUsbOtg(cell.init(Self::new(usb, dp, dm, ep_out_buf)))
    }
}

impl<'d> UsbOtgSerial<'d> {
    /// Creates a new polled USB-OTG CDC-ACM serial device.
    ///
    /// `ep_out_buf` must be at least [`USB_OTG_EP_OUT_BUF_LEN`] bytes and live for
    /// the full lifetime `'d` of this driver (typically a static `StaticCell` /
    /// `ConstStaticCell` buffer).
    ///
    /// # Panics
    ///
    /// Panics if `ep_out_buf` is too small for the control and Bulk OUT endpoints,
    /// or if the OTG core rejects the fixed endpoint/FIFO layout.
    #[must_use]
    pub fn new(usb: USB_FS<'d>, dp: GPIO20<'d>, dm: GPIO19<'d>, ep_out_buf: &'d mut [u8]) -> Self {
        let peri = Usb::new_fs(usb, dp, dm);
        let mut driver = Driver::new(peri, ep_out_buf, Config::default());

        // EP1 IN carries optional CDC notifications. The handle is dropped after
        // allocation; the endpoint remains configured and is enabled via `Bus`.
        let _ep1_in = driver
            .alloc_endpoint_in(&EndpointConfig::new(
                Some(EP1_IN),
                EndpointType::Interrupt,
                CDC_NOTIFY_MPS,
                EndpointInterval::from_ms(CDC_NOTIFY_INTERVAL_MS),
            ))
            .expect("USB-OTG EP1 IN interrupt allocation failed");
        let ep_out = driver
            .alloc_endpoint_out(&EndpointConfig::new(
                Some(EP2_OUT),
                EndpointType::Bulk,
                BULK_MPS as u16,
                EndpointInterval::NONE,
            ))
            .expect("USB-OTG EP2 OUT bulk allocation failed");
        let ep_in = driver
            .alloc_endpoint_in(&EndpointConfig::new(
                Some(EP2_IN),
                EndpointType::Bulk,
                BULK_MPS as u16,
                EndpointInterval::NONE,
            ))
            .expect("USB-OTG EP2 IN bulk allocation failed");

        let bus = driver.start(CONTROL_MPS);
        let raw_mac = esp_hal::efuse::base_mac_address();
        let b = raw_mac.as_bytes();
        let serial_desc = encode_mac_serial_desc([b[0], b[1], b[2], b[3], b[4], b[5]]);

        Self {
            bus,
            ep_out,
            ep_in,
            configured: false,
            rx: ByteRing {
                buf: [0; RING_LEN],
                head: 0,
                tail: 0,
                len: 0,
            },
            tx: ByteRing {
                buf: [0; RING_LEN],
                head: 0,
                tail: 0,
                len: 0,
            },
            tx_stage: [0; BULK_MPS],
            tx_stage_len: 0,
            tx_zlp: false,
            dropped_rx: 0,
            line_coding: DEFAULT_LINE_CODING,
            control_line_state: 0,
            break_ms: 0,
            serial_desc,
            ctrl: ControlState::new(),
            ctrl_out_buf: [0; LINE_CODING_LEN],
            ctrl_in_buf: [0; CTRL_IN_BUF_LEN],
        }
    }

    /// Advances the USB bus state machine, handles control requests, and moves
    /// Bulk OUT/IN packets between the hardware endpoints and the internal rings.
    ///
    /// This method never blocks and never awaits: all futures are polled once with
    /// a no-op waker. Call it frequently from the main loop.
    pub fn poll(&mut self) {
        self.poll_bus();
        self.poll_control_out();
        self.poll_control_in();
        self.poll_accept();
        if self.configured {
            self.poll_rx();
            self.poll_tx();
        }
    }

    /// Pops one received byte from the RX ring without blocking.
    ///
    /// Call [`Self::poll`] periodically to refill the RX ring from `EP2 OUT`.
    #[must_use]
    pub fn try_read_byte(&mut self) -> Option<u8> {
        self.rx.pop()
    }

    /// Enqueues as many bytes as fit in the TX ring without blocking.
    ///
    /// Returns the number of bytes accepted (never more than `data.len()`).
    #[must_use]
    pub fn try_write_chunk(&mut self, data: &[u8]) -> usize {
        self.tx.write_chunk(data)
    }

    /// Returns the cumulative count of RX bytes dropped due to RX ring overflow.
    #[must_use]
    pub const fn rx_drops(&self) -> u32 {
        self.dropped_rx
    }

    /// Returns `true` once the host has completed `SET_CONFIGURATION(1)`.
    #[must_use]
    pub const fn is_configured(&self) -> bool {
        self.configured
    }

    /// Polls bus events and handles SETUP/reset/suspend transitions.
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

    /// Resets all host-session state after a bus reset or VBUS loss.
    fn on_bus_reset(&mut self) {
        self.configured = false;
        self.rx.clear();
        self.tx.clear();
        self.tx_stage_len = 0;
        self.tx_zlp = false;
        self.ctrl.clear();
        self.line_coding = DEFAULT_LINE_CODING;
        self.control_line_state = 0;
        self.break_ms = 0;
    }

    /// Drains completed Bulk OUT packets into the RX ring.
    fn poll_rx(&mut self) {
        let mut packet = [0u8; BULK_MPS];
        for _ in 0..RX_DRAIN_LIMIT {
            match poll_once(self.ep_out.read_transfer(&mut packet)) {
                Some(Ok(len)) => {
                    if len > 0 {
                        let (rx, drops) = (&mut self.rx, &mut self.dropped_rx);
                        rx.push_bytes(&packet[..len], drops);
                    }
                }
                Some(Err(_)) | None => break,
            }
        }
    }

    /// Pumps one pending Bulk IN packet (or ZLP) into the hardware endpoint once `EP2 IN`
    /// is idle and its TX FIFO has space (preventing `InXferGuard::drop` abort stalls).
    fn poll_tx(&mut self) {
        let Some(avail_bytes) = ep_in_idle_fifo_bytes(2) else {
            return;
        };
        if self.tx_stage_len == 0 {
            if !self.tx.is_empty() {
                self.tx_stage_len = self.tx.pop_into(&mut self.tx_stage);
                self.tx_zlp = false;
            } else if self.tx_zlp {
                let ep_in = &mut self.ep_in;
                if matches!(poll_once(ep_in.write_transfer(&[], false)), Some(Ok(()))) {
                    self.tx_zlp = false;
                }
                return;
            } else {
                return;
            }
        }

        let len = self.tx_stage_len;
        if avail_bytes < len.div_ceil(4) * 4 {
            return;
        }
        let ep_in = &mut self.ep_in;
        let chunk = &self.tx_stage[..len];
        if matches!(poll_once(ep_in.write_transfer(chunk, false)), Some(Ok(()))) {
            self.tx_stage_len = 0;
            self.tx_zlp = len == BULK_MPS && self.tx.is_empty();
        }
    }

    /// Advances a pending control OUT data stage (`SET_LINE_CODING`).
    fn poll_control_out(&mut self) {
        if self.ctrl.out != CtrlOut::SetLineCoding {
            return;
        }
        let result = {
            let bus = &mut self.bus;
            poll_once(bus.control_data_out(&mut self.ctrl_out_buf))
        };
        match result {
            Some(Ok(LINE_CODING_LEN)) => {
                self.ctrl.out = CtrlOut::Idle;
                self.line_coding = self.ctrl_out_buf;
                self.issue_accept();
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

    /// Advances a pending control IN data stage one 64-byte packet at a time.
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
            let end = start + chunk_len;
            let bus = &mut self.bus;
            let chunk = &self.ctrl_in_buf[start..end];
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

    /// Retries a pending control status stage until it has been armed.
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

    /// Arms a zero-length control status IN packet.
    fn issue_accept(&mut self) {
        self.ctrl.accept = PendingAccept::Accept;
        self.poll_accept();
    }

    /// Updates the device address and arms the control status IN packet.
    fn issue_accept_set_address(&mut self, addr: u8) {
        self.ctrl.accept = PendingAccept::SetAddress(addr);
        self.poll_accept();
    }

    /// Stalls the control endpoint for an unsupported request.
    fn issue_reject(&mut self) {
        let _ = poll_once(self.bus.control_reject());
    }

    /// Stages a control IN response (clamped to `w_length`) and starts sending it.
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
        self.ctrl.in_zlp = len < requested && len & (BULK_MPS - 1) == 0;
        self.poll_control_in();
    }

    /// Handles a new SETUP packet.
    fn handle_setup(&mut self, raw: [u8; 8]) {
        self.ctrl.clear();
        let setup = Setup::parse(raw);
        match setup.kind {
            0 => self.handle_standard(setup),
            1 => self.handle_class(setup),
            _ => self.issue_reject(),
        }
    }

    /// Handles a standard USB 2.0 device request.
    fn handle_standard(&mut self, setup: Setup) {
        match setup.request {
            REQ_GET_STATUS => self.standard_get_status(setup),
            REQ_CLEAR_FEATURE => self.standard_feature(setup, false),
            REQ_SET_FEATURE => self.standard_feature(setup, true),
            REQ_SET_ADDRESS => self.standard_set_address(setup),
            REQ_GET_DESCRIPTOR => self.standard_get_descriptor(setup),
            REQ_SET_CONFIGURATION => self.standard_set_configuration(setup),
            REQ_GET_INTERFACE => self.standard_get_interface(setup),
            REQ_SET_INTERFACE => self.standard_set_interface(setup),
            _ => self.issue_reject(),
        }
    }

    /// Handles `GET_DESCRIPTOR` for Device, Configuration, and String descriptors.
    fn standard_get_descriptor(&mut self, setup: Setup) {
        if !setup.dir_in || setup.recipient != 0 {
            self.issue_reject();
            return;
        }
        let desc_type = (setup.value >> 8) as u8;
        let desc_index = (setup.value & 0xFF) as u8;
        let data: &[u8] = match (desc_type, desc_index) {
            (DESC_DEVICE, 0) => &DEVICE_DESC,
            (DESC_CONFIGURATION, 0) => &CONFIG_DESC,
            (DESC_STRING, 0) => &LANG_DESC,
            (DESC_STRING, 1) => &MANUFACTURER_DESC,
            (DESC_STRING, 2) => &PRODUCT_DESC,
            (DESC_STRING, 3) => {
                let s = self.serial_desc;
                self.queue_control_in(&s, setup.length);
                return;
            }
            _ => {
                self.issue_reject();
                return;
            }
        };
        self.queue_control_in(data, setup.length);
    }

    /// Handles `SET_ADDRESS`.
    fn standard_set_address(&mut self, setup: Setup) {
        if setup.dir_in || setup.recipient != 0 || setup.length != 0 {
            self.issue_reject();
            return;
        }
        let addr = (setup.value & 0xFF) as u8;
        if addr > 127 {
            self.issue_reject();
            return;
        }
        self.issue_accept_set_address(addr);
    }

    /// Handles `SET_CONFIGURATION(0)` and `SET_CONFIGURATION(1)`.
    fn standard_set_configuration(&mut self, setup: Setup) {
        if setup.dir_in || setup.recipient != 0 || setup.length != 0 {
            self.issue_reject();
            return;
        }
        match setup.value {
            0 => {
                self.configured = false;
                self.rx.clear();
                self.tx.clear();
                self.tx_stage_len = 0;
                self.tx_zlp = false;
                // Leave EP2 OUT enabled: disabling an armed OUT endpoint in the
                // synopsys driver busy-waits for `GOUTNAKEFF` (~1 ms). Re-enabling
                // below re-primes it and `discard_pending_out` drops stale data.
                self.disable_in_endpoints();
                self.issue_accept();
            }
            1 => {
                if !self.configured {
                    self.enable_data_endpoints();
                    self.configured = true;
                    self.discard_pending_out();
                }
                self.issue_accept();
            }
            _ => self.issue_reject(),
        }
    }

    /// Enables the CDC interrupt and bulk data endpoints.
    fn enable_data_endpoints(&mut self) {
        let _ = poll_once(self.bus.endpoint_set_enabled(EP1_IN, true));
        let _ = poll_once(self.bus.endpoint_set_enabled(EP2_OUT, true));
        let _ = poll_once(self.bus.endpoint_set_enabled(EP2_IN, true));
    }

    /// Disables the IN data endpoints without waiting on the OUT endpoint handshake.
    fn disable_in_endpoints(&mut self) {
        let _ = poll_once(self.bus.endpoint_set_enabled(EP1_IN, false));
        let _ = poll_once(self.bus.endpoint_set_enabled(EP2_IN, false));
    }

    /// Drops a stale packet that arrived while the device was unconfigured.
    fn discard_pending_out(&mut self) {
        let mut packet = [0u8; BULK_MPS];
        let _ = poll_once(self.ep_out.read_transfer(&mut packet));
    }

    /// Handles `GET_STATUS` for device, interface, or endpoint recipients.
    fn standard_get_status(&mut self, setup: Setup) {
        if !setup.dir_in {
            self.issue_reject();
            return;
        }
        let status: [u8; 2] = match setup.recipient {
            0 => [0, 0],
            1 => {
                if setup.index > 1 {
                    self.issue_reject();
                    return;
                }
                [0, 0]
            }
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

    /// Handles `CLEAR_FEATURE` / `SET_FEATURE` for endpoint halt and device remote wakeup.
    fn standard_feature(&mut self, setup: Setup, set: bool) {
        if setup.dir_in || setup.length != 0 {
            self.issue_reject();
            return;
        }
        match setup.recipient {
            2 => {
                if setup.value != 0 {
                    self.issue_reject();
                    return;
                }
                let addr = EndpointAddress::from((setup.index & 0xFF) as u8);
                if !is_valid_ep(addr) {
                    self.issue_reject();
                    return;
                }
                if set {
                    if addr.index() == 0 {
                        self.issue_reject();
                        return;
                    }
                    let _ = poll_once(self.bus.endpoint_set_stalled(addr, true));
                } else if addr.index() != 0 {
                    let _ = poll_once(self.bus.endpoint_set_stalled(addr, false));
                    if addr == EP2_OUT && self.configured {
                        let _ = poll_once(self.bus.endpoint_set_enabled(EP2_OUT, true));
                    }
                }
                self.issue_accept();
            }
            0 => {
                if !set && setup.value == 1 {
                    self.issue_accept();
                } else {
                    self.issue_reject();
                }
            }
            _ => self.issue_reject(),
        }
    }

    /// Handles `GET_INTERFACE` (only alternate setting 0 exists).
    fn standard_get_interface(&mut self, setup: Setup) {
        if !setup.dir_in || setup.index > 1 {
            self.issue_reject();
            return;
        }
        let alt_setting = [0u8; 1];
        self.queue_control_in(&alt_setting, setup.length);
    }

    /// Handles `SET_INTERFACE` (only alternate setting 0 exists).
    fn standard_set_interface(&mut self, setup: Setup) {
        if setup.dir_in || setup.length != 0 || setup.value != 0 || setup.index > 1 {
            self.issue_reject();
            return;
        }
        self.issue_accept();
    }

    /// Handles CDC-ACM class requests on the communication/data interfaces.
    fn handle_class(&mut self, setup: Setup) {
        if setup.recipient != 1 || setup.index > 1 {
            self.issue_reject();
            return;
        }
        match setup.request {
            CDC_SET_LINE_CODING => {
                if setup.dir_in || setup.length != LINE_CODING_LEN as u16 {
                    self.issue_reject();
                    return;
                }
                self.ctrl.out = CtrlOut::SetLineCoding;
                self.poll_control_out();
            }
            CDC_GET_LINE_CODING => {
                if !setup.dir_in {
                    self.issue_reject();
                    return;
                }
                let coding = self.line_coding;
                self.queue_control_in(&coding, setup.length);
            }
            CDC_SET_CONTROL_LINE_STATE => {
                if setup.dir_in || setup.length != 0 {
                    self.issue_reject();
                    return;
                }
                self.control_line_state = (setup.value & 0x0003) as u8;
                self.issue_accept();
            }
            CDC_SEND_BREAK => {
                if setup.dir_in || setup.length != 0 {
                    self.issue_reject();
                    return;
                }
                self.break_ms = setup.value;
                self.issue_accept();
            }
            _ => self.issue_reject(),
        }
    }
}

/// Returns `true` if `addr` is one of the endpoints implemented by this device.
fn is_valid_ep(addr: EndpointAddress) -> bool {
    match addr.index() {
        0 | 2 => true,
        1 => addr.direction() == Direction::In,
        _ => false,
    }
}
