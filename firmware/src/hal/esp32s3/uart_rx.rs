//! IRAM-resident hardware-interrupt-backed `UART0` RX ring buffer (`ESP32-S3`).
//!
//! Prevents the 128-byte `UART0` hardware RX FIFO from overflowing while Core 0 is
//! modulating/transmitting `40 MS/s` RF bursts (`~0.5-2.5 ms`), enabling sustained
//! full-duplex `921,600..=2,000,000` baud modem streaming with zero dropped bytes.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use esp_hal::uart::{Config as UartConfig, RxConfig, Uart, UartInterrupt};

const UART0_FIFO_REG: usize = 0x6000_0000;
const UART0_INT_CLR_REG: usize = 0x6000_0010;
const UART0_STATUS_REG: usize = 0x6000_001C;
const UART0_RX_INT_CLR_MASK: u32 = (1 << 0) | (1 << 4) | (1 << 8); // FULL | OVF | TOUT

/// Power-of-two IRAM-fed UART0 RX ring capacity (`2,048 B` = `> 22 ms` @ `921,600` baud).
const RING_LEN: usize = 2_048;
const RING_MASK: usize = RING_LEN - 1;

struct RxByteRing {
    head: AtomicUsize,
    tail: AtomicUsize,
    buf: UnsafeCell<[u8; RING_LEN]>,
}

// SAFETY: Only the UART0 ISR writes `buf[head & MASK]` and advances `head`; only Core 0
// main-loop reads `buf[tail & MASK]` and advances `tail`.
unsafe impl Sync for RxByteRing {}

static UART0_RX_RING: RxByteRing = RxByteRing {
    head: AtomicUsize::new(0),
    tail: AtomicUsize::new(0),
    buf: UnsafeCell::new([0; RING_LEN]),
};

static UART0_RX_DROPS: AtomicU32 = AtomicU32::new(0);

#[esp_hal::handler(priority = esp_hal::interrupt::Priority::Priority2)]
fn uart0_rx_isr() {
    let mut head = UART0_RX_RING.head.load(Ordering::Relaxed);
    let tail = UART0_RX_RING.tail.load(Ordering::Acquire);
    // SAFETY: ESP32-S3 UART0 MMIO FIFO/STATUS/INT_CLR registers; ISR is sole producer of `head`.
    unsafe {
        let buf = (*UART0_RX_RING.buf.get()).as_mut_ptr();
        while (core::ptr::read_volatile(UART0_STATUS_REG as *const u32) & 0x3FF) != 0 {
            let b = core::ptr::read_volatile(UART0_FIFO_REG as *const u32) as u8;
            if head.wrapping_sub(tail) < RING_LEN {
                *buf.add(head & RING_MASK) = b;
                head = head.wrapping_add(1);
            } else {
                UART0_RX_DROPS.fetch_add(1, Ordering::Relaxed);
            }
        }
        core::ptr::write_volatile(UART0_INT_CLR_REG as *mut u32, UART0_RX_INT_CLR_MASK);
    }
    UART0_RX_RING.head.store(head, Ordering::Release);
}

/// Configures `UART0` RX FIFO full/timeout thresholds and attaches the IRAM RX ring ISR.
pub fn install_uart0_rx_ring(uart: &mut Uart<'_, esp_hal::Blocking>, baud: u32) {
    let rx_cfg = RxConfig::default()
        .with_fifo_full_threshold(64)
        .with_timeout(4);
    let _ = uart.apply_config(&UartConfig::default().with_baudrate(baud).with_rx(rx_cfg));
    UART0_RX_RING.head.store(0, Ordering::Relaxed);
    UART0_RX_RING.tail.store(0, Ordering::Relaxed);
    UART0_RX_DROPS.store(0, Ordering::Relaxed);
    uart.set_interrupt_handler(uart0_rx_isr);
    uart.listen(UartInterrupt::RxFifoFull | UartInterrupt::RxTimeout);
}

/// Pops one byte from the ISR-backed `UART0` RX ring without blocking.
#[inline]
#[must_use]
pub fn uart0_rx_try_pop() -> Option<u8> {
    let tail = UART0_RX_RING.tail.load(Ordering::Relaxed);
    let head = UART0_RX_RING.head.load(Ordering::Acquire);
    if tail == head {
        return None;
    }
    // SAFETY: `tail != head` after `Acquire` guarantees `buf[tail & MASK]` was written by ISR.
    let b = unsafe { (*UART0_RX_RING.buf.get())[tail & RING_MASK] };
    UART0_RX_RING
        .tail
        .store(tail.wrapping_add(1), Ordering::Release);
    Some(b)
}

/// Returns cumulative bytes dropped if the 2 KiB software ring ever overflowed.
#[inline]
#[must_use]
pub fn uart0_rx_drops() -> u32 {
    UART0_RX_DROPS.load(Ordering::Relaxed)
}
