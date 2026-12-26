//! Layer 2: Bare-metal `SoC` radio HALs (`esp32` and `esp32s3`) and dual-core SPSC queues.
//!
//! All `unsafe` MMIO, ROM FFI, PIE SIMD assembly, and DMA bank aliasing invariants are
//! strictly isolated inside this module so portable crates and firmware apps remain safe Rust.
#![allow(unsafe_code)]

#[cfg(feature = "esp32")]
pub mod esp32;
#[cfg(feature = "esp32s3")]
pub mod esp32s3;
#[cfg(feature = "esp32s3")]
pub mod pie;
pub mod spsc;

#[cfg(feature = "esp32")]
pub use esp32::SocRadio;
#[cfg(feature = "esp32s3")]
pub use esp32s3::SocRadio;

/// Returns `(_bss_end, hardware_dma_bank_base)` so boot code and [`SocRadio::new`] can
/// verify that statically allocated buffers never collide with hardware IQ DMA SRAM.
#[must_use]
pub fn bss_dma_bounds() -> (usize, usize) {
    unsafe extern "C" {
        static _bss_end: u8;
    }
    let bss_end = core::ptr::addr_of!(_bss_end) as usize;
    #[cfg(feature = "esp32")]
    let dma_base = esp32::DUMP_BASE;
    #[cfg(feature = "esp32s3")]
    let dma_base = esp32s3::BANK0;
    (bss_end, dma_base)
}

/// Emergency lock-free UART0 FIFO writer for the panic handler (writes directly to
/// `UART0_FIFO` after waiting for TX FIFO space so panics on either core are visible).
pub fn uart_emergency_write_str(s: &str) {
    #[cfg(feature = "esp32")]
    const UART0_BASE: usize = 0x3FF4_0000;
    #[cfg(feature = "esp32s3")]
    const UART0_BASE: usize = 0x6000_0000;
    const UART0_FIFO: *mut u32 = UART0_BASE as *mut u32;
    const UART0_STATUS: *const u32 = (UART0_BASE + 0x1C) as *const u32;
    for &b in s.as_bytes() {
        // SAFETY: `UART0` was initialized in `init_app`; bits 23:16 hold TX FIFO byte count.
        unsafe {
            while ((core::ptr::read_volatile(UART0_STATUS) >> 16) & 0xFF) >= 120 {}
            core::ptr::write_volatile(UART0_FIFO, u32::from(b));
        }
    }
}
