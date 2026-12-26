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
