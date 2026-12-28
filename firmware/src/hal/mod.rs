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

#[repr(C)]
union ModemScratchUnion<
    const OFDM_VIT: usize,
    const OFDM_HARQ: usize,
    const MSK_FM: usize,
    const MSK_VIT: usize,
    const MAX_WIRE: usize,
> {
    ofdm: core::mem::ManuallyDrop<sdr_link::OfdmScratch<OFDM_VIT, OFDM_HARQ, MAX_WIRE>>,
    msk: core::mem::ManuallyDrop<sdr_link::MskScratch<MSK_FM, MSK_VIT, MAX_WIRE>>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ActiveModemScratch {
    Ofdm,
    Msk,
}

/// Safe mutually-exclusive static storage sharing `.bss` between `OfdmScratch` and
/// `MskScratch` (`max(sizeof(Ofdm), sizeof(Msk))` instead of `sum`), saving ~18 KiB DRAM
/// with zero stack temporaries on MCS tier switch.
pub struct SharedModemScratch<
    const OFDM_VIT: usize,
    const OFDM_HARQ: usize,
    const MSK_FM: usize,
    const MSK_VIT: usize,
    const MAX_WIRE: usize,
> {
    active: ActiveModemScratch,
    harq_combines_total: u32,
    storage: ModemScratchUnion<OFDM_VIT, OFDM_HARQ, MSK_FM, MSK_VIT, MAX_WIRE>,
}

impl<
    const OFDM_VIT: usize,
    const OFDM_HARQ: usize,
    const MSK_FM: usize,
    const MSK_VIT: usize,
    const MAX_WIRE: usize,
> Default for SharedModemScratch<OFDM_VIT, OFDM_HARQ, MSK_FM, MSK_VIT, MAX_WIRE>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<
    const OFDM_VIT: usize,
    const OFDM_HARQ: usize,
    const MSK_FM: usize,
    const MSK_VIT: usize,
    const MAX_WIRE: usize,
> SharedModemScratch<OFDM_VIT, OFDM_HARQ, MSK_FM, MSK_VIT, MAX_WIRE>
{
    /// Creates a zero-initialized shared scratch cell suitable for `ConstStaticCell` (`.bss`).
    #[must_use]
    #[allow(clippy::large_stack_arrays)]
    pub const fn new() -> Self {
        Self {
            active: ActiveModemScratch::Ofdm,
            harq_combines_total: 0,
            storage: ModemScratchUnion {
                ofdm: core::mem::ManuallyDrop::new(sdr_link::OfdmScratch::new()),
            },
        }
    }

    /// Returns a mutable reference to `OfdmScratch`, zero-initializing in place on switch.
    pub fn as_ofdm(&mut self) -> &mut sdr_link::OfdmScratch<OFDM_VIT, OFDM_HARQ, MAX_WIRE> {
        if self.active != ActiveModemScratch::Ofdm {
            // SAFETY: Both union variants are POD integer/bool arrays where all-zero bytes
            // match `OfdmScratch::new()` exactly (`false` = 0u8, `0` ints).
            unsafe {
                core::ptr::write_bytes(
                    core::ptr::addr_of_mut!(self.storage).cast::<u8>(),
                    0,
                    core::mem::size_of::<
                        ModemScratchUnion<OFDM_VIT, OFDM_HARQ, MSK_FM, MSK_VIT, MAX_WIRE>,
                    >(),
                );
            }
            self.active = ActiveModemScratch::Ofdm;
        }
        // SAFETY: `self.active == ActiveModemScratch::Ofdm` and storage is validly initialized.
        unsafe { &mut self.storage.ofdm }
    }

    /// Returns a mutable reference to `MskScratch`, zero-initializing in place on switch.
    pub fn as_msk(&mut self) -> &mut sdr_link::MskScratch<MSK_FM, MSK_VIT, MAX_WIRE> {
        if self.active != ActiveModemScratch::Msk {
            if self.active == ActiveModemScratch::Ofdm {
                // SAFETY: `self.active == ActiveModemScratch::Ofdm`.
                let prev = unsafe { (*self.storage.ofdm).harq_combines() };
                self.harq_combines_total = self.harq_combines_total.wrapping_add(prev);
            }
            // SAFETY: `MskScratch` is pure POD integer arrays where all-zero bytes match `new()`.
            unsafe {
                core::ptr::write_bytes(
                    core::ptr::addr_of_mut!(self.storage).cast::<u8>(),
                    0,
                    core::mem::size_of::<
                        ModemScratchUnion<OFDM_VIT, OFDM_HARQ, MSK_FM, MSK_VIT, MAX_WIRE>,
                    >(),
                );
            }
            self.active = ActiveModemScratch::Msk;
        }
        // SAFETY: `self.active == ActiveModemScratch::Msk` and storage is validly initialized.
        unsafe { &mut self.storage.msk }
    }

    /// Resets any cached Chase-HARQ state if currently in OFDM mode.
    pub fn reset_harq(&mut self) {
        if self.active == ActiveModemScratch::Ofdm {
            // SAFETY: `self.active == ActiveModemScratch::Ofdm`.
            unsafe { (*self.storage.ofdm).reset_harq() };
        }
    }

    /// Cumulative Chase-HARQ frame recoveries across OFDM sessions.
    #[must_use]
    pub fn harq_combines(&self) -> u32 {
        if self.active == ActiveModemScratch::Ofdm {
            // SAFETY: `self.active == ActiveModemScratch::Ofdm`.
            let cur = unsafe { (*self.storage.ofdm).harq_combines() };
            self.harq_combines_total.wrapping_add(cur)
        } else {
            self.harq_combines_total
        }
    }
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
