//! `ESP32-S3` Hardware AES-128 ECB single-block engine (`0x6003_A000`).
//!
//! Shared safely across Core 0 and Core 1 via an atomic spinlock with a cached
//! 128-bit key shadow so consecutive CCM blocks skip reloading `KEY_0..3`.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

static HW_AES_READY: AtomicBool = AtomicBool::new(false);
static HW_AES_LOCK: AtomicBool = AtomicBool::new(false);
static HW_AES_KEY_VALID: AtomicBool = AtomicBool::new(false);
static HW_AES_KEY0: AtomicU32 = AtomicU32::new(0);
static HW_AES_KEY1: AtomicU32 = AtomicU32::new(0);
static HW_AES_KEY2: AtomicU32 = AtomicU32::new(0);
static HW_AES_KEY3: AtomicU32 = AtomicU32::new(0);

/// Enables the `ESP32-S3` Hardware AES-128 peripheral once at boot so both cores can call
/// [`crate::hal::pie::Esp32S3Pie`] hardware AES at `~0.4 us/block`.
pub fn init_hw_aes(aes: esp_hal::peripherals::AES<'static>) {
    let hw = esp_hal::aes::Aes::new(aes);
    // Keep the peripheral clock and enable guard active for the firmware lifetime.
    core::mem::forget(hw);
    HW_AES_KEY_VALID.store(false, Ordering::Relaxed);
    HW_AES_READY.store(true, Ordering::Release);
}

/// IRAM-resident `ESP32-S3` Hardware AES-128 ECB single-block encryption (`0x6003_A000`).
#[esp_hal::ram]
pub(crate) fn aes128_encrypt_block_hw(key: &[u8; 16], block: &mut [u8; 16]) -> bool {
    const AES_BASE: usize = 0x6003_A000;
    const KEY0: *mut u32 = AES_BASE as *mut u32;
    const TEXT_IN0: *mut u32 = (AES_BASE + 0x20) as *mut u32;
    const TEXT_OUT0: *const u32 = (AES_BASE + 0x30) as *const u32;
    const MODE: *mut u32 = (AES_BASE + 0x40) as *mut u32;
    const TRIGGER: *mut u32 = (AES_BASE + 0x48) as *mut u32;
    const STATE: *const u32 = (AES_BASE + 0x4C) as *const u32;

    if !HW_AES_READY.load(Ordering::Acquire) {
        return false;
    }
    let k0 = u32::from_le_bytes([key[0], key[1], key[2], key[3]]);
    let k1 = u32::from_le_bytes([key[4], key[5], key[6], key[7]]);
    let k2 = u32::from_le_bytes([key[8], key[9], key[10], key[11]]);
    let k3 = u32::from_le_bytes([key[12], key[13], key[14], key[15]]);

    let b0 = u32::from_le_bytes([block[0], block[1], block[2], block[3]]);
    let b1 = u32::from_le_bytes([block[4], block[5], block[6], block[7]]);
    let b2 = u32::from_le_bytes([block[8], block[9], block[10], block[11]]);
    let b3 = u32::from_le_bytes([block[12], block[13], block[14], block[15]]);

    while HW_AES_LOCK
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        core::hint::spin_loop();
    }

    // SAFETY: `init_hw_aes` enabled the AES peripheral clock and `HW_AES_LOCK` enforces
    // exclusive single-owner access to the MMIO register block across both ESP32-S3 cores.
    let (o0, o1, o2, o3) = unsafe {
        if !HW_AES_KEY_VALID.load(Ordering::Relaxed)
            || HW_AES_KEY0.load(Ordering::Relaxed) != k0
            || HW_AES_KEY1.load(Ordering::Relaxed) != k1
            || HW_AES_KEY2.load(Ordering::Relaxed) != k2
            || HW_AES_KEY3.load(Ordering::Relaxed) != k3
        {
            KEY0.add(0).write_volatile(k0);
            KEY0.add(1).write_volatile(k1);
            KEY0.add(2).write_volatile(k2);
            KEY0.add(3).write_volatile(k3);
            MODE.write_volatile(0); // AES-128 Encryption
            HW_AES_KEY0.store(k0, Ordering::Relaxed);
            HW_AES_KEY1.store(k1, Ordering::Relaxed);
            HW_AES_KEY2.store(k2, Ordering::Relaxed);
            HW_AES_KEY3.store(k3, Ordering::Relaxed);
            HW_AES_KEY_VALID.store(true, Ordering::Relaxed);
        }
        TEXT_IN0.add(0).write_volatile(b0);
        TEXT_IN0.add(1).write_volatile(b1);
        TEXT_IN0.add(2).write_volatile(b2);
        TEXT_IN0.add(3).write_volatile(b3);
        TRIGGER.write_volatile(1);
        while STATE.read_volatile() != 0 {}
        (
            TEXT_OUT0.add(0).read_volatile(),
            TEXT_OUT0.add(1).read_volatile(),
            TEXT_OUT0.add(2).read_volatile(),
            TEXT_OUT0.add(3).read_volatile(),
        )
    };

    HW_AES_LOCK.store(false, Ordering::Release);

    block[0..4].copy_from_slice(&o0.to_le_bytes());
    block[4..8].copy_from_slice(&o1.to_le_bytes());
    block[8..12].copy_from_slice(&o2.to_le_bytes());
    block[12..16].copy_from_slice(&o3.to_le_bytes());
    true
}
