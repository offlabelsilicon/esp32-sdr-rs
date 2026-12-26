# Extending `esp32-sdr-rs`

`esp32-sdr-rs` is structured so that **RF protocols**, **hardware/SoC drivers**, and **runnable applications** evolve independently behind zero-cost static-dispatch traits in `crates/sdr-core`.

```text
  ┌─────────────────────────────────────────────────────────────────────┐
  │  Layer 3: Applications (`firmware/src/bin/*.rs` & `tools/`)         │
  │    Your app logic, telemetry, bridges, benchmarks, or products      │
  └───────────────────────────┬──────────────────────────┬──────────────┘
                              │ PacketEndpoint / Modems  │ boot::init_app
  ┌───────────────────────────▼──────────────┐  ┌────────▼──────────────┐
  │  Layer 1: Protocol Crates (`crates/*`)   │  │  Layer 2: SoC HAL     │
  │    #![no_std], #![forbid(unsafe_code)]   │  │  (`firmware/src/hal`) │
  │    BurstRxModem / StreamingRxModem       │  │    Radio              │
  │    TxModem / PacketEndpoint              │  │    StreamingRadio     │
  │    Generic over A: DspAccel              │  │    Esp32S3Pie (SIMD)  │
  └───────────────────────────┬──────────────┘  └────────┬──────────────┘
                              └──────────┬───────────────┘
                                         ▼
                        `crates/sdr-core` (Shared Traits & DSP)
```

Because every layer uses static dispatch (`impl Trait` / generics, zero `dyn`, zero heap), swapping a protocol or a board HAL adds **zero runtime overhead** while keeping all DSP crates testable on your laptop with standard `cargo test`.

---

## 1. Adding a New RF Protocol Crate (`crates/sdr-myproto`)

### Step 1: Create the crate and inherit workspace lints
Add `"crates/sdr-myproto"` to `[workspace].members` in root `Cargo.toml`, and create `crates/sdr-myproto/Cargo.toml`:

```toml
[package]
name = "sdr-myproto"
version = "0.1.0"
edition.workspace = true
rust-version.workspace = true
license.workspace = true
publish = false
description = "Pure-Rust no_std <my protocol> PHY and packet endpoint"

[dependencies]
sdr-core = { path = "../sdr-core" }

[lints]
workspace = true
```

Workspace lints automatically enforce `#![forbid(unsafe_code)]`, `missing_docs = "deny"`, and `clippy::all = "deny"`. Put `#![no_std]` at the top of `src/lib.rs` (add `#[cfg(test)] extern crate std;` only if your host unit tests need `Vec`).

### Step 2: Pick `BurstRxModem` vs. `StreamingRxModem`
- Implement **`BurstRxModem`** when your waveform has positive SNR (`> 3 dB`) and can be energy-gated into discrete bursts (examples: `sdr-esb`, `sdr-cc2510`, `sdr-ble`, `sdr-zigbee`, `sdr-link::MskModem`, `sdr-link::OfdmModem`). Wrapping any `BurstRxModem` in `sdr_core::BurstAdapter` turns it into a continuous `StreamingRxModem` automatically!
- Implement **`StreamingRxModem`** directly when your waveform operates **below the noise floor** (where an energy gate will never fire) or needs continuous phase/symbol tracking across chunks (examples: `sdr-link::CssModem`, `sdr-link::CssDeepModem`).

### Step 3: Make DSP generic over `A: DspAccel`
Never hardcode hardware intrinsics in a protocol crate. Accept `accel: A` (`A: DspAccel`) and provide a convenience wrapper that passes `ScalarDsp`:

```rust
#![no_std]

use sdr_core::dsp::BurstGateConfig;
use sdr_core::{BurstRxModem, DspAccel, RxMeta, ScalarDsp};

#[derive(Clone, Copy, Debug)]
pub struct MyProfile {
    pub sync_word: u32,
}

pub struct MyScratch {
    pub fm: [i16; 4_096],
}

impl MyScratch {
    pub const fn new() -> Self {
        Self { fm: [0; 4_096] }
    }
}

pub struct MyFrame {
    pub len: u8,
    pub payload: [u8; 64],
}

#[derive(Clone, Copy, Default)]
pub struct MyModem;

impl MyModem {
    /// Hardware-accelerated entry point (`Esp32S3Pie` on silicon, `ScalarDsp` on host).
    pub fn demod_burst_iq10_with<A: DspAccel>(
        &self,
        accel: A,
        profile: MyProfile,
        words: &[u32],
        scratch: &mut MyScratch,
        mut on_frame: impl FnMut(&MyFrame, RxMeta),
    ) -> usize {
        let fm_n = accel.fm_demod_quad_iq10(words, 4, &mut scratch.fm);
        let thr = accel.fm_threshold_q12(&scratch.fm[..fm_n]);
        // ... slice bits, match `profile.sync_word`, verify CRC, call `on_frame` ...
        let _ = (profile, thr, &mut on_frame);
        0
    }
}

impl BurstRxModem for MyModem {
    type Profile = MyProfile;
    type Scratch = MyScratch;
    type Frame = MyFrame;

    fn gate_config(&self, _profile: Self::Profile) -> BurstGateConfig {
        BurstGateConfig::FAST_ISM
    }

    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        self.demod_burst_iq10_with(ScalarDsp, profile, words, scratch, on_frame)
    }
}
```

Whenever `sdr-core` or `firmware/src/hal/pie/` gets a faster FFT, Viterbi, FM demodulator, or AES kernel, your protocol crate inherits the speedup automatically.

### Step 4: Implement `TxModem` and `PacketEndpoint`
- For TX, implement `TxModem` returning a `TxStream` (for standard 2-FSK/GFSK/MSK, reuse `sdr_core::FskBitsTxStream` or `FskBytesTxStream` so you don't write a modulator from scratch).
- To plug into `RadioMux`, `StandaloneLink`, or the host `bridge`, implement `PacketEndpoint<R>` (where `R: StreamingRadio`). Because `radio: &mut R` is passed per call (`configure`, `send`, `poll_rx`), multiple endpoints can share one radio cleanly under Rust's borrow checker.

### Step 5: Test on host without hardware
Write deterministic synthetic roundtrip tests (modulate at `40 MS/s` → resample to `16 MS/s` + CFO + AWGN → demodulate) and run:

```bash
cargo xtask test
```

---

## 2. Multiplexing Multiple Protocols on One Radio (`RadioMux`)

Because every endpoint implements `PacketEndpoint<R>` and borrows `radio: &mut R` per call, you can combine any two (or more) protocols on a single transceiver without `unsafe`:

```rust
use sdr_core::RadioMux;

// Both endpoints live in static `.bss` via ConstStaticCell and implement PacketEndpoint<SocRadio>.
let mut mux = RadioMux::new(radio, &mut cc2510_ep, &mut sdr_link_ep);

// Poll Protocol A (e.g., CC2510 @ 2420 MHz), then forward straight over Protocol B (sdr-link @ 2442 MHz):
let mut buf = [0u8; 64];
if let Some((_src, len, _meta)) = mux.recv_a(5_000, &mut buf) {
    let _ = mux.send_b(0x0001, &buf[..len]);
}
```

See `firmware/src/bin/bridge.rs` for a full 3-protocol (`CC2510` + `sdr-link` + `Zigbee`) example, and `firmware/src/bin/multich_rx.rs` for zero-hop simultaneous FDM reception using `sdr_core::DdcChannel`.

---

## 3. Adding Your Own Firmware Application (`firmware/src/bin/`)

Every binary in `firmware/src/bin/` stays short by reusing `esp32_sdr_fw::boot::init_app`:

```rust
#![no_std]
#![no_main]

use core::fmt::Write;
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::DEFAULT_RX_GAIN_PCT;
use static_cell::ConstStaticCell;

// Place large demodulator scratch in static `.bss` (never on the stack!).
static SCRATCH: ConstStaticCell<my_proto::MyScratch> =
    ConstStaticCell::new(my_proto::MyScratch::new());

#[esp_hal::main]
fn main() -> ! {
    // Sets CPU to 240 MHz, inits UART0, validates `_bss_end <= BANK0`,
    // initializes HW AES-128, brings up SocRadio, and tunes to 2,442 MHz.
    let mut ctx = init_app(BootConfig::telemetry(
        "my-app",
        2_442_000,
        Some(DEFAULT_RX_GAIN_PCT),
    ));
    let scratch = SCRATCH.take();

    loop {
        // Use `stream_gapless` (16 MS/s) or `stream_gapless_40m_ccount` (40 MS/s on ESP32-S3).
        ctx.radio.stream_gapless(3_200, |raw_iq10, _overrun| {
            // Feed `raw_iq10` into your modem with `Esp32S3Pie`!
            let _ = (&mut ctx.uart, &scratch, Esp32S3Pie, raw_iq10.len());
            true
        });
    }
}
```

### Wiring it into `firmware/Cargo.toml` and `xtask`
1. Add a `[[bin]]` entry in `firmware/Cargo.toml`:
   ```toml
   [[bin]]
   name = "my_app"
   required-features = ["esp32s3"] # add "tx" too if your app requires RF TX
   ```
2. Add an `AppSpec` entry in `xtask/src/main.rs` (`APPS`) so `cargo xtask build my-app` and `cargo xtask flash my-app <port>` work out of the box.
3. Guard any transmit code with `#[cfg(feature = "tx")]` if you want your app to compile RX-only by default.
4. **Check `.bss` headroom:** `boot::init_app` enforces `_bss_end <= BANK0` (`0x3FCB_0000` on ESP32-S3, `0x3FFE_8000` on classic ESP32) at boot. You can verify the exact headroom on the compiled ELF with:
   ```bash
   xtensa-esp32s3-elf-nm firmware/target/xtensa-esp32s3-none-elf/release/my_app | grep _bss_end
   ```

---

## 4. Adding a New Board Variant or SoC HAL

### Case A: Custom Board Definition (Same SoC, Different Pins / Antenna Switch / PA)
Most custom ESP32-S3 boards only differ in UART pins, USB transport, or an external RF switch / LNA / PA enable GPIO:
1. Add an optional feature in `firmware/Cargo.toml` (for example `board-xiao-s3` or `board-custom`, modeled after `bridge-usb-jtag`).
2. Route board-specific UART pins or RF-switch GPIOs in `firmware/src/boot.rs` (or a small `firmware/src/boards/<name>.rs` module).
3. If your board has an external TX/RX switch or PA enable pin, toggle it inside `SocRadio::hold_transmitter(on)` in `firmware/src/hal/esp32s3/rf_pll.rs` right alongside the silicon front-end switch.

### Case B: New SoC Target (e.g., ESP32-C6 / ESP32-C3 / ESP32-S2)
All chip-specific code is isolated in `firmware/src/hal/`:
1. **Add a HAL module** (`firmware/src/hal/<soc>/`) implementing:
   - `SocRadio` with `sdr_core::Radio` (and `StreamingRadio` if the chip supports continuous circular IQ DMA),
   - `pub const DMA_BASE: usize` and `bss_dma_bounds()` so `boot.rs` enforces that static `.bss` never overlaps the chip's IQ dump SRAM region,
   - Documented `// SAFETY:` comments on every `unsafe` MMIO, DMA slice, or ROM FFI boundary.
2. **Optional DSP / Crypto Accelerator:**
   - Start by using `sdr_core::ScalarDsp` (everything in `crates/*` works immediately with zero assembly!).
   - Later, implement `sdr_core::DspAccel` for your SoC's SIMD or hardware AES peripheral without changing any protocol crate.
3. **Wire the target:**
   - Add a feature (`esp32c6`, etc.) and target-conditional `esp-hal` / `esp-phy` deps in `firmware/Cargo.toml`.
   - Export `pub use <soc>::SocRadio;` in `firmware/src/hal/mod.rs`.
   - Add UART pin defaults in `firmware/src/boot.rs`.
   - Add target entries in `xtask/src/main.rs` and a cross-check step in `.github/workflows/ci.yml`.

---

## 5. Extending the Host Bridge (`bridge` + `tools/sdr_bridge.py`)

If you want to drive your new protocol from Python on a laptop or Raspberry Pi:
1. Add your `PacketEndpoint` to `MuxBridgeHandler` in `firmware/src/bin/bridge.rs` (bump `num_ports()` and add a match arm in `port_send` / `port_poll_rx` / `set_proto_config`).
2. Add the matching config struct in `crates/sdr-bridge/src/protocol.rs` and mirror it in `tools/sdr_bridge.py`.
3. Add a roundtrip test in `crates/sdr-bridge/src/router.rs` and `tools/tests/test_sdr_bridge.py` (`uv run pytest`).
