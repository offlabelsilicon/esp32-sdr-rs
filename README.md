![esp32-sdr-rs](docs/images/esp32-s3-software-radio.png)

Bare-metal Rust software-defined radio (SDR) library and firmware suite for **ESP32-S3** (RX/TX) and **classic ESP32** (RX-only).

Standard ESP32 firmware hides the 2.4 GHz radio behind closed Wi-Fi and Bluetooth stacks. By driving the silicon's undocumented IQ baseband DMA engines, analog baseband filters, and fractional-N RF synthesizer directly from bare-metal Rust (`esp-hal` + `esp-phy`, with no FreeRTOS or ESP-IDF), an off-the-shelf microcontroller becomes a raw complex-baseband transceiver capable of sampling up to **80 MS/s** (million complex I/Q samples per second) and demodulating, transmitting, or bridging completely custom and non-Wi-Fi protocols in software.

> **Transparency & Provenance**
> This repository was developed iteratively with AI assistance on top of published community reverse-engineering of the ESP32/ESP32-S3 radio front-end (see [Credits & Upstream Research](#credits--upstream-research)). Every DSP crate is covered by host unit tests, and the live over-the-air numbers in [docs/BENCHMARKS.md](docs/BENCHMARKS.md) reflect actual measurements on physical boards—with test setups, measurement methods, and unverified areas stated plainly.

---

## Why `esp32-sdr-rs`?

Most ESP32 SDR experiments are single-purpose C sketches wrapped in ESP-IDF/FreeRTOS or receive-only USB snapshot dumpers that push 1 ms captures to a PC for offline decoding. `esp32-sdr-rs` is built around four engineering goals:

1. **100% on-chip, real-time, bare-metal RX/TX.**
   No ESP-IDF, no FreeRTOS, and no tethered host PC required for DSP. On ESP32-S3, Core 0 drives **gapless ~100% duty-cycle dual-bank circular RX (`16 / 40 / 80 MS/s`)**, **`40 / 80 MS/s` DAC TX**, and **`~1 us` RX↔TX turnaround**, while Core 1 runs real-time demodulation, FEC, encryption, and framing directly on the microcontroller.
2. **Squeezed to the silicon.**
   Every signal-processing crate is pure integer/fixed-point `#![no_std]` with zero heap allocation and zero floats. On ESP32-S3, the `DspAccel` trait transparently plugs in hand-written **128-bit Xtensa LX7 PIE SIMD assembly in IRAM** (`3.7×–9.0×` speedups on FFTs, `K=7` soft Viterbi, CSS dechirp, and HARQ), the **hardware AES-128 peripheral** (`0` software AES symbols linked in release ELFs), **single-cycle (`4.17 ns`) `nop.n`-sled `CCOUNT` trigger alignment**, and **cached-register PLL hopping**.
3. **Swappable RF stacks over a shared, improving core.**
   Every protocol crate (`sdr-esb`, `sdr-dect`, `sdr-cc2510`, `sdr-zigbee`, `sdr-ble`, `sdr-link`, `sdr-radar`) builds on the same zero-cost static-dispatch traits in `sdr-core` (`StreamingRxModem`, `BurstRxModem`, `TxModem`, `PacketEndpoint`, `DspAccel`). You can write your own custom PHY/MAC in safe Rust (`#![forbid(unsafe_code)]`), verify it on your laptop with `ScalarDsp` in `cargo test`, multiplex it alongside existing protocols via `RadioMux`, and automatically pick up future improvements to the shared DSP/SIMD core without touching radio registers.
4. **Clean separation between SoC/board HAL and application code.**
   All chip-specific MMIO registers, IQ DMA banks, PLL tuning, and `unsafe` invariants live in `firmware/src/hal/` behind the `Radio` / `StreamingRadio` traits and shared `firmware/src/boot.rs`. Applications live as small, standalone binaries in `firmware/src/bin/`—so you can drop in your own app binary, or add a new board/SoC HAL (custom pinout, antenna switch, or another ESP32 target), without rewriting any protocol crate.

![Zero-hardware pure-Rust DSP signal gallery](docs/plots/waveforms_4panel.png)
*Generated directly from the `#![no_std]` Rust crates via `cargo xtask demo --plot` (no hardware required): equalized 64-QAM OFDM constellation (`AES-128-CCM`), `-15.0 dB` sub-noise CSS SF10 dechirp peak, 4-protocol fixed-LO FDM spectrum, and `80 MS/s` Zadoff-Chu `ZC-256` radar multipath CIR.*

---

## Regulatory & Transmit Policy

**All firmware builds default to receive-only (RX-only).** Transmit code paths are excluded at compile time unless you explicitly opt in with `--tx` (via `cargo xtask`) or `--features tx` (via `cargo`).

- There are **no artificial frequency-band lockouts** in the radio HAL. Enabling `--tx` unlocks the full hardware tuning range (`1,842–2,790 MHz` on ESP32-S3) and emits both a compile-time `cargo:warning` and a boot-time UART warning.
- **You are solely responsible** for complying with your local radio regulations, band plans, duty-cycle rules, and EIRP limits. Use a shielded RF enclosure or coaxial attenuators when testing outside license-exempt bands or with experimental waveforms.
- Example binaries that demonstrate encrypted links use a publicly known test key (`INSECURE_EXAMPLE_AES128_KEY` in `firmware/src/boot.rs`). Never deploy that key in production; provision a unique random pre-shared key out-of-band.

---

## Architecture

The workspace separates portable signal processing from chip-specific hardware registers and runnable examples:

```text
esp32-sdr-rs/
├── crates/                 # Layer 1: Pure-Rust #![no_std], #![forbid(unsafe_code)], zero-heap DSP
│   ├── sdr-core/           #   Fixed-point I/Q primitives, NCO, FFT, Viterbi FEC, Radio & DspAccel traits
│   ├── sdr-esb/            #   Nordic Enhanced ShockBurst (nRF24 1 Mbps 2-GFSK) + HID parser
│   ├── sdr-dect/           #   ETSI EN 300 175-2/-3 DECT GFSK receiver & A-field decoder (RX-only)
│   ├── sdr-cc2510/         #   TI CC2510 multi-rate GFSK/MSK packet radio (250 kbps – 10 Mbps)
│   ├── sdr-zigbee/         #   IEEE 802.15.4 (Zigbee/Thread/Matter) 250 kbps O-QPSK DSSS + Imm-ACK
│   ├── sdr-ble/            #   BLE LE 1M / 2M GFSK PHY & Advertising PDU parser/builder
│   ├── sdr-link/           #   Adaptive encrypted link (CSS, MSK, 64-pt OFDM, SACK, CSA, AES-128-CCM)
│   ├── sdr-radar/          #   Zadoff-Chu CIR, two-way ToF ranging, coherent micro-Doppler radar
│   └── sdr-bridge/         #   COBS + CRC-16 framed binary RPC router for host-attached SDR bridge
├── firmware/               # Excluded from host workspace; cross-compiled with +esp
│   ├── src/hal/            # Layer 2: Bare-metal SoC HAL (esp32, esp32s3, PIE SIMD ASM, SPSC, HW AES)
│   ├── src/boot.rs         #   Shared clock, UART, .bss-vs-DMA bounds check, and TX warning banner
│   └── src/bin/            # Layer 3: 22 standalone runnable firmware examples
├── tools/                  # Python 3 host client for the `bridge` firmware (uv + ruff + mypy + pytest)
├── xtask/                  # Workspace task runner (`list`, `test`, `demo`, `clippy`, `build`, `flash`)
└── docs/                   # Benchmarks, hardware register notes, extending guide, and scientific plots
```

### Design Invariants
- **Safe DSP core:** Every crate in `crates/*` enforces `#![no_std]`, `#![forbid(unsafe_code)]`, zero heap allocation (`alloc` is never linked), and zero floating-point math outside `#[cfg(test)]`. All signal processing uses integer/fixed-point arithmetic so the exact same code runs on your laptop in `cargo test` and at 240 MHz on Xtensa silicon.
- **Hardware acceleration without code duplication:** DSP crates accept a `DspAccel` trait (`sdr-core`). On host tests, a pure-Rust scalar fallback (`ScalarDsp`) runs automatically. On ESP32-S3, `Esp32S3Pie` plugs in hand-written 128-bit PIE SIMD assembly kernels (`firmware/src/hal/pie_kernels.S`) and the hardware AES-128 peripheral.
- **Audited cryptography:** `sdr-link` uses RustCrypto `aes 0.8`, `ccm 0.5`, `zeroize`, and `subtle` for AES-128-CCM authenticated encryption, backed by a zero-overhead `BlockEncrypt` adapter to the ESP32-S3 hardware AES engine (software AES tables are dead-code-eliminated in release firmware builds).
- **Explicit SRAM bounds:** On ESP32-S3, hardware IQ DMA writes directly into SRAM Bank 0 (`0x3FCB_0000`). Both `boot.rs` at runtime and our release ELF checks ensure static `.bss` ends strictly below `BANK0` (and below `0x3FFE_8000` on classic ESP32).

### Extending the Stack
- **Add a new RF protocol:** Create a `#![no_std]` `#![forbid(unsafe_code)]` crate under `crates/`, implement `BurstRxModem` or `StreamingRxModem` (and optionally `TxModem` / `PacketEndpoint`) against `sdr-core`, test it on host with `ScalarDsp`, and accelerate it on ESP32-S3 by passing `Esp32S3Pie`.
- **Add your own firmware app:** Add a binary under `firmware/src/bin/` calling `esp32_sdr_fw::boot::init_app(...)`—clocks, UART, `.bss`-vs-DMA validation, HW AES bring-up, and `SocRadio` are already handled for you.
- **Add a new board or SoC target:** Add a HAL module under `firmware/src/hal/` implementing `sdr_core::Radio` (and `StreamingRadio` / `DspAccel` where supported) plus a feature flag in `firmware/Cargo.toml`; every existing protocol crate works on top of it unchanged.

See **[docs/EXTENDING.md](docs/EXTENDING.md)** for minimal copy-paste skeletons covering custom protocols, `RadioMux` multiplexing, firmware binaries, board pinouts/antenna switches, new SoC HALs, and host bridge ports.

---

## Feature & Verification Matrix

| Area | ESP32-S3 | Classic ESP32 (`D0WD`) | Verification Status |
| :--- | :--- | :--- | :--- |
| Host DSP & protocol unit tests (`crates/*`) | N/A | N/A | Verified in CI (`cargo xtask test`) |
| `16 / 40 / 80 MS/s` RX & `40 / 80 MS/s` TX DMA | RX + TX | `16 MS/s` RX only | ESP32-S3 RX/TX & classic ESP32 RX verified on silicon; classic ESP32 TX is **unverified and unimplemented** |
| Wideband RTSA (`80 MS/s` dual-core FFT, `5/6` LO divider) | `scan-rtsa` | — | Verified on ESP32-S3 (`15,000 sweeps/s`, EU DECT Ch 0 lock verified) |
| Nordic ESB (`1 Mbps` GFSK, Auto-ACK) | `esb-prx` / `esb-ptx` | `esp32-esb-rx` (RX-only) | Verified live OTA on ESP32-S3 and classic ESP32 |
| ETSI DECT (`1.88–1.90 GHz` GFSK, A-field) | Via `tune_hz_direct` | `esp32-dect-rx` (RX-only) | Verified live RX on classic ESP32 (`esp32-dect-rx`) & S3 `5/6` LO carrier lock |
| TI CC2510 (`250k / 1M / 2M / 4M / 10M` GFSK/MSK) | `cc2510-rx/tx/ping/pong` | — | Verified live OTA up to `10 Mbps` (`335 us` min RTT) |
| IEEE 802.15.4 (Zigbee / Thread O-QPSK DSSS + Imm-ACK) | `zigbee-peer` + `bridge` | — | Verified live OTA (`100%` Imm-ACK + ambient commercial frames) |
| BLE LE 1M / 2M advertising sniffer & beaconing | `ble-sniffer` | — | Verified live OTA across ch 37/38/39 |
| `sdr-link` (`MCS 0–7`: CSS, MSK, 64-pt OFDM, AES-CCM, CSA) | `link-node/peer`, `ofdm-turbo-*`, `css-deep-*` | — | Verified live OTA (`454 kbps` MSK / `412 kbps` OFDM-64QAM / `-8 dB` CSS SF10) |
| Simultaneous 4-protocol FDM (`multich-*`, fixed LO) | `multich-rx` / `multich-tx` | — | Verified live OTA (CC2510 + sdr-link + BLE + Zigbee, zero PLL hops) |
| Active radar (Zadoff-Chu CIR, two-way ToF, micro-Doppler) | `radar-init` / `radar-resp` | — | Verified live OTA (`1,131 Hz` PRF, `2.9 ns` single-shot ToF std) |
| Host-attached tri-port binary RPC bridge (`tools/sdr_bridge.py`) | `bridge` | — | Verified live over 921.6k UART0 (USB-Serial-JTAG compiles cleanly, host-tested) |

See [docs/BENCHMARKS.md](docs/BENCHMARKS.md) for the exact numbers, hardware configurations, and pre-/post-refactor status, and [docs/HARDWARE_NOTES.md](docs/HARDWARE_NOTES.md) for the underlying silicon register documentation.

![ESP32-S3 over-the-air performance envelope](docs/plots/rf_envelope.png)
*Panel a plots instantaneous on-air PHY bitrate vs. measured AWGN threshold; the callout box shows real sustained wall-clock AES-128-CCM goodput between two ESP32-S3 boards (which includes SACK turnarounds, framing, and 240 MHz CPU demodulation time—~3.0–3.3 ms/frame for 64-QAM OFDM vs. lightweight PIE FM slicing for MSK-4M).*

---

## Quickstart

### 1. Run Host Tests & Zero-Hardware Protocol Demo (No ESP Toolchain Needed)

All 9 pure-Rust DSP/protocol crates build and test on standard stable Rust (`>= 1.85`):

```bash
cargo xtask test
```

This runs `cargo fmt --check`, `cargo clippy --all-targets -- -D warnings` (both with and without `sdr-link`'s `crypto-ccm` feature), the full host unit test suite, and rustdoc link checks.

To exercise the real `#![no_std]` modems end-to-end on noisy synthetic I/Q waveforms (OFDM 64-QAM + AES-128-CCM, `-15 dB` CSS SF10, 4-protocol FDM, Zadoff-Chu radar CIR, and Nordic ESB) and optionally regenerate the scientific figures in `docs/plots/`:

```bash
cargo xtask demo           # terminal telemetry + target/demo_data.json
cargo xtask demo --plot    # also regenerates docs/plots/*.png via uv + matplotlib
```

### 2. Run the Python Bridge Tools Tests

The host client under `tools/` is managed with [`uv`](https://docs.astral.sh/uv/):

```bash
cd tools
uv sync
uv run ruff check .
uv run mypy sdr_bridge.py tests
uv run pytest
```

### 3. Build & Flash Firmware (Xtensa Toolchain)

Building `firmware/` requires the Espressif Rust toolchain (`+esp` via [`espup`](https://github.com/esp-rs/espup)) and [`espflash`](https://github.com/esp-rs/espflash):

```bash
cargo install espup espflash
espup install
source ~/export-esp.sh
```

List all 22 firmware binaries and their TX requirements:

```bash
cargo xtask list
```

Build or flash an RX-only app (no `--tx` flag required):

```bash
cargo xtask build scan-rtsa
cargo xtask flash scan-rtsa /dev/ttyUSB0
```

Build or flash an app that transmits (requires explicit `--tx` opt-in):

```bash
cargo xtask build ofdm-turbo-tx --tx
cargo xtask flash ofdm-turbo-tx /dev/ttyUSB0 --tx
```

Run lint checks across the host workspace and all firmware targets (`esp32`, `esp32s3` RX-only, `esp32s3,tx`, and `bridge` with native USB-Serial-JTAG):

```bash
cargo xtask clippy
```

---

## Firmware Applications

| App (`cargo xtask`) | Target | TX | Description |
| :--- | :--- | :--- | :--- |
| `esp32-esb-rx` | `esp32` | RX-only | Dual-core 2.4 GHz Nordic ESB receiver & HID decoder |
| `esp32-dect-rx` | `esp32` | RX-only | Dual-core ETSI EU DECT (`1880–1900 MHz`) A-field receiver |
| `scan-rtsa` | `esp32s3` | RX-only | `80 MS/s` real-time spectrum analyzer + PIE/HW-AES microbenchmark |
| `cc2510-rx` | `esp32s3` | RX-only | Gapless `16 MS/s` TI CC2510 multi-rate packet receiver |
| `css-deep-rx` | `esp32s3` | RX-only | Sub-noise-floor CSS (`SF8–SF10`) + soft Viterbi + AES-CCM receiver |
| `multich-rx` | `esp32s3` | RX-only | Fixed-LO 4-protocol simultaneous FDM receiver (CC2510, sdr-link, BLE, Zigbee) |
| `esb-prx` | `esp32s3` | Optional | Nordic ESB primary receiver (sends Auto-ACK when built with `--tx`) |
| `zigbee-peer` | `esp32s3` | Optional | IEEE 802.15.4 O-QPSK receiver (sends standard Imm-ACK with `--tx`) |
| `ble-sniffer` | `esp32s3` | Optional | BLE LE 1M/2M advertising sniffer (periodic test beacons with `--tx`) |
| `bridge` | `esp32s3` | Optional | COBS+CRC16 tri-port host RPC bridge (UART0 or `--usb-jtag`) |
| `esb-ptx` | `esp32s3` | `--tx` | Nordic ESB primary transmitter with RTT Auto-ACK measurement |
| `cc2510-tx` | `esp32s3` | `--tx` | Continuous TI CC2510 packet burst transmitter |
| `cc2510-ping` / `cc2510-pong` | `esp32s3` | `--tx` | Ultra-low-latency `2M / 4M / 10M` ping-pong RTT benchmark pair |
| `link-node` / `link-peer` | `esp32s3` | `--tx` | Adaptive `sdr-link` `MCS 0–7` encrypted transceiver pair with CSA hopping |
| `ofdm-turbo-rx` / `ofdm-turbo-tx` | `esp32s3` | `--tx` | High-throughput dual-core SACK engine (`MSK-4M` & `OFDM-16/64QAM` + AES-CCM) |
| `css-deep-tx` | `esp32s3` | `--tx` | Stepped-amplitude CSS (`SF8–SF10`) transmitter for sensitivity testing |
| `multich-tx` | `esp32s3` | `--tx` | Simultaneous multi-protocol FDM transmitter at fixed LO |
| `radar-init` / `radar-resp` | `esp32s3` | `--tx` | `80 MS/s` Zadoff-Chu CIR, two-way ToF ranging, and micro-Doppler pair |

---

## Credits & Upstream Research

This project stands directly on the shoulders of the open ESP32 SDR reverse-engineering community:

- **[HeroesLament/newmodem](https://github.com/HeroesLament/newmodem)** (MIT / Apache-2.0) — Bare-metal ESP32-S3 radio bring-up without ESP-IDF (`esp-hal` + `esp-phy`), 2-bank gapless IQ streaming, `1 us` `hold_transmitter` front-end switching, and wideband analog filter/PLL register research.
- **[ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr)** (GPL-3.0) — Foundational ESP32/ESP32-S3 IQ dump and DAC transmission documentation.
- **[h0m3us3r/eSpDR](https://github.com/h0m3us3r/eSpDR)** (0BSD) — Direct `regi2c` RFPLL/SDM tuning, `5/6` LO divider (`CKGEN 0x65:0[4]`), and wideband `I2C_BB_FILTER` (`0x67`) filter characterization.
- **[jochenhammes/esp32-sdr-trx](https://github.com/jochenhammes/esp32-sdr-trx)** (0BSD) — ESP32-S3 transceiver register mappings and hardware timing notes.
- **[jonathanmuller/NoModem](https://github.com/jonathanmuller/NoModem)** (AGPL-3.0, referenced for public hardware findings only; no AGPL source code is included) — ESP32 radio register discoveries and baseband DMA analysis.
- **[ESP-DECT/esp-dect](https://github.com/ESP-DECT/esp-dect)** — Classic ESP32 `1.88–1.90 GHz` DECT reception findings and `RX_LO` divider notes.
- **[Keven-Crick/esp32-space-observatory](https://github.com/Keven-Crick/esp32-space-observatory)** (GPL-3.0) — Inspiration for single-cycle `nop.n` sled `CCOUNT` trigger alignment and cached-register PLL hopping.
- **[esp-rs / esp-hal](https://github.com/esp-rs/esp-hal)** and **[RustCrypto](https://github.com/RustCrypto)** (`aes`, `ccm`, `zeroize`, `subtle`) — Bare-metal Rust HAL and audited `no_std` cryptography.

---

## License

Licensed under the **GNU General Public License v3.0 or later** (`GPL-3.0-or-later`). See [LICENSE](LICENSE) for the full text.
