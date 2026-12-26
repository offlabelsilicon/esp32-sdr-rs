![esp32-sdr-rs](docs/images/esp32-s3-software-radio.png)

A **modular, bare-metal `#![no_std]` Rust software-defined radio (SDR) framework** — cleanly separating portable, safe RF protocol & DSP crates from pluggable SoC/board radio HALs, hardware accelerators, and standalone firmware apps.

Rather than another monolithic chip-specific sketch locked to one protocol or SDK, `esp32-sdr-rs` splits the stack into three composable layers:

- **Portable, safe DSP & protocol crates (`crates/*`)** — 9 `#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap, fixed-point crates sharing zero-cost traits (`StreamingRxModem`, `BurstRxModem`, `TxModem`, `PacketEndpoint`, `RadioMux`, `DspAccel`). Write and verify any PHY/MAC on your laptop with `cargo test`, multiplex protocols on a single radio, and reuse the exact same code on bare-metal silicon.
- **Pluggable SoC & board target profiles (`firmware/src/hal/`)** — All undocumented IQ DMA, analog filter, RF PLL, SIMD, and `unsafe` code is isolated behind `Radio`, `StreamingRadio`, and `DspAccel`. The repository ships **two target profiles today**—**ESP32-S3** (RX/TX, `1.84–2.79 GHz`, up to `80 MS/s`, 128-bit PIE SIMD + HW AES-128) and **classic ESP32** (RX-only, `16 MS/s`)—designed so new boards, RF front-ends, or additional targets plug in without touching a single protocol crate (see [docs/EXTENDING.md](docs/EXTENDING.md)).
- **Composable bare-metal apps & host bridge (`firmware/src/bin/`, `tools/`)** — 22 standalone binaries (`esp-hal` + `esp-phy`, no FreeRTOS or ESP-IDF) plus a tri-port COBS+CRC16 host RPC bridge demonstrating **Nordic ESB**, **ETSI DECT**, **TI CC2510 (up to `10 Mbps`)**, **IEEE 802.15.4 / Zigbee**, **BLE**, a **13-tier AES-128-CCM adaptive link (`-17.2 dB` CSS → `64-QAM` OFDM)**, **fixed-LO 4-protocol FDM**, **`80 MS/s` Zadoff-Chu radar**, and **`80 MS/s` real-time spectrum analysis**.

> **Transparency & Provenance**
> This repository was developed iteratively with AI assistance on top of published community reverse-engineering of the ESP32/ESP32-S3 radio front-end (see [Credits & Upstream Research](#credits--upstream-research)). Every DSP crate is covered by host unit tests, and the live over-the-air numbers in [docs/BENCHMARKS.md](docs/BENCHMARKS.md) reflect actual measurements on physical boards—with test setups, measurement methods, open regressions, and unverified areas stated plainly.

---

## Why `esp32-sdr-rs`?

Most microcontroller SDR projects are single-purpose C sketches tied to ESP-IDF/FreeRTOS or receive-only USB dumpers that stream 1 ms captures to a PC for offline decoding. `esp32-sdr-rs` is architected as a reusable stack around four principles:

1. **Swappable RF stacks over one shared, improving core.**
   Every protocol crate (`sdr-esb`, `sdr-dect`, `sdr-cc2510`, `sdr-zigbee`, `sdr-ble`, `sdr-link`, `sdr-radar`) builds on the same zero-cost static-dispatch traits in `sdr-core`. Drop in your own PHY/MAC in safe Rust (`#![forbid(unsafe_code)]`), verify it deterministically on your host with `ScalarDsp` in `cargo test`, combine multiple stacks on one radio via `RadioMux`, and inherit every shared DSP/SIMD improvement automatically.
2. **Pluggable SoC & board profiles — two today, built to grow.**
   Every chip-specific detail (MMIO registers, IQ DMA banks, PLL tuning, antenna/front-end switches, and `unsafe` invariants) stays inside `firmware/src/hal/` and `firmware/src/boot.rs`. Applications live as small, standalone binaries in `firmware/src/bin/`, so adding a new board profile or another SoC HAL unlocks the entire protocol library at once without rewriting any modem.
3. **100% on-chip, real-time, bare-metal RX/TX.**
   No ESP-IDF, no FreeRTOS, and no tethered PC required for DSP. On the ESP32-S3 profile, Core 0 drives **gapless ~100% duty-cycle dual-bank circular RX (`16 / 40 / 80 MS/s`)**, **`40 / 80 MS/s` DAC TX**, and **`~1 us` RX↔TX turnaround**, while Core 1 runs real-time demodulation, FEC, encryption, and framing directly on the microcontroller.
4. **Hardware acceleration without polluting portable DSP.**
   Every protocol crate is pure integer/fixed-point `#![no_std]` with zero heap and zero floats, parameterized over `DspAccel`. On host tests, `ScalarDsp` runs automatically; on ESP32-S3, `Esp32S3Pie` swaps in hand-written **128-bit Xtensa LX7 PIE SIMD assembly in IRAM** (`3.6×–9.4×` speedups on FFTs, `K=7` soft Viterbi, CSS dechirp, and `3.0 us` HARQ), the **hardware AES-128 peripheral** (`0` software AES symbols across all 20 S3 release ELFs), **single-cycle (`4.17 ns`) `nop.n`-sled `CCOUNT` trigger alignment**, and **cached-register PLL hopping**.

![Live over-the-air 2x ESP32-S3 signal gallery](docs/plots/waveforms_4panel.png)
*Captured live over the air at `2,475 MHz` on paired `ESP32-S3-N8R2` boards (tracked in `docs/ota_silicon_data.json` and reproduced by `cargo xtask demo --plot`): equalized 64-QAM OFDM constellation (`22.3 dB` MER, `AES-128-CCM`), `-7.4 dB` live sub-noise CSS SF10 dechirp peak (bin `928`, `+22.2 dB` above median), fixed-LO 4-protocol FDM composite spectrum, and `80 MS/s` Zadoff-Chu `ZC-256` indoor room CIR (`37.6 dB` PSR).*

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
│   ├── sdr-link/           #   13-tier adaptive encrypted link (CSS SF5–10, MSK, 64-pt OFDM, SACK, CSA, AES-128-CCM)
│   ├── sdr-radar/          #   Zadoff-Chu CIR, two-way ToF ranging, coherent micro-Doppler radar
│   └── sdr-bridge/         #   COBS + CRC-16 framed binary RPC router for host-attached SDR bridge
├── firmware/               # Excluded from host workspace; cross-compiled with +esp
│   ├── src/hal/            # Layer 2: Bare-metal SoC HAL (esp32, esp32s3, PIE SIMD ASM, SPSC, HW AES)
│   ├── src/boot.rs         #   Shared clock, UART, .bss-vs-DMA bounds check, and TX warning banner
│   └── src/bin/            # Layer 3: 22 standalone runnable firmware examples
├── tools/                  # Python 3 host client & plot generator (uv + ruff + mypy + pytest)
├── xtask/                  # Workspace task runner (`list`, `test`, `demo`, `clippy`, `build`, `flash`)
├── AGENTS.md               # Coding-agent instructions, invariants, and verification commands
└── docs/                   # Benchmarks, live OTA capture JSON, hardware notes, extending guide, and plots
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
| `16 / 40 / 80 MS/s` RX & `40 / 80 MS/s` TX DMA + RF control | RX + TX | `16 MS/s` RX only | Native `16 / 40 / 80 MS/s` RX (`RATE_40M`), exact whole-lap `CCOUNT` overrun detection, non-inverted `0..=82` RX gain (`2 us` PBUS settle), analog RC filter, RX/TX I/Q cal verified on S3; classic ESP32 RX verified (`TX` unimplemented) |
| Wideband RTSA (`80 MS/s` dual-core FFT, `5/6` LO divider) | `scan-rtsa` | — | Verified live on ESP32-S3 (**`15,004–15,008 sweeps/s`**, `64–65 us`/sweep; EU DECT Ch 0 lock verified) |
| Nordic ESB (`1 Mbps` GFSK, Auto-ACK) | `esb-prx` / `esb-ptx` | `esp32-esb-rx` (RX-only) | Verified live OTA on ESP32-S3 (**`1,100–1,105 ack/s`**, **`99.9%` ACK**, `852 us` min RTT, `0` steady ovr); classic ESP32 capture loop verified (`~60–62%` duty) |
| ETSI DECT (`1.88–1.90 GHz` GFSK, A-field) | Via `tune_hz_direct` | `esp32-dect-rx` (RX-only) | Verified live RX on classic ESP32 (**`938` CRC-OK / 15 s**, `691.0 snaps/s`, `~70%` duty, **`0` SPSC drops**) & S3 `5/6` LO carrier lock |
| TI CC2510 (`250k / 1M / 2M / 4M / 10M` GFSK/MSK) | `cc2510-rx/tx/ping/pong` | — | `TURBO-1M` (**`2,422–2,425 pkt/s`**, `99.8–99.9%` PDR, `0` ovr, cold-boot mid-TX recovery); native `40 MS/s` `TURBO-10M` (**`2,457–2,571 RTT/s`**, **`290–291 us` min RTT**, `94.4–95.8%` PDR, `0–3` whole-lap ovr) |
| IEEE 802.15.4 (Zigbee / Thread O-QPSK DSSS + Imm-ACK) | `zigbee-peer` + `bridge` | — | Verified live OTA (**`100.0%` / `36/36` Imm-ACK across full `22–127 B` max MTU**, `2.56–5.90 ms` min RTT, `0` ovr) |
| BLE LE 1M / 2M advertising sniffer & beaconing | `ble-sniffer` | — | Verified live OTA across ch 37/38/39 (`CRC-24` valid paired beacons, `0` ovr) |
| `sdr-link` (13-tier frontier: `CSS SF5–10`, `MSK`, `OFDM BPSK–64QAM`, SACK, CSA, AES-CCM) | `link-node/peer`, `ofdm-turbo-*`, `css-deep-*` | — | Verified live OTA: 8-tier `link-node/peer` + `39–40/40` SACK (`61–115 kbps`) + CSA + `80.0%` `CSS-SF7` (`CSS-SF8` single-core variance documented); `ofdm-turbo` (`360–410k` / pk `463k` MSK-4M, **`361–381k` 64-QAM @ `99.1–100%` ACK**, `296–337k` 16-QAM); `css-deep` SF10 down to **`-17.2 dB`** (`amp=1, g=100%`, `qdrop=0, ovr=0`) |
| Simultaneous 4-protocol FDM (`multich-*`, fixed LO) | `multich-rx` / `multich-tx` | — | Verified live OTA (**`98.5–99.5%` simultaneous decode across all 4 protocols**: CC2510, BLE ch39, sdr-link CCM, Zigbee ch25; **`0` steady ovr**) |
| Active radar (Zadoff-Chu CIR, two-way ToF, micro-Doppler) | `radar-init` / `radar-resp` | — | Verified live OTA (**`1,139–1,143 Hz` PRF**, `100%` valid, **`0.04–0.12 ns`** [`1.2–3.7 cm`] ToF std, `0` ovr) |
| Host-attached tri-port binary RPC bridge (`tools/sdr_bridge.py`) | `bridge` | — | Verified live over 921.6k UART0 (`17.6–18.2 ms` 83-bin scan, **`100%` `22–127 B` Zigbee Imm-ACK**; `bridge-usb-jtag` compile-checked only, not wired on bench) |

See [docs/BENCHMARKS.md](docs/BENCHMARKS.md) for the exact post-refactor measurements, medians/ranges, open regressions, and ELF SRAM/HW-AES audits, and [docs/HARDWARE_NOTES.md](docs/HARDWARE_NOTES.md) for the underlying silicon register documentation.

![Live silicon before vs. after comparison across ESP32-S3 and classic ESP32](docs/plots/ota_before_after.png)
*Head-to-head live silicon measurements (`ea9a2e0` baseline vs. current build across paired `ESP32-S3-N8R2` and local `ESP32-D0WD` boards): throughput/frame-rate speedups, packet delivery (gains and open single-core A/B dips), stall & latency reductions, and native `40 MS/s` `CC2510 TURBO-10M` progression.*

![ESP32-S3 over-the-air performance envelope](docs/plots/rf_envelope.png)
*Panel a plots the closed 13-tier `sdr-link` Pareto frontier (`-16.2 dB` to `+20.5 dB`, `37 dB` span: `CSS SF10–SF5`, `MSK-1M FEC/2M/4M`, `OFDM BPSK/QPSK/16-QAM/64-QAM`) alongside current 2× ESP32-S3 live OTA wall-clock AES-128-CCM goodput; Panel b compares measured bidirectional protocol RTT latency before (`ea9a2e0`) and after optimization on the same ladder.*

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
| `css-deep-rx` | `esp32s3` | RX-only | Sub-noise-floor CSS (`SF5–SF10`, default `SF10`) + soft Viterbi + AES-CCM receiver |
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
| `css-deep-tx` | `esp32s3` | `--tx` | Stepped-amplitude CSS (`SF5–SF10`, default `SF10`) transmitter for sensitivity testing |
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
