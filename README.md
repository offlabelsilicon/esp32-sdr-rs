![esp32-sdr-rs](docs/images/esp32-s3-software-radio.png)

A **modular, bare-metal `#![no_std]` Rust software-defined radio (SDR) framework** for **ESP32-S3** (RX/TX, `1.84–2.79 GHz`, up to `80 MS/s`) and **classic ESP32** (RX-only, `16 MS/s`) — running real-time DSP, FEC, and authenticated encryption directly on-chip with no ESP-IDF, no FreeRTOS, and no tethered PC required.

- **Portable, safe DSP & protocol crates (`crates/*`)** — 9 `#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap, fixed-point crates sharing static-dispatch traits (`StreamingRxModem`, `BurstRxModem`, `TxModem`, `PacketEndpoint`, `RadioMux`, `DspAccel`). Develop and test any PHY/MAC on your host with `cargo test`, multiplex protocols on one radio, and run the exact same code on silicon.
- **Pluggable SoC & board HAL (`firmware/src/hal/`)** — Isolates all MMIO, IQ DMA, RF PLL, analog filter, 128-bit PIE SIMD, hardware AES-128, and `unsafe` code behind `Radio`, `StreamingRadio`, and `DspAccel` (see [docs/EXTENDING.md](docs/EXTENDING.md) to add boards or SoCs).
- **27 bare-metal apps, native USB-OTG / CDC-NCM NICs, `sdr-otg` & `sdr-tun` host tools (`firmware/src/bin/`, `tools/`)** — Standalone binaries covering standard 2.4 GHz / DECT protocols, bare-metal 802.11g/n & RW-BLE driverless encrypted Ethernet NICs (`wifi_ncm`, `ble_ncm`, `link_modem`), USB-OTG 802.11 Radiotap/PCAPNG monitor (`wifi_monitor`) & `rtl_tcp`/80 MHz RTSA/SigMF SDR (`otg_sdr`), simultaneous 4-protocol FDM, active radar, and a COBS+CRC16 host RPC bridge.

> **Transparency & Provenance**
> Built iteratively with AI assistance on top of published community reverse-engineering of the ESP32/ESP32-S3 radio front-end (see [Credits](#credits--upstream-research)), plus bare-metal 802.11 MAC (`wifi_mac.rs`) and RW-BLE (`rw_ble.rs`) register sequences reverse-engineered directly from ESP32-S3 `libpp.a` / `libbtdm_app.a` disassembly and MIT-licensed `esp-open-radio` silicon measurements. Every DSP crate is unit-tested on host, and live figures in [docs/BENCHMARKS.md](docs/BENCHMARKS.md) come from physical ESP32-S3 and ESP32 silicon—including single-core variance and compile-only paths.

![Live over-the-air ESP32-S3 signal gallery](docs/plots/waveforms_4panel.png)
*Live over-the-air `2,475 MHz` captures on `ESP32-S3-N8R2` (tracked in `docs/ota_silicon_data.json`, reproduced by `cargo xtask demo --plot`): 64-QAM OFDM constellation (`22.3 dB` MER), sub-noise CSS SF10 dechirp peak, 4-protocol fixed-LO FDM spectrum, and `80 MS/s` Zadoff-Chu indoor CIR.*

---

## Supported Protocols & Capabilities

| Protocol / Capability | Crate | Targets | Highlights (Live Silicon) |
| :--- | :--- | :--- | :--- |
| **Custom Adaptive Encrypted Link** | [`sdr-link`](crates/sdr-link) | ESP32-S3 (RX/TX) | Adaptive 8-tier negotiated `MCS 0–7` (13 PHY tiers incl. `css-deep` to `-17.2 dB`), AES-128-CCM, SACK, HARQ, CSA *(see below)* |
| **IEEE 802.15.4 / Zigbee** | [`sdr-zigbee`](crates/sdr-zigbee) | ESP32-S3 (RX/TX) | `250 kbps` O-QPSK DSSS + Imm-ACK; **`100%`** (`36/36`) across full `22–127 B` MTU (`2.56–5.90 ms` min RTT) |
| **Bare-Metal 802.11g/n MAC & NIC** | `wifi-ncm`, `wifi-monitor` | ESP32-S3 (RX/TX) | Bare-metal `0x6003_3000` MAC (zero `libnet80211`/`libpp`): driverless `cdc_ncm` NIC w/ HW SIFS+ACK, dynamic rate (`6M..MCS7 65M`), 4-msg CMAC session auth + HW AES-CCM (**`2.14–3.10 Mbps` TCP rx**, **`2.20 Mbps` 0%-loss UDP rx**, **`4.1 ms` min ping**); USB-OTG Radiotap/PCAPNG monitor + raw TX injection |
| **Bluetooth Low Energy** | [`sdr-ble`](crates/sdr-ble), `ble-ncm` | ESP32-S3 (RX/TX) | `LE 1M / 2M` SDR sniffer + bare-metal RW-BLE (`0x6003_1000`) encrypted `cdc_ncm` NIC supporting **LE 1M / 2M / Coded S=2 / Coded S=8**, 37-ch CSA #2 AFH, CMAC session keys (**`526 kbps` LE 2M TCP rx**, **`478 kbps` 0%-loss UDP rx**; full-MTU `1,200 B` ping + TCP/UDP verified on `S=2` & `S=8`) |
| **USB-OTG Raw SDR (`rtl_tcp` / RTSA / SigMF)** | `otg-sdr`, [`sdr-otg`](tools/sdr-otg) | ESP32-S3 (RX) | Native USB-OTG `400 kS/s` `rtl_tcp` server (`1.84–2.79 GHz`), `80 MHz` RTSA waterfall, `80 MS/s` SigMF burst capture, and `wifi-pcap` Radiotap/PCAPNG bridge |
| **Nordic ESB (`nRF24`)** | [`sdr-esb`](crates/sdr-esb) | S3 (RX/TX), ESP32 (RX) | `1 Mbps` 2-GFSK + Auto-ACK + HID parser (**`1,039–1,105 ack/s`**, `99.3–99.9%` ACK on S3) |
| **TI CC2510 / RF4** | [`sdr-cc2510`](crates/sdr-cc2510) | ESP32-S3 (RX/TX) | `250 kbps – 10 Mbps` GFSK/MSK (`99.9%` PDR @ `1M`; **`2,457–2,571 RTT/s`**, **`290 us`** min RTT @ native `40 MS/s` `10M`) |
| **ETSI DECT** | [`sdr-dect`](crates/sdr-dect) | ESP32 (RX), S3 (LO lock) | `1.88–1.90 GHz` GFSK A-field receiver (**`938` CRC-OK / 15 s**, `0` drops on classic ESP32; strictly RX-only) |
| **4-Protocol Fixed-LO FDM** | `multich-rx/tx` | ESP32-S3 (RX/TX) | Zero-hop simultaneous decode of CC2510 + `sdr-link` CCM + Zigbee + BLE (**`96.9–100%`** across all 4, `0` steady ovr) |
| **Active Radar & Ranging** | [`sdr-radar`](crates/sdr-radar) | ESP32-S3 (RX/TX) | `80 MS/s` Zadoff-Chu CIR, two-way ToF (**`1.14 kHz` PRF**, **`0.04–0.18 ns`** std), micro-Doppler (`±34.4 m/s`) |
| **Wideband RTSA** | `scan-rtsa` | ESP32-S3 (RX) | `80 MS/s` dual-core FFT spectrum analyzer (**`15,004–15,008 sweeps/s`**, `±35 MHz` span, zero hops) |
| **Encrypted Packet-Radio NIC** | [`sdr-link`](crates/sdr-link), [`sdr-bridge`](crates/sdr-bridge) | ESP32-S3 (RX/TX) | Dual-core `link_modem` + native Rust `sdr-tun` L3 IPv4/IPv6 TUN (`MTU 1280`, HW AES-CCM, `246–288 kbps` TCP BBR, `318 kbps` lossless UDP, `9.7 ms` min ping, `0` ovr) |
| **Host RPC Bridge** | [`sdr-bridge`](crates/sdr-bridge) | ESP32-S3 (RX/TX) | Tri-port COBS+CRC16 bridge + `tools/sdr_bridge.py` (`921.6k` UART0: `17.6 ms` 83-bin scan; USB-JTAG compile-checked) |

---

## Custom Adaptive Encrypted Protocol (`sdr-link`)

Beyond standard radios, `esp32-sdr-rs` ships **`sdr-link`** — a custom PHY + MAC + crypto stack in pure `#![no_std]` Rust:

- **13 PHY tiers (`37 dB` SNR span), 8 auto-negotiated (`MCS 0–7`):** `LinkController` / `LinkSession` negotiates across `CSS-SF8/SF7`, `MSK 1M-FEC / 2M / 4M`, and 64-pt `OFDM QPSK / 16-QAM / 64-QAM` (up to **`444 kbps`** `ofdm_turbo` / **`359 kbps`** encrypted `1,280 B` SAR goodput at `100%` delivery; **`636 kbps`** `MSK-4M` `ofdm_turbo` / **`389 kbps`** SAR at `1.9 ms` RTT), while standalone `css-deep` (`SF10..SF5`, live decode to **`-17.2 dB`** on `SF10`) and `OFDM-BPSK` extend the static PHY envelope.
- **Variable-length 10-bit wire framing (up to `1,023 B` PHY ceiling):** OFDM `SIG` carries an 18-bit `net_id`-bound CRC-6 header (`10-bit` wire length + `2-bit` `sub_mcs`) and MSK carries a 10-bit CRC-6 length header (6-byte majority-voted on `MSK-1M-FEC`), paired with `#![no_std]` dynamic-MTU SAR (`sdr-core::sar`) and L2 small-packet batching so `1,280 B` IPv4/IPv6 datagrams cross `OFDM-64QAM` in 2 radio frames (`654 B` encrypted payload each). *(Note: this wire-format bump is not interoperable with older 8-bit `SIG`/MSK builds; flash both peers from the same revision.)*
- **Hardware-backed encryption:** **RFC 3610 AES-128-CCM** (RustCrypto `ccm 0.5`, 8-byte MIC, 64-bit sliding replay window) running on the ESP32-S3 AES peripheral (`0` software AES tables linked).
- **SACK, HARQ & CSA:** 16-packet Selective ACK bursts, `3.0 us` PIE Chase-combining HARQ, and encrypted 3-frame Channel Switch Announcements driven by an `11 ms` 83-bin ISM scan.

![sdr-link adaptive MCS staircase, encrypted CSA hop, and live SACK goodput](docs/plots/sdr_link_adaptive.png)
*Left: host simulation (lossless frames) of the real `LinkController` stepping down on a scripted fade, executing an encrypted 3-frame CSA hop (`ch 75 -> 18`), and climbing back up with hysteresis. Right: live ESP32-S3 authenticated SACK goodput.*

![ESP32-S3 over-the-air performance envelope](docs/plots/rf_envelope.png)
*Left: `sdr-link` 13-tier Pareto frontier (`-16.2 dB` to `+20.5 dB`). Right: bidirectional protocol RTT latency before (`ea9a2e0`) vs. current build.*

![Bare-metal encrypted driverless NIC benchmarks on ESP32-S3](docs/plots/nic_benchmarks.png)
*Live two-board ESP32-S3 bare-metal hardware MAC/LL driverless CDC-NCM NICs (`wifi_ncm` 802.11n MCS7 and `ble_ncm` LE 2M / Coded S=2 / Coded S=8, HW AES-128-CCM + 4-message CMAC `SessionAuth`, MTU 1280, shared 12 Mbps USB TT): receiver goodput and 0%-loss ping RTT.*

![Live silicon before vs. after comparison across ESP32-S3 and classic ESP32](docs/plots/ota_before_after.png)
*Live silicon comparison (`ea9a2e0` baseline vs. current build): throughput speedups, delivery rates (including single-core variance), stall/latency reductions, and native `40 MS/s` `CC2510 TURBO-10M` progression. Full tables, medians/ranges, and ELF audits live in [docs/BENCHMARKS.md](docs/BENCHMARKS.md); silicon register details live in [docs/HARDWARE_NOTES.md](docs/HARDWARE_NOTES.md).*

---

## Architecture & Workspace Modules

![How esp32-sdr-rs works: Stock Vendor SDK vs. Bare-Metal Stack](docs/plots/stack_architecture.png)
*Stock ESP-IDF/Arduino firmware routes radio traffic through closed-source Wi-Fi/BLE protocol blobs (`libnet80211.a`, `libpp.a`, `libbtdm_app.a`), exposing only vendor APIs (sockets, GATT, promiscuous, `80211_tx`, CSI). `esp32-sdr-rs` drops all closed protocol blobs, uses `libphy.a`/ROM only for analog RF calibration and channel tuning/TX hold, and drives raw I/Q DMA, PIE SIMD, and hardware MAC/LL registers directly from bare-metal `#![no_std]` Rust.*

```text
esp32-sdr-rs/
├── crates/                 # Layer 1: Pure-Rust #![no_std], #![forbid(unsafe_code)], zero-heap DSP
│   ├── sdr-core/           #   Fixed-point I/Q primitives, NCO, FFT, Viterbi FEC, Radio & DspAccel traits
│   ├── sdr-esb/            #   Nordic Enhanced ShockBurst (1 Mbps 2-GFSK) + HID parser
│   ├── sdr-dect/           #   ETSI EN 300 175-2/-3 DECT GFSK receiver & A-field decoder (RX-only)
│   ├── sdr-cc2510/         #   TI CC2510 multi-rate GFSK/MSK packet radio (250 kbps – 10 Mbps)
│   ├── sdr-zigbee/         #   IEEE 802.15.4 (Zigbee/Thread/Matter) 250 kbps O-QPSK DSSS + Imm-ACK
│   ├── sdr-ble/            #   BLE LE 1M / 2M GFSK PHY & Advertising PDU parser/builder
│   ├── sdr-link/           #   Adaptive encrypted link: 8 negotiated MCS + css-deep (13 PHY tiers), SACK, HARQ, CSA, AES-CCM
│   ├── sdr-radar/          #   Zadoff-Chu CIR, two-way ToF ranging, coherent micro-Doppler radar
│   └── sdr-bridge/         #   COBS + CRC-16 framed binary RPC router for host-attached SDR bridge
├── firmware/               # Cross-compiled bare-metal firmware (+esp)
│   ├── src/hal/            # Layer 2: SoC HALs (esp32, esp32s3, PIE SIMD ASM, SPSC, HW AES)
│   ├── src/boot.rs         #   Shared clock, UART, .bss-vs-DMA bounds check, and TX warning banner
│   └── src/bin/            # Layer 3: 27 standalone firmware apps (incl. `wifi_ncm`, `ble_ncm`, `link_modem`, `wifi_monitor`, `otg_sdr`)
├── tools/                  # Native Rust `sdr-tun` (L3 TUN) & `sdr-otg` (`rtl_tcp`/RTSA/SigMF/`wifi-pcap`) + Python bridge & plots
├── xtask/                  # Workspace CLI (`list`, `test`, `demo`, `clippy`, `build`, `flash`)
└── docs/                   # BENCHMARKS.md, HARDWARE_NOTES.md, EXTENDING.md, plots, and capture JSON
```

**Core engineering invariants:**
- **Zero-unsafe, zero-heap, integer DSP:** `crates/*` enforce `#![no_std]`, `#![forbid(unsafe_code)]`, no allocator, and no floats outside `#[cfg(test)]`.
- **Zero-duplication acceleration:** Modems are generic over `DspAccel` (`ScalarDsp` on host tests, `Esp32S3Pie` 128-bit SIMD + HW AES on ESP32-S3, `3.6×–9.4×` faster).
- **Verified SRAM/DMA isolation:** Every release ELF is checked (and verified at boot) so static `.bss` stays below hardware IQ DMA (`0x3FCB_0000` on ESP32-S3, `0x3FFE_8000` on classic ESP32).
- **Built to extend:** New protocols, firmware apps, board profiles, or SoC HALs plug in cleanly—see [docs/EXTENDING.md](docs/EXTENDING.md) for copy-paste skeletons.

---

## Regulatory & Transmit Policy

**All firmware builds default to receive-only (RX-only).** Transmit code paths are excluded at compile time unless explicitly enabled with `--tx` (`cargo xtask`) or `--features tx` (`cargo`).

- There are **no artificial frequency-band lockouts** in the HAL; enabling `--tx` unlocks the full hardware tuning range (`1,842–2,790 MHz` on ESP32-S3) and emits both compile-time and boot-time warnings.
- **You are solely responsible** for complying with your local radio regulations, band plans, duty-cycle rules, and EIRP limits. Use a shielded RF enclosure or coaxial attenuators when testing outside license-exempt bands.
- Example encrypted binaries use a publicly known test key (`INSECURE_EXAMPLE_AES128_KEY` in `firmware/src/boot.rs`). Never deploy it in production; provision a random pre-shared key out-of-band.

---

## Quickstart

### 1. Host Tests & Zero-Hardware Demo (No ESP Toolchain Needed)

All 9 DSP/protocol crates build and test on standard stable Rust (`>= 1.88`):

```bash
cargo xtask test           # fmt, clippy (with & without crypto-ccm), unit tests, rustdoc
cargo xtask demo           # end-to-end noisy I/Q modem demo -> target/demo_data.json
cargo xtask demo --plot    # also regenerates docs/plots/*.png via uv + matplotlib
```

### 2. Python Host Bridge Tools

```bash
cd tools
uv sync
uv run ruff check .
uv run mypy sdr_bridge.py plot_demo.py tests
uv run pytest
```

### 3. Build & Flash Firmware (Xtensa Toolchain)

Requires the Espressif Rust toolchain via [`espup`](https://github.com/esp-rs/espup) and [`espflash`](https://github.com/esp-rs/espflash):

```bash
cargo install espup espflash
espup install
source ~/export-esp.sh

cargo xtask list                                # list all 27 apps & TX requirements
cargo xtask build scan-rtsa                     # RX-only build
cargo xtask flash scan-rtsa /dev/ttyUSB0
cargo xtask build wifi-ncm --tx                 # bare-metal 802.11g/n encrypted driverless CDC-NCM NIC
cargo xtask build ble-ncm --tx                  # bare-metal RW-BLE (1M/2M/S2/S8) driverless CDC-NCM NIC
cargo xtask build wifi-monitor --tx             # bare-metal 802.11 USB-OTG Radiotap/PCAPNG monitor + TX
cargo xtask build otg-sdr                       # RX-only native USB-OTG rtl_tcp / 80 MHz RTSA / SigMF SDR
cargo xtask build link-modem --tx               # dual-core adaptive SDR NIC (UART @ 4 Mbaud)
cargo xtask build link-modem --tx --usb-otg     # optional native USB-OTG CDC-ACM transport
cargo xtask build link-modem --tx --usb-ncm     # driverless USB-OTG CDC-NCM Ethernet NIC (no daemon)
cargo xtask flash link-modem /dev/ttyUSB0 --tx
cargo xtask clippy                              # lint host + all firmware feature matrices
```

### 3b. Native USB-OTG SDR & 802.11 Monitor (`otg_sdr` / `wifi_monitor` + `sdr-otg`)

```bash
# Stream 400 kS/s IQ to SDR++ / GQRX / rtl_433 over rtl_tcp:
cargo run --release -p sdr-otg -- rtl-tcp --port /dev/ttyACM0 --listen 127.0.0.1:1234
# Live 80 MHz wideband RTSA waterfall or 80 MS/s SigMF burst capture (writes capture.cs8 + capture.sigmf-meta):
cargo run --release -p sdr-otg -- rtsa --port /dev/ttyACM0 --avg 8
cargo run --release -p sdr-otg -- burst --port /dev/ttyACM0 --freq 2422000000 --out capture.cs8
# Capture bare-metal 802.11 Radiotap/PCAPNG (or pipe live to Wireshark via --out -):
cargo run --release -p sdr-otg -- wifi-pcap --port /dev/ttyACM0 --channel 6 --out wifi.pcapng
```

### 4. Encrypted IPv4 / IPv6 Packet-Radio Tunnel (`link_modem` + `sdr-tun`)

Flash `link-modem --tx` to two ESP32-S3 boards and attach `sdr-tun` on each host (Linux `/dev/net/tun` or macOS `utun`, with automatic rollback of interface/route/qdisc tuning on `Ctrl-C`):

```bash
# Node A (Linux example; pass --key <32-hex> in production instead of the dev default)
cargo run --release -p sdr-tun -- \
  --port /dev/ttyACM0 --dev sdr0 --local 10.77.0.1/30 --peer 10.77.0.2 \
  --ipv6 fd77::1/64 --node-addr 0x0001 --peer-addr 0x0002

# Node B
cargo run --release -p sdr-tun -- \
  --port /dev/ttyACM1 --dev sdr1 --local 10.77.0.2/30 --peer 10.77.0.1 \
  --ipv6 fd77::2/64 --node-addr 0x0002 --peer-addr 0x0001
```

By default, `sdr-tun` (and driverless `--usb-ncm`) uses `--mcs-steps 2,3,5,6,7` (`MSK-1M-FEC → MSK-2M → OFDM QPSK/16QAM/64QAM`, skipping uncoded `MSK-4M`). Pass `--mcs-steps 2,3,4` for ultra-low-latency short-range MSK (`~1.9 ms` RTT at `MSK-4M`), `--mcs-steps 2,3,4,5,6,7` for the full ladder, or a single tier like `--mcs-steps 64qam` to lock a fixed MCS.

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
| `otg-sdr` | `esp32s3` | RX-only | Dual-core native USB-OTG `400 kS/s` `rtl_tcp` IQ streamer, `80 MHz` RTSA waterfall, and `80 MS/s` SigMF burst capture |
| `wifi-ncm` | `esp32s3` | `--tx` | Bare-metal `0x6003_3000` 802.11g/n (`6M..MCS7 65M`) encrypted driverless USB-OTG `cdc_ncm` Ethernet NIC (CMAC session auth + HW AES-CCM, zero `libnet80211`/`libpp`) |
| `wifi-monitor` | `esp32s3` | `--tx` | Bare-metal `0x6003_3000` USB-OTG 802.11b/g/n Radiotap/PCAPNG sniffer, channel hopper & raw MPDU TX injector (`sdr-otg wifi-pcap`) |
| `ble-ncm` | `esp32s3` | `--tx` | Bare-metal RW-BLE (`0x6003_1000`) encrypted driverless `cdc_ncm` Ethernet NIC (`LE 1M / 2M / Coded S=2 / S=8`, 37-ch CSA #2 AFH, CMAC session auth + HW AES-CCM) |
| `link-modem` | `esp32s3` | `--tx` | Dual-core adaptive encrypted packet-radio NIC (`4 Mbaud` UART0, `--usb-jtag`, `--usb-otg`, or driverless `--usb-ncm`) |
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
- **[simantic-dev/esp-open-radio](https://github.com/simantic-dev/esp-open-radio)** (MIT, Copyright © 2026 The esp-open-radio contributors) — Silicon measurements of the ESP32-S3 RivieraWaves RW-BLE (`0x6003_1000`) register map, Exchange Memory paging, and event-sequencer handshake referenced in `rw_ble.rs`.
- **[Keven-Crick/esp32-space-observatory](https://github.com/Keven-Crick/esp32-space-observatory)** (GPL-3.0) — Inspiration for single-cycle `nop.n` sled `CCOUNT` trigger alignment and cached-register PLL hopping.
- **[esp-rs / esp-hal](https://github.com/esp-rs/esp-hal)** and **[RustCrypto](https://github.com/RustCrypto)** (`aes`, `ccm`, `zeroize`, `subtle`) — Bare-metal Rust HAL and audited `no_std` cryptography.

---

## License

Licensed under the **GNU General Public License v3.0 or later** (`GPL-3.0-or-later`). See [LICENSE](LICENSE) for the full text.
