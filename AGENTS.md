# AGENTS.md

Project instructions and engineering invariants for coding agents working in `esp32-sdr-rs`.
Human-facing overview and quickstart live in `README.md`; hardware register notes in `docs/HARDWARE_NOTES.md`; extension patterns in `docs/EXTENDING.md`.

## Repository Layout

- `crates/*` — Layer 1 pure-Rust `#![no_std]` DSP and protocol crates (`sdr-core`, `sdr-esb`, `sdr-dect`, `sdr-cc2510`, `sdr-zigbee`, `sdr-ble`, `sdr-link`, `sdr-radar`, `sdr-bridge`). Member of the root Cargo workspace.
- `xtask/` — Host task runner (`list`, `test`, `demo [--plot]`, `clippy`, `build`, `flash`).
- `firmware/` — **Excluded** from the root workspace; cross-compiled with the Espressif `+esp` toolchain (`xtensa-esp32-none-elf`, `xtensa-esp32s3-none-elf`).
  - `firmware/src/hal/` — Layer 2 bare-metal SoC HAL (`esp32`, `esp32s3`, `pie/`, `pie_kernels.S`, `spsc.rs`).
  - `firmware/src/bin/` — Layer 3 standalone firmware binaries (22 apps).
- `tools/` — Python 3 host bridge client and plotting scripts managed with `uv` (`sdr_bridge.py`, `plot_demo.py`, `tests/`).
- `docs/` — `BENCHMARKS.md`, `ota_silicon_data.json`, `HARDWARE_NOTES.md`, `EXTENDING.md`, and generated figures in `docs/plots/`.

## Hard Invariants

- **Safe, portable DSP core (`crates/*`):**
  - `#![no_std]`, `#![forbid(unsafe_code)]`, zero heap allocation (`alloc` is never linked), and zero floating-point math outside `#[cfg(test)]`.
  - Respect workspace MSRV **`1.85`** (`clippy::incompatible-msrv` is denied).
  - Never add transmit code paths or `TxModem` implementations to strictly RX-only crates (`sdr-dect`).
  - Keep `sdr-link` compiling and passing tests both with `--all-features` (`crypto-ccm`) and `--no-default-features`.
- **Isolated `unsafe` and RX-only default (`firmware/`):**
  - Confine all MMIO, DMA, inline assembly, and `unsafe` code to `firmware/src/hal/` and `firmware/src/lib.rs` (panic/boot glue). Keep `firmware/src/bin/*` safe Rust (`unsafe_code = "deny"`).
  - All firmware builds MUST default to RX-only (`default = []`). Every transmit code path MUST be gated behind `#[cfg(feature = "tx")]`.
  - Keep `docs/BENCHMARKS.md` Section 7 and `tools/plot_demo.py` (`plot_sram_dma_map`) synchronized whenever `.bss` headroom changes materially.
- **SRAM DMA ceiling & HW-AES dead-code elimination (ESP32-S3):**
  - Hardware IQ DMA writes directly into SRAM (`0x3FFE_8000` on classic ESP32; `0x3FCB_0000` `BANK0` on ESP32-S3). Every release ELF's `_bss_end` MUST stay strictly below the DMA base.
  - Always pass `Esp32S3Pie` (`*_with(Esp32S3Pie, ...)`) on ESP32-S3 paths—never `ScalarDsp` or `BurstAdapter::push_iq10` on encrypted links—so `aes::soft::fixslice` is completely dead-code-eliminated (`0` software AES symbols in release ELFs).

## Build, Lint & Test Commands

Run the narrowest checks covering your change while iterating, and run the matching CI checks before finishing:

### Host Rust workspace (no ESP toolchain required)
```bash
cargo fmt --all --check
cargo clippy --workspace --all-features --all-targets -- -D warnings
cargo clippy -p sdr-link --no-default-features --all-targets -- -D warnings
cargo test --workspace --all-features
cargo test -p sdr-link --no-default-features
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --all-features --no-deps
cargo xtask demo            # zero-hardware modem smoke test -> target/demo_data.json
cargo xtask demo --plot     # also regenerates docs/plots/*.png (uses docs/ota_silicon_data.json)
```

### Python tools (`tools/`)
```bash
cd tools
uv run ruff check .
uv run ruff format --check .
uv run mypy sdr_bridge.py plot_demo.py tests
uv run pytest
```

### Firmware Xtensa cross-checks (`firmware/`, requires `espup`)
```bash
source ~/export-esp.sh
cd firmware
cargo +esp fmt --check
cargo +esp clippy --release --target xtensa-esp32-none-elf --no-default-features --features esp32 --bins -- -D warnings
cargo +esp clippy --release --target xtensa-esp32s3-none-elf --no-default-features --features esp32s3 --bins -- -D warnings
cargo +esp clippy --release --target xtensa-esp32s3-none-elf --no-default-features --features esp32s3,tx --bins -- -D warnings
cargo +esp clippy --release --target xtensa-esp32s3-none-elf --no-default-features --features esp32s3,tx,ota-dump --bins -- -D warnings
cargo +esp clippy --release --target xtensa-esp32s3-none-elf --no-default-features --features esp32s3,tx,bridge-usb-jtag --bin bridge -- -D warnings
```

### Release ELF memory & HW-AES audit (ESP32-S3)
```bash
xtensa-esp32s3-elf-nm -C firmware/target/xtensa-esp32s3-none-elf/release/<bin> | grep -E ' _bss_end$|aes::soft|ScalarDsp.*Aes128'
```
Verify `_bss_end < 0x3fcb0000` and zero matches for `aes::soft` / `ScalarDsp.*Aes128`.

## Embedded & DSP Performance Guidelines

- **No 64-bit divisions or non-power-of-two `%` in Xtensa hot loops:** Replace repeated `/` or `%` with bitmasks (`& (N - 1)`) or precomputed Q-format reciprocal multiply-shifts.
- **16-byte alignment for PIE SIMD:** Align hot `i8`/`i16`/`Complex32` buffers passed to `Esp32S3Pie` kernels (`#[repr(align(16))]`) so 128-bit `ee.*` instructions stay on the aligned fast path.
- **Keep `40 MS/s` streaming `TxStream` fills well under `384 µs` per `15,360`-word bank:** Watch Xtensa disassembly for LLVM lowering fixed-size copies (`> 32 B`) to per-iteration ROM `memcpy` calls or emitting `mull` for non-power-of-two LUT strides.
- **Size burst buffers for 8-byte RFC 3610 CCM MIC + extensions:** Encrypted `sdr-link` frames carry up to `12 base + 2 CSA + 4 epoch + payload + 8 MIC + 2 CRC` wire bytes; size `BurstExtractor` / `MskScratch` with pre/post gate guard margin.
- **Guard Core 1 stack:** Avoid large stack arrays inside `start_app_core` closures; place large buffers in `ConstStaticCell` (`.bss`) and isolate heavy helpers with `#[inline(never)]`.
- **Optional `ota-dump` feature:** Keep diagnostic waveform capture buffers behind `#[cfg(feature = "ota-dump")]` so production binaries keep maximum SRAM headroom and zero UART timing jitter.

## Security, Privacy & Benchmark Hygiene

- **Test keys only:** Never commit real pre-shared keys; firmware examples use `INSECURE_EXAMPLE_AES128_KEY` (`firmware/src/boot.rs`) and emit a boot-time warning.
- **RF privacy — NEVER leak ambient identifiers:** When capturing or documenting live over-the-air tests, NEVER commit real neighbor/ambient RF identifiers (Wi-Fi/BLE MAC addresses, DECT base RFPIs, Zigbee/Thread extended addresses, or raw ambient captures). Always redact them (e.g. `<redacted>`) before writing docs, logs, or commit messages.
- **Honest benchmarks:** Report only measurements actually observed on hardware. Pair throughput/ACK/MER metrics from the same run, include medians/ranges and overrun counts, and document open regressions or unverified paths plainly in `docs/BENCHMARKS.md`.
- **Reproducible figures:** Track live capture arrays in `docs/ota_silicon_data.json` so `cargo xtask demo --plot` reproduces the live silicon figures deterministically.
