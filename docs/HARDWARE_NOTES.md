# Hardware & Silicon Reference

Register-level reference for the bare-metal radio, analog filter, PLL, DMA, and SIMD drivers in `firmware/src/hal/` across **ESP32-S3** and **classic ESP32** (`esp-hal` + `esp-phy`, no ESP-IDF/FreeRTOS).

---

## 1. Baseband I/Q Overview

- **Complex I/Q baseband:** The RF mixer downconverts the carrier around the local oscillator (**LO**) into orthogonal **I** (in-phase) and **Q** (quadrature) streams. Phase slope gives frequency offset (`f_sig - f_LO`); magnitude gives envelope amplitude.
- **Packed 32-bit DMA words:** Hardware IQ DMA writes/reads packed signed 12-bit/16-bit `(I, Q)` words directly in internal SRAM at `16`, `40`, or `80 MS/s`.
- **PLL / SDM:** A fractional-N Sigma-Delta Modulator multiplies the `40 MHz` crystal to synthesize the LO with sub-kHz resolution.

---

## 2. ESP32-S3 Radio Engine (`firmware/src/hal/esp32s3/`)

### 2.1 Power, Clocks & PHY Bring-Up (`regs::power_on()`)

| Register | Address | Operation |
| :--- | :--- | :--- |
| `SYSTIMER_CONF` | `0x6002_3000` | Set bits `31:30` to enable crystal-locked `16 MHz` Unit 0 |
| `POWER` | `0x6000_8090` | Clear `FORCE_OFF` (`1 << 17`), wait `10 us` |
| `CLOCKS` | `0x6002_6014` | Set `RADIO_CLOCKS = 0x0078_078F \| (1 << 6)` |
| `RESETS` | `0x6002_6018` | Pulse `RADIO_RESETS = 0b10_1010_0001_1111` high then low |
| `ISOLATION` | `0x6000_8094` | Clear `FORCE_ISOLATION` (`1 << 28`) |

After power-on: `esp_phy::enable_phy()` → `phy_wifi_enable_set(1)` → `set_chanfreq(2412, 0)` → `set_rf_freq_offset(0, mhz, khz)` → `stop_tx_tone(1)` → ROM RX path (`rom_pbus_workmode` `0x4000_5E2C`, `rom_pbus_xpd_tx_off` `0x4000_5E50`, `rom_pbus_xpd_rx_on(1)` `0x4000_5E44`, `rom_set_rxclk_en(1)` `0x4000_5F10`).

### 2.2 IQ DMA SRAM Banks & Stack Safety

![ESP32-S3 DRAM and IQ DMA bank layout](plots/sram_dma_map.png)

| Bank | SRAM Range | Words (32-bit) | `MEMORY_USE` (`0x600C_101C`) |
| :--- | :--- | ---: | :--- |
| **Bank 0** | `0x3FCB_0000..0x3FCB_FFFF` | `16,384` | `bit 0` (`1 << 0`) |
| **Bank 1** | `0x3FCC_0000..0x3FCC_FFFF` | `16,384` | `bit 1` (`1 << 1`) |

- **`.bss` invariant:** Static `.bss` must end below `0x3FCB_0000` (`boot.rs` checks `_bss_end` at boot and halts on overlap).
- **Stack invariant:** `esp-hal` places CPU0's stack at the top of DRAM growing downward into `0x3FCD_0000+`. Restricting DMA to Banks 0–1 avoids stack collisions while still providing double-buffered ping-pong streaming.

### 2.3 Circular RX (`16` / `40` / `80 MS/s`) & TX (`40` / `80 MS/s`)

| Register | Address | Key Bits / Behavior |
| :--- | :--- | :--- |
| `CONTROL` | `0x6003_3D5C` | `RUN` (`1<<31`), `TRIGGER` (`1<<19`), `DONE` (`1<<18`), `CIRCULAR` (`1<<17 \| 1<<14`), `RATE_16M` (`1<<16`, `15` cyc/w), `RATE_40M` (`1<<15`, `6` cyc/w), both `0` = `80 MS/s` (`3` cyc/w) |
| `WRITE_INDEX` | `0x6003_3D60` | Hardware ring write pointer modulo `16,384` words (`1,024 / 409.6 / 204.8 us` per lap at `16 / 40 / 80 MS/s`) |
| `SOURCE` | `0x6003_3D90` | `RECEIVED = 0x000C_2040` routes ADC I/Q into the dump engine |
| `TX_CONTROL` | `0x6003_3D64` | Default `40 MS/s` (`6` cyc/w); `TX_RATE_80M = 1 << 15` (`3` cyc/w). Holding `TRIGGER` streams multi-bank circular TX (`15,360` w = `384 us`/bank @ `40 MS/s`, IRAM `CCOUNT`-paced via `tx_dma.rs`) |

- **IRAM polling & exact whole-lap overruns (`regs.rs`, `rx_dma.rs`):** Core 0 polls `WRITE_INDEX` from IRAM (`#[esp_hal::ram]`), flips `MEMORY_USE`, re-samples `cur2` after the flip to prevent index slip, and compares elapsed `CCOUNT` against the ring lap budget so stalls `>= 1` full lap are never masked by `& 0x3FFF`.
- **Single-cycle radar alignment:** `poll_and_flip_ring_ccount_iram` latches `240 MHz` `CCOUNT` on the `WRITE_INDEX` edge; `pie_trigger_at_ccount` (`pie_kernels.S`) uses a computed-jump 64-instruction `nop.n` sled for exact `4.167 ns` trigger placement.

### 2.4 RX Gain, Analog Filters & I/Q Calibration (`rf_ctrl.rs`)

| Subsystem | Register / Bus | Details |
| :--- | :--- | :--- |
| **Manual RX gain** | `0x6001_C02C[31:24]` | Non-inverted `0` (min) .. `RX_GAIN_INDEX_MAX = 82` (max, `~1 dB/step`, matching observed `GAIN[14:8] = 0x52`). `set_rx_gain_pct` scales `0..=100%` linearly and persists across retunes/TX. Wait `PBUS_LATCH_SETTLE_US = 2 us` for RX clock-domain latch (`0/50` misses vs `49/50` immediate). |
| **PBUS gain readback** | `0x6000_6118[17:9]` (RF), `0x6000_611C[26:18]` (BB) | Exposed via `RfDiag` for live gain verification. |
| **Analog RX/TX filters** | `I2C_BB_FILTER` (`0x67`), `FE_WIDTH_REG` (`0x6000_6100`), `BB_ENABLE_REG` (`0x6002_600C`) | `set_rx_wideband_40m` / `set_rx_filter_codes(0..=63)` sets `FE_WIDTH_REG \|= 0x0012_0000` and `BB_ENABLE_REG \|= 0x4`, pulses the baseband enable bit, and writes regs `6/7` (`40 MHz` path; `4/5` for `20 MHz`): `0` = widest `±35 MHz`, `63` = `-37.4 dB` @ `+15 MHz`. `set_tx_wideband` writes `0` to regs `12/13`. Boot codes saved for `restore_rx_filter_codes()`. |
| **Manual RX I/Q** | `0x6000_607C[28:16]` | `set_rx_iq_correction(a, p)` sets `bit 27 = 1` and clears `bit 28 = 0` (hardware auto-cal overrides manual writes when `bit 28 = 1`). `restore_rx_iq_correction()` restores boot word verbatim. |
| **PA TX I/Q self-cal** | `0x6000_607C[12:0]` | `calibrate_tx_iq()` runs the ROM PA envelope self-cal (`~23 ms`) and masks only `TX_IQ_MASK` (`0x1FFF`) so RX I/Q bits `[31:13]` are never disturbed. |

### 2.5 RF PLL Tuning & `5/6` LO Divider (`rf_pll.rs`)

![RF synthesizer tuning coverage and verified 2.4 GHz protocol bands](plots/rf_tuning_map.png)

- **ROM fast tuning (`tune_rom_khz` / `fast_tune_khz`):** `~603–618 us`/hop with fractional-kHz support, automatic `5/6` LO divider switching (`< 2,210 MHz` ↔ `2.4 GHz`), and wideband filter/gain preservation.
- **Direct `regi2c` tuning (`tune_hz_direct`):**
  - `I2C_SDM` (`0x63` regs `3..5`, latched via reg `0`: `0x07 -> 0x17`): 24-bit fractional-N word (`457.76 Hz` direct / `381.47 Hz` in `5/6` mode).
  - `I2C_RFPLL` (`0x62`): triggers VCO auto-cal (`reg 0`, wait `reg 7 bit 1`), then centers the 9-bit VCO cap (`reg 1` + `reg 2 bit 4`) across the widest locked run (`reg 12 & 0x0C == 0`).
  - `I2C_CKGEN` (`0x65` reg `0` bit `4`): enables the **`5/6` LO divider**, extending `2,210–2,790 MHz` down to `1,841.67–2,325 MHz` (EU DECT). Always calibrate VCO before enabling `5/6`.
- **Cached hopping & fine trim:** `tune_hz_cached` stores up to 16 calibrated `(lo_hz, sdm_word, mid_cap, 5/6)` entries in a stack-resident `PllHopCache` (delta-writes only changed bytes; call `clear_pll_cache()` if chip temperature drifts significantly over long runs). `retune_sdm_fine_hz` trims `±2 MHz` in `< 25 us` without VCO re-scan.

### 2.6 `~1 us` RX↔TX Switching (`hold_transmitter`) & PIE/AES
- **Fast front-end mux (`rf_pll.rs`):** Toggles `FRONT` (`0x6000_6000`, `ON = 1 << 1`, copying `FRONT[25:18]` to `FRONT[17:10]`), calls `g_phyFuns[188 / 4]()`, and clears the tone-gen DAC mux bit (`0x6000_6040[18]`) on TX to prevent CW bleed. Returning to RX clears `MODE` (`0x6000_6110 & 0xF00`) and restores `GAIN`.
- **PIE SIMD & HW AES (`firmware/src/hal/pie/`):** `pie_kernels.S` (IRAM `.rwtext`) uses 128-bit `q0..q7` vectors + `loopnez` on 16-byte-aligned buffers (`3.6x–9.4x` speedup). `pie/aes.rs` implements `DspAccel::aes128_encrypt_block` (`HAS_HW_AES = true`), eliminating software AES tables from release ELFs.

### 2.7 Bare-Metal 802.11g/n MAC (`wifi_mac.rs`, `0x6003_3000` / `0x6003_42F8`)

Reverse-engineered from ESP32-S3 `libpp.a` (`hal_mac.o`, `hal_mac_tx.o`, `hal_coex.o`); runs with zero `libnet80211`/`libpp`/`esp-wifi` (using `esp_phy::enable_phy_with_wifi_rx()` + `RFChannelSel(chan, 0)` for analog calibration/tuning):

| Block / Register | Address | Details |
| :--- | :--- | :--- |
| **MAC clock wake & soft reset** | `0x6003_3D14`, `0x6003_3C00` | Set `0xD14` bit 1 and poll bit 0 (`<= 20 ms`); clear soft-reset bits `0xF0` in `0xC00` after loading RX ring |
| **RX DMA ring & DRAM prefix** | `0x6003_3088`, `0x6003_3C64`, `0x6003_3084` | `0xC64[31:20] = 0x3FC` sets upper 12-bit DRAM base (`0x3FC0_0000`). 20 circular `DmaDesc` entries (`48 B` `wifi_pkt_rx_ctrl_t` + MPDU + HW CRC-32); strobe `0x084` bit 0 to reload |
| **TX Slot 0 PLCP / HT-SIG** | `0x6003_3D08` (`PLCP0`), `0x6003_42F8..4318`, `0x6003_3D04` | `PLCP1` (`0x42F8`) rate/len, `PLCP1_EXT` (`0x42FC`) SGI + PTI nibbles, `HT_SIG` (`0x4300`, `0x07 << 24`), `PLCP0` (`0x3D08`, `desc_addr & 0xFFFFF \| (1<<21) \| ack_bit`, trigger `\|= 0xC000_0000`), `0x3D04` non-zero TX timeout `[11:0]` + EDCA/PTI |
| **TX completion & HW SIFS+ACK** | `0x6003_3CB0`/`CAC`, `0x6003_3CA8`/`CA4`, `0x6003_4320` (`PMD`) | Unicast (`PLCP0` bit 24) runs hardware SIFS+ACK; `0xCB0` bit 0 + `PMD[15:12] == 0` confirms ACK (`Ofdm6M .. HtMcs7 65 Mbps`) |
| **Coex PTI arbiter** | `0x6003_5084..0x6003_5094` | Enable Wi-Fi PTI defaults so hardware TX slot 0 is never gated by the BT/Wi-Fi arbiter |

### 2.8 Bare-Metal RW-BLE Link Layer (`rw_ble.rs`, `0x6003_1000`)

Built on MIT-licensed `esp-open-radio` silicon measurements plus LE 2M / Coded PHY fields reverse-engineered from `libbtdm_app.a` (`bt_rw_v9.o`, `r_lld_con_evt_start_cbk_eco`):

| Subsystem | Address / Offset | Details |
| :--- | :--- | :--- |
| **Exchange Memory (`EM_MEM`)** | `56 × 1,024 B` DRAM (`EMVALID0/1` `0x2C4`/`0x2C8`) | 1024-byte-aligned DRAM backing ET, 40-channel map, `CS0/CS1`, RX/TX descriptor rings (`16` TX slots: `14` data + `1` reserved LL-control + `1` sentinel) |
| **PHY selection (`CS + 0x04`)** | `0x1100` (1M), `0x1105` (2M), `0x110B` (`S=2`), `0x110A` (`S=8`) | Paired with `RADIOPWRUPDN0..3` (`0x6003_1080..8C = 0x0064_0064`) and `RADIOTXRXTIM1` (`0x6003_1094 = 0x0002_0202`) |
| **Coded PHY ECO register** | `0x6003_132C + 4 * link_id` | Bits `[3:0] = 0xE` + `bit 29 = 1` on `LE Coded S=2`/`S=8`, cleared on `1M`/`2M` (`r_lld_con_evt_start_cbk_eco`) |
| **Hopping & control instants** | CSA #2 (`crates/sdr-ble/src/csa.rs`) | Full 37-channel default + dynamic AFH (`LL_CHANNEL_MAP_IND`) and runtime `LL_PHY_UPDATE_IND` with queue-depth-derived instants and passed-instant RX rejection |

### 2.9 Native Full-Speed USB-OTG DWC2 (`usb_otg.rs`, `usb_ncm.rs`)

- **Core 1 IRQ isolation:** Both `UsbOtgSerial` (CDC-ACM) and `UsbNcmDevice` (driverless CDC-NCM 1.0) bind the DWC2 `USB_FS` (`GPIO19` D-, `GPIO20` D+) interrupt exclusively on Core 1 so Core 0's radio/MAC loop sees zero Flash/IRQ stalls.
- **Continuous `EP2 IN` DFIFO streaming (`usb_ncm.rs`):** Streams full `NTB-16` frames (`<= 2,048 B`) through `DIEPTSIZ(2)` / `DIEPCTL(2)` / `DFIFO(2)` (`+0x0900`/`+0x1000` offsets) under `xtensa_lx::interrupt::free` without per-128 B `EPENA` stalls, while using hardware `EP2 OUT` NAK backpressure when Core 1's RX NTB is still draining.

---

## 3. Classic ESP32 (`ESP32-D0WD`, RX-Only, `firmware/src/hal/esp32.rs`)

| Resource | Address / Range | Notes |
| :--- | :--- | :--- |
| **MAC dump aperture** | `0x3FFE_8000..0x3FFF_7FFF` | Single 64 KiB buffer (`16,384` w total, max safe snapshot `16,380` w; `16,320` w = `1.020 ms` @ `16 MS/s`); `_bss_end < 0x3FFE_8000` |
| **Baseband dump** | `DUMP_CTRL 0x6003_3D90`, `DUMP_BYTES 0x6003_3DC4` | Shifted `+0x34` vs ESP32-S3 (`RUN 1<<31`, `TRIG 1<<19`, `DONE 1<<18`, `RATE_16M 1<<16`) |
| **RX gain & ADC** | `RX_GAIN 0x3FF5_C02C`, `ADC_CTRL 0x3FF4_60A0` | Non-inverted `0..72` (`68–70` peak sensitivity, `72` clips); `0x300` forces RX ADC on |
| **AHB wait-state trap** | `DPORT_IRAM_DRAM_AHB_SEL 0x3FF0_00A8` | Bits `6:5 = 0b11` route SRAM to dump engine; `trigger_dump_16m_iram()` restores immediately on `DONE` to avoid CPU wait states |
| **Alternate LO band** | `RX_LO` `block 0x65`, `host 4`, `reg 0`, `bit 4` | Covers `1,842–2,520 MHz` (verified on EU DECT & 2.4 GHz ISM) |

*Why RX-only:* Although `DAC_TRIG` (`0x6003_3D98`) and `libphy` debug helpers exist on classic ESP32, SRAM DAC TX has not been verified over-the-air with a second receiver in this repository, so `RadioCaps::has_tx = false`.

---

## 4. Protocol Framing Notes

- **Nordic ESB (`crates/sdr-esb`):** `1 Mbps` unwhitened 2-GFSK (`±160–325 kHz`). Layout: 8-bit preamble (`0xAA`/`0x55`) + 3–5 B address + 9-bit PCF (`6b len`, `2b PID`, `1b NO_ACK`) + `0..32 B` payload + CRC-16-CCITT (`0x1021`, `init 0xFFFF`). Includes 8-byte `Mx3HidReport` decoder.
- **ETSI EU DECT (`crates/sdr-dect`, RX-only):** 10 carriers `1,897.344 - c * 1.728 MHz` (`c = 0..9`), `1.152 Mbps` GFSK (`BT = 0.5`, `±288 kHz`). `4x` boxcar decimation (`16 -> 4 MS/s`) before FM differentiation gains `~6 dB` SNR over `8 MS/s` on weak indoor signals.

---

## 5. Upstream Research Citations

- `HeroesLament/newmodem` (MIT / Apache-2.0)
- `ESPARGOS/esp-sdr` (GPL-3.0)
- `h0m3us3r/eSpDR` (0BSD)
- `jochenhammes/esp32-sdr-trx` (0BSD)
- `jonathanmuller/NoModem` (AGPL-3.0 — public register documentation referenced; zero AGPL source code reused)
- `ESP-DECT/esp-dect` (classic ESP32 DECT RX findings)
- `simantic-dev/esp-open-radio` (MIT, Copyright © 2026 The esp-open-radio contributors — ESP32-S3 RivieraWaves RW-BLE `0x6003_1000` register map, Exchange Memory paging, and event-sequencer silicon measurements)
- `Keven-Crick/esp32-space-observatory` (GPL-3.0 — inspiration for `nop.n` sled alignment and cached-register PLL hopping)
