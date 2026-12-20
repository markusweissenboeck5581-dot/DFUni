# DFUni — Universal Modern Delta-Sigma DAC Controller (RP2350 / Pico 2)

Standalone controller and **full `DSPMax`/`DFMax` dual-core oversampling audio engine** for **modern high-performance Delta-Sigma DACs (`|THD+N| >= 100 dB`)** with isolated hardware **`I2C1` (`GP10/11`)** and **`SPI1` (`GP26/27 + CS_L GP22 / CS_R GP7`)** control buses. Companion project to **`DFMax`** (heritage Multibit & R-2R digital filter); original `DSPMax` remains untouched.

See [`docs/DFUNI_SPEC.md`](docs/DFUNI_SPEC.md) and [`GPIO_PINOUT.md`](GPIO_PINOUT.md) for architecture and wiring.

## Project Family

| Repository | Scope |
|---|---|
| [DSP_max](https://github.com/markusweissenboeck5581-dot/DSP_max) | Original baseline (kept intact) |
| [DFMax](https://github.com/markusweissenboeck5581-dot/DFMax) | Heritage Multibit & R-2R Digital Filter |
| **[DFUni](https://github.com/markusweissenboeck5581-dot/DFUni)** | Modern Delta-Sigma DAC Controller + DSPMax Engine *(this repository)* |

## Features (DSPMax Parity + 55 Serial-Controlled I²C/SPI Delta-Sigma DACs)
- **RP2350 Clock & Power:** `381 MHz` (`1524 MHz VCO / 4`), `1.25 V` VREG, QSPI Flash `÷5 = 76.2 MHz`, watchdog-safe fallback `307.2 MHz @ 1.20 V`.
- **Dual-Core 3-Stage Fixed-Point FIR Engine:** Core 0 = Left, Core 1 = Right (100% RAM-resident), Q3.29 / Q2.30 / 64-bit accumulators, all **7 audiophile FIR profiles** (`Sharp 255T`, `Slow 63T`, `Apodizing 127T`, `MinPh Sharp 96T`, `MinPh Slow 48T`, `Low Disp 64T`, `Super Slow 8T`), legal `1×/2×/4×/8×` OSR per target DAC `max_fs_hz`.
- **Live 1-Wire Serial Audio Bridge:** `PIO0 SM0` I²S-Slave RX (`GP1/2/3`) → 32 KB de-jittering SRAM ring (default `64` frames, selectable `64..2048`), `PIO1 SM0` 64-BCK `I2S / LJ / RJ` TX strictly isolated on `GP6/14/15` (`MCLK` on `GP13`), `PIO2 SM1` hardware Auto-Fs (`44.1..192 kHz`), `Soft-VCXO` (`ASYNC` default / `SYNC`), and optional Dual-TCXO (`22.5792 / 24.5760 MHz`).
- **55-DAC Serial-Control Catalog & 7 Vendor Drivers (I²C/SPI only; HW-strapped DACs excluded):** `Cirrus/Crystal`, `AKM`, `ESS Sabre`, `TI/Burr-Brown` (`PCM1730/1738`, `PCM1791/1791A/1792/1792A/1795/1796`, and `PCM5121/5122/5141/5142/5242/5252` with **I2C-preferred & automatic SPI-like fallback**), `Analog Dev` (incl. datasheet-verified **`AD1955`** 16-bit SPI), `Wolfson`, `ROHM`. All non-volume controls exposed for `PCM179x` & `AD1955` (chip volume excluded; 64-bit DSP handles volume).
- **Volume, Dither & Noise Shaper:** Switchable **DAC Hardware Volume (`I2C1`/`SPI1`)** or **DSP 64-bit Q0.31 Volume** (`Perc/Log/Lin` curves, `12/25/50 ms` ramp, `-20 dB` Studio Dim, `-4 dB` ISO headroom during OSR), `ADC2` 10 kΩ Volume Pot (`GP28`, adaptive 2nd-order LPF + 3-point calibration), TPDF Dither, and 0/1st/2nd-order Q32.32 Noise Shaper.
- **Integrated 64-bit Signal Generator:** `sine`, `sweep`, `white`, `impulse`, `square`, `imd` (CCIF 19+20k), and `jtest` with 13 presets.
- **Trouble-Free Setup & Diagnostics:** CRC32 Flash config store (`save` / `factory` + 3 s boot-button reset), 32-entry SRAM Event Log Viewer (`!` alert flag), POST (`OLED`, `Pot`, `DAC Probe`), Mute Relay supervisor (`GP12`, 300 ms delay), RT-01 `perf` diagnostics, CPU-load LED heartbeat (`GP25`), and full **`Source → Target (DAC) → DSP & Audio → System`** SSD1309 OLED GUI + synchronized `115200 8N1` USART CLI.

## Validation
- Host UBSan tests: `wsl.exe -d Ubuntu -- bash tests/run_all_tests.sh`
- RP2350 Release build: `cmake --build build --config Release` (`381 MHz`, `1.25 V`, Flash `÷5`, `pico2`)
