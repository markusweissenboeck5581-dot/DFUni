# DFUni — Universal Modern Delta-Sigma DAC Controller (RP2350 / Pico 2)

Standalone controller scaffold for **modern high-performance Delta-Sigma DACs (`|THD+N| >= 100 dB`)** with isolated hardware **`I2C1` (`GP10/11`)** and **`SPI1` (`GP26/27 + CS_L GP22 / CS_R GP7`)** control buses. Companion project to **`DFMax`** (heritage Multibit & R-2R digital filter); original `DSPMax` remains untouched.

See [`docs/DFUNI_SPEC.md`](docs/DFUNI_SPEC.md) and [`GPIO_PINOUT.md`](GPIO_PINOUT.md) for architecture and wiring.

## Project Family

| Repository | Scope |
|---|---|
| [DSP_max](https://github.com/markusweissenboeck5581-dot/DSP_max) | Original baseline (kept intact) |
| [DFMax](https://github.com/markusweissenboeck5581-dot/DFMax) | Heritage Multibit & R-2R Digital Filter |
| **[DFUni](https://github.com/markusweissenboeck5581-dot/DFUni)** | Modern Delta-Sigma DAC Controller (`|THD+N| >= 100 dB`, `I2C1`/`SPI1`) *(this repository)* |

## Status
- Bootable RP2350 scaffold (`381 MHz` / `1.25 V` / Flash `÷5`, fallback `307.2 MHz @ 1.20 V`).
- 56-chip catalog across 8 vendor groups (`Cirrus/Crystal`, `AKM`, `ESS Sabre`, `TI/Burr-Brown`, `Analog Dev`, `Wolfson`, `ROHM`, `NPC`) with strict `dfuni_enforce_spec()` validation.
- Working `I2C1` + `SPI1` hardware bus drivers, OLED/Encoder browser, and UART CLI (`help`, `status`, `list`, `target`, `ctrl`, `mode`, `scan`, `pinout`).
- Per-chip register drivers and streaming audio bridge PIOs are planned next phases.

## Validation
- Host UBSan tests: `wsl.exe -d Ubuntu -- bash tests/run_all_tests.sh` (**1 / 1 PASS**, UBSan clean).
- RP2350 Release build: `cmake --build build --config Release` (`381 MHz`, `1.25 V`, Flash `÷5`, `pico2`).
