# Hardware Guardrail ASIC V2.0 — Complete Master Package

IEEE 1364-2005 (Verilog-2005) RTL & Self-Checking Testbench SDK.

## Locked V2.0 Silicon & SDK Specification

- **Process & Package:** 40nm LP CMOS + SRAM (no eNVM, no MIPI D-PHY), 1.5×1.5 mm (2.25 mm²), QFN-48
- **Topology:** 32 colonies max × 7 cells (`LE`, `SR`, `SC`, `HM`, `PF`, `BG`, `EN`) = 224 cells
- **Hot State:** 16-bit hot state/cell (448B total flip-flops)
- **Memory & Redundancy:** 3× TMR 8KB ROM, SECDED (22,16) ECC SRAM
- **Clocking:** Single 200MHz (5.0ns) clock + per-colony ICG clock gating
- **Interconnect & Bus:** 8×4 Bit-Serial 2D Mesh, 4-wire Pheromone Bus (`N0`..`N3`) + direct 0-cycle SR & Hardware Kill
- **Control & Math:** `>> 1` digital decay, Q8.8 fixed-point FEP
- **Black-Box & Telemetry:** 64-round SHA-256 + full 64-bit CRC32 (`crc32_word64_step`) + 256-entry ring DMA to external QSPI FRAM
- **Interfaces & Safety:** SPI Slave (full readback: Drift/Kill/Colony), Digital PWM/DShot, CAN-FD, I3C TDM scanner, and Watchdog/BIST

## 12-Module RTL Manifest (2,320 Lines Total)

| Filename (`SDK/rtl/`) | Architectural Role | Lines |
|---|---|---:|
| `01_guardrail_params.vh` | Global Parameters, 32-State Von Neumann Codes, 7-Cell IDs, Q8.8 Thresholds | 107 |
| `02_clock_gate_tmr_ecc.v` | ICG Clock Gating, 3× TMR Parameter ROM Voter, Hamming (22,16) SECDED ECC | 232 |
| `03_cell_fep.v` | Single FEP/Von Neumann Cell (16-bit Hot State, `>> 1` Decay, 0-Cycle SR Bypass) | 146 |
| `04_colony_unit.v` | 7-Cell Colony Unit (`LE`, `SR`, `SC`, `HM`, `PF`, `BG`, `EN`) + 4-Wire Pheromone Bus | 173 |
| `05_colony_array_32.v` | 32-Colony Array (224 Cells), 8×4 Bit-Serial 2D Mesh, 32-bit Dirty-Bitmap | 138 |
| `06_sha256_blackbox.v` | 64-Round SHA-256 + Full 64-Bit CRC32 (`crc32_word64_step`) + 256-Entry Ring DMA | 305 |
| `07_io_spi_pwm_qspi.v` | SPI Slave (Full Readback: Drift/Kill/Colony), Digital PWM/DShot, QSPI FRAM Master | 293 |
| `08_canfd_framer.v` | Deterministic CAN-FD TX/RX Alert Controller with Hardware CRC-17 | 168 |
| `11_i3c_sensor_scanner.v` | Autonomous 32-Channel I3C/SPI Sensor TDM Scanner with Odd-Parity Check | 181 |
| `12_watchdog_bist.v` | Independent Hardware Watchdog Timer & Power-On Boot BIST | 95 |
| `09_guardrail_v2_top.v` | Top-Level SoC Integration (40nm LP CMOS, QFN-48, 200MHz Single Clock) | 283 |
| `10_tb_guardrail_v2.v` | Self-Checking Verilog-2005 Testbench (0ms–600ms Drift/Shock/Decay/Kill + VCD) | 199 |
| **Total Verified RTL + TB** | **Complete IEEE 1364 Verilog-2005 Codebase (Patched)** | **2,320** |

## Simulation

Run from inside the `SDK/` directory in Windows PowerShell:

```powershell
.\run_sim.ps1
```
