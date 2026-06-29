# NanoPilot H7 — Flight Controller

ARM Cortex-M7 480MHz dual-redundant-IMU flight controller designed for ArduPilot / PX4.

## Specifications

| Parameter | Value |
|-----------|-------|
| MCU | STM32H743VIH6, M7 480MHz, 2MB Flash / 1MB SRAM |
| IMU | 2× ICM-42688-P (TDK), 90° orthogonally placed |
| Barometer | BMP390 (Bosch), ±0.03 hPa |
| Magnetometer | IST8310 (iSentek) onboard |
| PWM Outputs | 8× (DShot / OneShot / PWM) |
| UARTs | GPS (UART7) + Telem1 (UART4) + Telem2 (UART8) + RC (UART2) |
| CAN | FDCAN1 |
| I2C | 2× (1 internal sensors, 1 external GPS mag) |
| ADC | V_SENSE (1:10), I_SENSE, RSSI |
| Storage | microSD (SDIO 4-bit) |
| USB | USB-C (OTG_FS) |
| Input Voltage | 2-6S LiPo (7-28V) |
| BEC | 5.3V @ 5A (TPS5450) |
| Dimensions | 30.5 × 30.5 mm, M3×4 holes |
| Layers | 4 (Signal-GND-PWR-Signal) |
| Firmware | ArduPilot / PX4 |
| Weight | ~8g (estimated, bare PCB + components) |

## Architecture

```
                        +-----------+
  VBAT 7-28V ──┬──────>| TPS5450   |──> +5V3 ──┬──> AMS1117-3.3 ──> +3.3V_D
               │       | Buck 5.3V |          │                        (MCU/SD/IO)
               │       +-----------+          ├──> TPS7A20-3.3 ──> +3.3V_A
               │                              │                    (IMU×2/Baro)
               │                              └──> +5V PWM Rail
               │
  USB 5V ──────┴──> (diode OR) ──────────────> USB power fallback
```

### Sensor Redundancy
- IMU1 & IMU2 placed **90° orthogonally** on PCB — provides yaw-rate redundancy that co-planar dual IMUs cannot
- Each IMU on independent SPI bus (SPI1 / SPI4)
- Analog 3.3V rail with dedicated ultra-low-noise LDO (TPS7A20, 7 μVrms)

## Pin Map

### SPI Buses
| Bus | Device | SCK | MISO | MOSI | CS | INT1 | INT2 |
|-----|--------|-----|------|------|----|------|------|
| SPI1 | IMU1 (ICM-42688 #1) | PA5 | PA6 | PA7 | PE11 | PE12 | PE13 |
| SPI4 | IMU2 (ICM-42688 #2) | PE2 | PE5 | PE6 | PE4 | PD13 | PG14 |

### I2C Buses
| Bus | Devices | SCL | SDA |
|-----|---------|-----|-----|
| I2C1 | BMP390 + IST8310 (internal) | PB6 | PB7 |
| I2C3 | External GPS magnetometer | PC0 | PC1 |

### UARTs
| Port | Function | TX | RX | CTS | RTS |
|------|----------|-----|-----|------|------|
| UART7 | GPS | PE8 | PE7 | — | — |
| UART4 | Telem1 | PD1 | PD0 | — | — |
| UART8 | Telem2 | PE1 | PE0 | — | — |
| USART2 | RC IN (SBUS/PPM) | PD5 | PD6 | — | — |

### PWM Outputs
| Channel | Pin | Timer | DMA |
|---------|-----|-------|-----|
| M1 | PE15 | TIM1_BKIN | — |
| M2 | PE9 | TIM1_CH1 | DMA2 |
| M3 | PE10 | TIM1_CH2N | DMA2 |
| M4 | PE14 | TIM1_CH4 | DMA2 |
| M5 | PB0 | TIM3_CH3 | DMA1 |
| M6 | PB1 | TIM3_CH4 | DMA1 |
| M7 | PD12 | TIM4_CH1 | DMA1 |
| M8 | PD14 | TIM4_CH3 | DMA1 |

### Other IO
| Function | Pin | Notes |
|----------|-----|-------|
| SDIO_D0..D3 | PC8, PC9, PC10, PC11 | 4-bit mode |
| SDIO_CK | PC12 | 50MHz clock |
| SDIO_CMD | PD2 | Command |
| SD_CD | PB14 | Card detect switch |
| USB_DM | PA11 | |
| USB_DP | PA12 | |
| VBUS_DET | PA9 | GPIO input |
| FDCAN1_TX | PG13 | CAN FD |
| FDCAN1_RX | PG2 | CAN FD |
| V_SENSE | PA0 | ADC1_IN0, 1:10 divider |
| I_SENSE | PC2 | ADC1_IN2 |
| RSSI | PC3 | ADC1_IN3 |
| SAFETY_BTN | PG3 | GPIO input, pull-up |
| BUZZER | PC7 | GPIO / TIM PWM |
| LED1 (PWR) | PG6 | Green, power indicator |
| LED2 (ACT) | PC6 | Blue, activity |
| LED3 (ERR) | PC4 | Red, error |
| SWCLK | PA14 | SWD |
| SWDIO | PA13 | SWD |
| OSCI | PH0 | 24MHz |
| OSCO | PH1 | 24MHz |
| NRST | NRST pin 95 | 10k pull-up + 100nF to GND |
| BOOT0 | BOOT0 pin 94 | 10k pull-down |

## Connector Pinouts

### CN1: GPS+MAG (GH1.25-6P)
| Pin | Signal |
|-----|--------|
| 1 | +5V |
| 2 | UART7_TX (PE8) |
| 3 | UART7_RX (PE7) |
| 4 | I2C3_SCL (PC0) |
| 5 | I2C3_SDA (PC1) |
| 6 | GND |

### CN2: Telem1 (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | +5V |
| 2 | UART4_TX (PD1) |
| 3 | UART4_RX (PD0) |
| 4 | GND |

### CN3: Telem2 (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | +5V |
| 2 | UART8_TX (PE1) |
| 3 | UART8_RX (PE0) |
| 4 | GND |

### CN4: PWM OUT (GH1.25-8P)
| Pin | Signal |
|-----|--------|
| 1 | GND |
| 2 | M1 (PE15) |
| 3 | M2 (PE9) |
| 4 | M3 (PE10) |
| 5 | M4 (PE14) |
| 6 | M5 (PB0) |
| 7 | M6 (PB1) |
| 8 | M7 (PD12) |

### CN5: AUX / M8+ (GH1.25-4P) — optional
| Pin | Signal |
|-----|--------|
| 1 | +5V |
| 2 | M8 (PD14) |
| 3 | GPIO/ADC |
| 4 | GND |

### CN6: RC IN (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | +3.3V |
| 2 | USART2_RX (PD6, SBUS) |
| 3 | PPM_IN (PB4, PPM) |
| 4 | GND |

### CN7: CAN (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | +5V |
| 2 | CAN_H |
| 3 | CAN_L |
| 4 | GND |

### CN8: ADC / RSSI (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | V_SENSE (PA0) |
| 2 | I_SENSE (PC2) |
| 3 | RSSI (PC3) |
| 4 | GND |

### CN9: SWD (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | +3.3V |
| 2 | SWDIO (PA13) |
| 3 | SWCLK (PA14) |
| 4 | GND |

### CN10: SAFETY + BUZZER (GH1.25-4P)
| Pin | Signal |
|-----|--------|
| 1 | SAFETY (PG3) |
| 2 | SAFETY_LED (PD11) |
| 3 | BUZZER (PC7) |
| 4 | GND |

## Power Architecture

```
VBAT (7-28V)
  │
  ├── [SI2301 P-MOS] ─ Anti-reverse
  ├── [SMAJ33A TVS] ── Transient suppression
  ├── [R-R divider 1:10] ─→ PA0 (V_SENSE)
  ├── [INA180 current sense] ─→ PC2 (I_SENSE)
  │
  ├── [TPS5450DDAR] ─ Buck 500kHz → +5.3V
  │     ├── [AMS1117-3.3] ─ LDO → +3.3V_D (MCU, SD, IO, Mag)
  │     ├── [TPS7A2033PDBVR] ─ Ultra-low-noise LDO → +3.3V_A (IMU×2, Baro)
  │     └── +5V PWM Rail
  │
  └── [USB VBUS 5V] ── [MBR0520 Schottky] ── OR-ing with +5.3V
                                                    │
                                            +5V to LDOs when USB only
```

**Safety features:**
- Anti-reverse PMOS (SI2301) — no damage if battery reversed
- TVS on VBAT input (SMAJ33A, 400W)
- Polyfuse on USB VBUS (500mA)
- Separate analog LDO ensures IMU noise floor independent of digital load
- 3.3V_A power-good monitoring via ADC

## PCB Layout Guidelines

### 4-Layer Stackup
```
L1: Signal + Components (Top)
L2: GND (continuous plane)
L3: Power (3.3V_D, 3.3V_A, 5V regions)
L4: Signal (Bottom)
```

### Critical Placement
1. **IMU1** (U3) — Center, flat (X-Y plane)
2. **IMU2** (U4) — 90° rotated relative to IMU1 (Y-Z sensitive axis), near board edge
3. **BMP390** (U5) — Away from MCU and LDO heat, with thermal isolation slot
4. **IST8310** (U6) — Far from high-current traces (PWM/CAN), no copper fill underneath
5. **MCU** (U1) — Center, decoupling caps under package on bottom layer
6. **Buck** (U7) — Near VBAT input, away from IMUs, with solid GND pour
7. **USB-C** — Board edge, ESD diodes right at connector

### Routing Rules
- USB D+/D-: 90Ω differential pair, length matched < 2mm
- SDIO: 50Ω impedance, length matched within 5mm
- SPI: < 50mm trace length, SCK isolated from other signals
- I2C: 2.2kΩ pull-ups at MCU end
- Analog traces: 10 mil minimum, no vias in IMU analog path
- Power: 20 mil for 3.3V, 40 mil for 5V rail, thermal relief on pads

## Directory Structure
```
fc_design/
├── README.md              ← This file
├── nanopilot_h7.kicad_sch ← Schematic (KiCad S-expression)
├── nanopilot_h7.kicad_pcb ← PCB layout (KiCad S-expression)
├── nanopilot_h7.kicad_pro ← Project file
├── BOM.csv                ← Bill of Materials
├── sym-lib-table          ← Symbol library table
├── fp-lib-table           ← Footprint library table
└── gerber/                ← Manufacturing outputs
    ├── nanopilot_h7-F_Cu.gtl
    ├── nanopilot_h7-GND_L2.g2l
    ├── nanopilot_h7-PWR_L3.g3l
    ├── nanopilot_h7-B_Cu.gbl
    ├── nanopilot_h7-F_Mask.gts
    ├── nanopilot_h7-B_Mask.gbs
    ├── nanopilot_h7-F_Silk.gto
    ├── nanopilot_h7-B_Silk.gbo
    ├── nanopilot_h7-Edge_Cuts.gm1
    ├── nanopilot_h7-NPTH-drl.drl
    ├── nanopilot_h7-PTH-drl.drl
    ├── nanopilot_h7-job.gbrjob
    └── nanopilot_h7-pos.csv  (Pick & Place)
```
