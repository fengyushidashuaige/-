# NanoPilot H7 — Complete Netlist

## Power Nets

```
NET: VBAT
  J1:1 (VBAT_IN) → Q1:S (SI2301 PMOS)
  Q1:D → D1:K (SMAJ33A TVS, to GND), U1:VIN (TPS5450)
  R17:1 (100K) → PA0 (V_SENSE ADC)
  R17:2 → R18:1 (10K) → GND
  R17:2 → PA0

NET: +5V
  U1:VOUT (TPS5450) → L1:1 (22uH)
  L1:2 → C2:1 (22uF, to GND), D2:K (SS34, to GND)
  L1:2 → U2:VIN (AMS1117), U3:VIN (TPS7A20)
  L1:2 → J4:1, J5:1, J6:1, J7:1, J8:1 (connector power)
  D3:K (MBR0520 from USB_VBUS) → L1:2

NET: +3V3_D (Digital 3.3V)
  U2:VOUT (AMS1117-3.3) → C4:1 (22uF, to GND)
  U2:VOUT → U4:VDD (MCU, all VDD pins)
  U2:VOUT → J2:VDD (SD Card), J3:VBUS (USB-C)
  U2:VOUT → U8:VDD (IST8310)
  U2:VOUT → J9:1 (RC IN 3.3V), J10:1 (SWD 3.3V)

NET: +3V3_A (Analog 3.3V, low-noise)
  U3:VOUT (TPS7A20) → C6:1 (2.2uF, to GND)
  U3:VOUT → U5:VDD (IMU1 ICM-42688)
  U3:VOUT → U6:VDD (IMU2 ICM-42688)
  U3:VOUT → U7:VDD (BMP390)

NET: USB_VBUS
  J3:VBUS (USB-C) → F1:1 (500mA PTC)
  F1:2 → D3:A (MBR0520)

NET: GND
  All ground pins connected to internal GND plane (L2)
```

---

## SPI Nets

```
NET: SPI1_SCK
  U4:PA5 → U5:SCK (IMU1)

NET: SPI1_MISO
  U4:PA6 → U5:SDO (IMU1)

NET: SPI1_MOSI
  U4:PA7 → U5:SDI (IMU1)

NET: SPI1_CS1 (IMU1_CS)
  U4:PE11 → U5:CS (IMU1)

NET: SPI1_INT1 (IMU1_INT1)
  U4:PE12 → U5:INT1 (IMU1)

NET: SPI1_INT2 (IMU1_INT2)
  U4:PE13 → U5:INT2 (IMU1)

NET: SPI4_SCK
  U4:PE2 → U6:SCK (IMU2)

NET: SPI4_MISO
  U4:PE5 → U6:SDO (IMU2)

NET: SPI4_MOSI
  U4:PE6 → U6:SDI (IMU2)

NET: SPI4_CS2 (IMU2_CS)
  U4:PE4 → U6:CS (IMU2)

NET: SPI4_INT1 (IMU2_INT1)
  U4:PD13 → U6:INT1 (IMU2)

NET: SPI4_INT2 (IMU2_INT2)
  U4:PG14 → U6:INT2 (IMU2)
```

---

## I2C Nets

```
NET: I2C1_SCL
  U4:PB6 → U7:SCL (BMP390), U8:SCL (IST8310)
  R2:1 (2.2K pull-up to +3V3_D)

NET: I2C1_SDA
  U4:PB7 → U7:SDA (BMP390), U8:SDA (IST8310)
  R3:1 (2.2K pull-up to +3V3_D)

NET: I2C3_SCL (External magnetometer on GPS connector)
  U4:PC0 → J4:4 (GPS+MAG SCL)

NET: I2C3_SDA
  U4:PC1 → J4:5 (GPS+MAG SDA)
```

---

## UART Nets

```
NET: UART7_TX (GPS)
  U4:PE8 → J4:2 (GPS RX)

NET: UART7_RX
  U4:PE7 → J4:3 (GPS TX)

NET: UART4_TX (Telem1)
  U4:PD1 → J5:2

NET: UART4_RX
  U4:PD0 → J5:3

NET: UART8_TX (Telem2)
  U4:PE1 → J6:2

NET: UART8_RX
  U4:PE0 → J6:3

NET: USART2_TX (RC SBUS output)
  U4:PD5 → J9:2

NET: USART2_RX (RC SBUS input)
  U4:PD6 → J9:2 (shared)
```

---

## SDIO Nets

```
NET: SDIO_D0
  U4:PC8 → J2:D0 (TF-01A DAT0)
  R4:1 (47K pull-up to +3V3_D)

NET: SDIO_D1
  U4:PC9 → J2:D1 (DAT1)
  R5:1 (47K pull-up)

NET: SDIO_D2
  U4:PC10 → J2:D2 (DAT2)
  R6:1 (47K pull-up)

NET: SDIO_D3
  U4:PC11 → J2:D3 (DAT3)
  R7:1 (47K pull-up)

NET: SDIO_CK
  U4:PC12 → J2:CLK

NET: SDIO_CMD
  U4:PD2 → J2:CMD
  R8:1 (47K pull-up to +3V3_D)

NET: SD_CD (Card Detect)
  U4:PB14 → J2:CD_SW (active low, to GND when card inserted)

NET: SD_VDD
  +3V3_D → J2:VDD, C29:1 (100nF to GND)
```

---

## USB Nets

```
NET: USB_DM
  U4:PA11 → D4:IO1 (USBLC6-2 channel 1) → J3:D-

NET: USB_DP
  U4:PA12 → D4:IO2 (USBLC6-2 channel 2) → J3:D+

NET: USB_ID
  U4:PA10 → GND (device mode)

NET: USB_CC1
  J3:CC1 → R9:1 (5.1K to GND)

NET: USB_CC2
  J3:CC2 → R10:1 (5.1K to GND)

NET: USB_VBUS_DET
  U4:PA9 → J3:VBUS (voltage divider or GPIO)
```

---

## PWM Output Nets

```
NET: PWM_M1
  U4:PE15 (TIM1_BKIN) → J7:2

NET: PWM_M2
  U4:PE9 (TIM1_CH1) → J7:3

NET: PWM_M3
  U4:PE10 (TIM1_CH2N) → J7:4

NET: PWM_M4
  U4:PE14 (TIM1_CH4) → J7:5

NET: PWM_M5
  U4:PB0 (TIM3_CH3) → J7:6

NET: PWM_M6
  U4:PB1 (TIM3_CH4) → J7:7

NET: PWM_M7
  U4:PD12 (TIM4_CH1) → J7:8

NET: PWM_M8
  U4:PD14 (TIM4_CH3) → J8:3 (CAN connector, or dedicated output)
```

---

## CAN Bus Nets

```
NET: FDCAN1_TX
  U4:PG13 → CAN transceiver (external) → J8:2

NET: FDCAN1_RX
  U4:PG2 → CAN transceiver (external) → J8:3

Note: CAN transceiver (e.g., SN65HVD230) may be placed on-board or on external breakout.
If on-board, add U10 (SN65HVD230DR, SOIC-8, C12054) between MCU and J8.
```

---

## ADC Nets

```
NET: V_SENSE
  J12:1 → R17:1 (100K)
  R17:2 → R18:1 (10K to GND)
  R17:2 → C30:1 (100nF to GND, low-pass filter)
  R17:2 → U4:PA0 (ADC1_IN0)

NET: I_SENSE
  J12:2 → U9:IN+ (INA180A2)
  U9:OUT → U4:PC2 (ADC1_IN2)

NET: RSSI
  J12:3 → U4:PC3 (ADC1_IN3)
```

---

## Auxiliary Nets

```
NET: LED_PWR (Green)
  U4:PG6 → R11:1 (330R) → D5:A (Green LED to GND)

NET: LED_ACT (Blue)
  U4:PC6 → R12:1 (330R) → D6:A (Blue LED to GND)

NET: LED_ERR (Red)
  U4:PC4 → R13:1 (330R) → D7:A (Red LED to GND)

NET: LED_SAFETY
  U4:PD11 → R14:1 (330R) → D9:A (Yellow LED to GND)

NET: BUZZER
  U4:PC7 (PWM) → R15:1 (1K) → Q2:G (2N7002 NMOS)
  Q2:D → J11:2 (BUZZ-)
  J11:1 → +5V (BUZZ+)
  D8:1 (1N4148, cathode) → J11:1
  D8:2 (anode) → J11:2

NET: SAFETY_SW
  SW2:1 → U4:PG3
  SW2:2 → GND
  R16:1 (10K pull-up) → U4:PG3
  R16:2 → +3V3_D

NET: RESET
  SW1:1 → U4:NRST
  SW1:2 → GND
  R1:1 (10K pull-up) → +3V3_D
  R1:2 → U4:NRST
  C19:1 (100nF) → U4:NRST
  C19:2 → GND

NET: SWDIO
  U4:PA13 → J10:2

NET: SWCLK
  U4:PA14 → J10:3

NET: HSE_OSC_IN
  U4:PH0 → X1:1 (24MHz) → C7:1 (22pF to GND)

NET: HSE_OSC_OUT
  U4:PH1 → X1:3 (24MHz) → C8:1 (22pF to GND)

NET: BOOT0
  R_BOOT0:1 (10K) → U4:BOOT0
  R_BOOT0:2 → GND

NET: PDR_ON
  U4:PDR_ON → +3V3_D

NET: VBAT (RTC)
  U4:VBAT → C_VBAT:1 (100nF to GND) → +3V3_D (via diode)
```

---

## Decoupling Assignment per MCU VDD Pin

```
U4:VDD_1  (Pin 11)  → C9 (100nF 0402) → GND
U4:VDD_2  (Pin 21)  → C10 (100nF 0402) → GND
U4:VDD_3  (Pin 32)  → C11 (100nF 0402) → GND
U4:VDD_4  (Pin 50)  → C12 (100nF 0402) → GND
U4:VDD_5  (Pin 62)  → C13 (100nF 0402) → GND
U4:VDD_6  (Pin 75)  → C14 (100nF 0402) → GND
U4:VDD_7  (Pin 92)  → C15 (100nF 0402) → GND
U4:VDD_8  (Pin 100) → C16 (100nF 0402) → GND
U4:VDDA   (Pin 13)  → C31 (100nF 0402) → GND_A
U4:VDD33USB (Pin 71) → C32 (100nF 0402) → GND
U4:VCAP1  (Pin 31)  → C17 (2.2uF 0402) → GND
U4:VCAP2  (Pin 48)  → C18 (2.2uF 0402) → GND
U4:VREF+  (Pin 20)  → +3V3_A
U4:VSSA   (Pin 19)  → GND_A
```

---

## Connector Pinout Summary

### J4: GPS+MAG (GH1.25-6P)
| 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|
| +5V | UART7_TX | UART7_RX | I2C3_SCL | I2C3_SDA | GND |

### J5: Telem1 (GH1.25-4P)
| 1 | 2 | 3 | 4 |
|---|---|---|---|
| +5V | UART4_TX | UART4_RX | GND |

### J6: Telem2 (GH1.25-4P)
| 1 | 2 | 3 | 4 |
|---|---|---|---|
| +5V | UART8_TX | UART8_RX | GND |

### J7: PWM OUT (GH1.25-8P)
| 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|
| GND | M1 | M2 | M3 | M4 | M5 | M6 | M7 |

### J8: CAN (GH1.25-4P)
| 1 | 2 | 3 | 4 |
|---|---|---|---|
| +5V | CAN_H | CAN_L | GND |

### J9: RC IN (GH1.25-4P)
| 1 | 2 | 3 | 4 |
|---|---|---|---|
| +3.3V | SBUS_RX | PPM_IN | GND |

### J10: SWD (GH1.25-4P)
| 1 | 2 | 3 | 4 |
|---|---|---|---|
| +3V3_D | SWDIO | SWCLK | GND |

### J11: Buzzer (GH1.25-2P)
| 1 | 2 |
|---|---|
| +5V (BUZZ+) | BUZZ- (MOSFET drain) |

### J12: ADC IN (GH1.25-4P)
| 1 | 2 | 3 | 4 |
|---|---|---|---|
| V_SENSE | I_SENSE | RSSI | GND |
