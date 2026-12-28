# Motor4 Predictive Vibration & Thermal Monitor (ESP32-S3-N16R8)

Predictive motor vibration monitoring and Wi-Fi event logging firmware (`v4.2-NTC`) for **ESP32-S3-N16R8** (OPI PSRAM, 240 MHz). It combines 200 Hz 6-axis BMI160 sampling with an Edge Impulse model (`<MOTOR4_inferencing.h>`), non-blocking 10k NTC temperature sensing, a 1.3" SH1106 OLED forecast view, RGB status LED feedback, and a 7-column TCP CSV event logger with NVS persistence.

## Repository Structure

```text
.
├── README.md
├── docs/
│   └── images/
└── firmware/
    ├── .gitignore
    └── motor4_esp32s3_n16r8/
        └── motor4_esp32s3_n16r8.ino
```

## Hardware & Pinout

- **MCU:** ESP32-S3-N16R8 (OPI PSRAM, 240 MHz, RGB LED on `GPIO48`)
- **IMU (SPI, 400 kHz, OSR4, ±8g / ±250 dps):** BMI160 (`SCK=4`, `MOSI=7`, `MISO=12`, `CS=10`)
- **Temperature Sensor:** 10k NTC voltage divider on ADC1 `GPIO8` (`NTC -> 3.3V`, `10k -> GND`, `100nF` decoupling cap)
- **Display:** 1.3" SH1106 128x64 OLED on I2C (`SDA=5`, `SCL=6`, address `0x3C`)
- **Event Logger:** 7-column TCP CSV stream (`ax,ay,az,gx,gy,gz,tempC`) to PC receiver (`PORT 3333`) with NVS persistence (`motor_arc` namespace)

## Features & Logic

- **Inference & Health Forecasting:** 5-class mass/unbalance estimation (`0g..20g`), median filtering, EMA smoothing, slope/trend tracking, health index (`HI`), and stage classification (`OPTIMAL`, `EARLY WEAR`, `DEGRADING`, `CRITICAL`).
- **SPI Glitch Rejection:** Pre-model step and range filtering plus periodic `CHIP_ID` monitoring.
- **Pre/Post-Event Ring Buffer:** Uses PSRAM (45s pre-trigger) with SRAM fallback (10s pre-trigger) and automatic/manual capture triggers (`WARN`, `ACT_HI`, `ACT_LO`, `MAN`).
- **Dual-Core FreeRTOS Tasks:** Core 1 runs 200 Hz sampling and Edge Impulse inference; Core 0 handles OLED rendering (`displayTask`) and Wi-Fi/TCP/Serial logging (`loggerTask`).

## Serial Commands

Send commands at **115200 baud** with **Newline (`\n`)** or **CR+LF**:

- `B` — Lock baseline from steady run history
- `Z` — Clear saved baseline in NVS
- `R` — Start manual event recording (`MAN`)
- `S` / `STOP` — Stop active recording and send `END` footer
- `IP` / `IP <a.b.c.d>` — Print or update target PC IP (persisted in NVS)
- `V` / `INFO` — Print firmware banner and hardware summary

## Setup & Security Notes

1. Install the required Edge Impulse library (`<MOTOR4_inferencing.h>`), `U8g2`, and ESP32 Arduino core with OPI PSRAM enabled.
2. Replace `Config::WIFI_SSID`, `Config::WIFI_PASS`, and (if needed) `Config::PC_IP` placeholders before flashing; avoid committing real credentials.
3. Place hardware photos, wiring diagrams, and plots inside `docs/images/` and reference them from this file.
