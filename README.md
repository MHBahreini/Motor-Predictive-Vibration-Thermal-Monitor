# Motor Predictive Vibration & Thermal Monitor

Predictive motor vibration monitoring and Wi-Fi event logging firmware (`v4.2-NTC`) for **ESP32-S3-N16R8** (OPI PSRAM, 240 MHz). It combines 200 Hz 6-axis BMI160 sampling with an Edge Impulse model (`<MOTOR4_inferencing.h>`), non-blocking 10k NTC temperature sensing, a 1.3" SH1106 OLED forecast view, RGB status LED feedback, and a 7-column TCP CSV event logger with NVS persistence.

## Repository Structure

```text
.
├── .gitignore
├── README.md
├── docs/
│   ├── security-and-release.md
│   └── images/
├── firmware/
│   └── motor4_esp32s3_n16r8/
│       ├── motor4_esp32s3_n16r8.ino
│       ├── secrets.h.example
│       ├── libraries.md
│       └── MOTOR4_inferencing.zip
└── hardware/
    ├── BOM.md
    └── wiring.md
```

## Key Features
- **Vibration & Inference:** 200 Hz BMI160 SPI sampling (`400 kHz`, `OSR4`, `±8g` / `±250 dps`) with 5-class unbalance estimation (`0g..20g`), median filtering, and trend/health forecasting.
- **Thermal Monitoring:** Non-blocking 10k NTC thermistor readout on `GPIO8` (`ADC1`) paired with OLED and Serial telemetry.
- **Local Display & Status:** 1.3" SH1106 128x64 I2C OLED (`0x3C`) forecast screen and onboard RGB LED (`GPIO48`).
- **Event Logger:** Pre/post-trigger ring buffer (PSRAM/SRAM) streaming 7-column CSV (`ax,ay,az,gx,gy,gz,tempC`) over TCP (`PORT 3333`) with NVS persistence.
- **Serial Control (`115200` baud, NL / CR+LF):** `B` (Lock baseline), `Z` (Clear baseline), `R` (Start rec), `S` (Stop rec), `IP`, and `V`.

## Hardware & Documentation
- Bill of Materials: [hardware/BOM.md](hardware/BOM.md)
- Wiring & Pinout: [hardware/wiring.md](hardware/wiring.md)
- Security & Release Notes: [docs/security-and-release.md](docs/security-and-release.md)
- Media (in progress): `docs/images/` (schematics, PCB renders, and field photos)

## Firmware Setup
1. Install `U8g2` in Arduino IDE and import the bundled Edge Impulse archive (`firmware/motor4_esp32s3_n16r8/MOTOR4_inferencing.zip`) via **Sketch -> Include Library -> Add .ZIP Library...** (see [firmware/motor4_esp32s3_n16r8/libraries.md](firmware/motor4_esp32s3_n16r8/libraries.md)).
2. Copy `firmware/motor4_esp32s3_n16r8/secrets.h.example` to `secrets.h` (or update the placeholders in the sketch) with your local Wi-Fi credentials and target PC IP before flashing; do not commit `secrets.h`.
3. Select **ESP32-S3-N16R8** with **OPI PSRAM** enabled and upload `firmware/motor4_esp32s3_n16r8/motor4_esp32s3_n16r8.ino`.
