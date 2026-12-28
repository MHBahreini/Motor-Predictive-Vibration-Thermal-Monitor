# Security & Release Notes

## Security Checklist
- Replace real Wi-Fi credentials and local server IP with placeholders (`secrets.h.example`) before committing.
- Never commit `secrets.h` or field logs containing private network information.

## Release: v4.2-NTC
- **MCU:** ESP32-S3-N16R8 (OPI PSRAM, 240 MHz)
- **Features:** 200 Hz BMI160 sampling, Edge Impulse `<MOTOR4_inferencing.h>` inference, non-blocking NTC 10k temperature monitoring, SH1106 OLED forecast view, and 7-column TCP CSV event logging.
- **Serial Commands:** `B` (Lock baseline), `Z` (Clear baseline), `R` (Start rec), `S` (Stop rec), `IP`, `V`.
