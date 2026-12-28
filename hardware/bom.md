# Bill of Materials (BOM) — v4.2-NTC

| # | Item | Spec / Value | Qty | Interface / Pin | Notes |
| :- | :--- | :--- | :-: | :--- | :--- |
| 1 | MCU Module | ESP32-S3-N16R8 (OPI PSRAM, 240 MHz) | 1 | Onboard RGB `GPIO48` | Dual-core FreeRTOS; PSRAM ring buffer |
| 2 | IMU Sensor | BMI160 6-axis | 1 | SPI `SCK=4, MOSI=7, MISO=12, CS=10` | 400 kHz, OSR4, ±8g / ±250 dps |
| 3 | OLED Display | 1.3" SH1106 128x64 | 1 | I2C `SDA=5, SCL=6` (`0x3C`) | Health/forecast & temp view |
| 4 | Thermistor | NTC 10k (Beta 3950) | 1 | ADC1 `GPIO8` | High side to `3.3V` |
| 5 | Resistor | 10kΩ (1% preferred) | 1 | `GPIO8` to `GND` | Voltage divider for NTC |
| 6 | Capacitor | 100nF ceramic | 1 | Across ADC / `GPIO8` | Noise decoupling |
| 7 | Power Supply | Isolated 5V / 3.3V source | 1 | System rails | Avoid noisy USB/shared rails in field |
| 8 | Mechanical / Mount | Vibration bracket & wiring | 1 set | Motor housing | Secure BMI160 & thermistor contact |
