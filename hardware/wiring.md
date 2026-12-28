# Wiring & Pinout (v4.2-NTC)

| Subsystem | Signal / Pin | Notes |
| :--- | :--- | :--- |
| **BMI160 (SPI)** | `SCK=4`, `MOSI=7`, `MISO=12`, `CS=10` | 400 kHz, OSR4, ±8g / ±250 dps |
| **SH1106 OLED (I2C)** | `SDA=5`, `SCL=6` | Address `0x3C`, 128x64 |
| **NTC 10k** | `GPIO8` (ADC1) | NTC to `3.3V`, `10kΩ` to `GND`, `100nF` decoupling cap |
| **Status LED** | `GPIO48` | Onboard RGB / NeoPixel |
