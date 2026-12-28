# Required Libraries & Model

- **Edge Impulse Model (`<MOTOR4_inferencing.h>`):** Export the Arduino library `.zip` from Edge Impulse and install via **Arduino IDE -> Sketch -> Include Library -> Add .ZIP Library...**[cite: 1].
- **U8g2:** Install `U8g2` from Arduino Library Manager (for SH1106 128x64 I2C OLED)[cite: 1].
- **ESP32 Arduino Core:** Use a version supporting **ESP32-S3-N16R8** with **OPI PSRAM** enabled[cite: 1].

> Note: The generated Edge Impulse library is intentionally excluded from Git to keep the repository lightweight and avoid build-artifact noise.
