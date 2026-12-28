# TileGuard — Raspberry Pi Wiring Brief (prototype v1)

Components used: Raspberry Pi (4/5, 40-pin header), 2× DRV8833 dual H-bridge boards, 4-wheel mecanum chassis, IMU, 2× laser ToF (VL53L1X, I2C — not in the parts tab, required for the scan step), colour TFT (SPI), serial bus servo + half-duplex adapter, addressable LED (WS2812) + level converter, camera, expansion power kit.

ESP32-S3 is NOT used in the base wiring. Only bring it in if the camera is an ESP32-native DVP module, you need extra ADC/PWM, or hard real-time control. Then connect it to the Pi over USB-serial and share GND.

## Pin map (BCM numbering; physical pin in brackets)

### I2C1 — GPIO2 SDA (pin 3), GPIO3 SCL (pin 5)
- IMU: 3V3, GND, SDA→GPIO2, SCL→GPIO3, AD0→GND (0x68)
- ToF front (VL53L1X): 3V3, GND, SDA/SCL shared, XSHUT→GPIO23 (pin 16), re-address to 0x30
- ToF rear (VL53L1X): 3V3, GND, SDA/SCL shared, XSHUT→GPIO24 (pin 18), stays 0x29
- Addressing sequence: hold both XSHUT low at boot → release front → set address 0x30 → release rear

### SPI0 — colour TFT
- SCLK GPIO11 (pin 23), MOSI GPIO10 (pin 19), CS GPIO8 (pin 24 / CE0)
- DC GPIO25 (pin 22), RST GPIO27 (pin 13), BL→3V3 (or GPIO17 via 100 Ω)
- MISO optional; 3V3 logic

### UART — serial bus servo
- GPIO14 TX (pin 8), GPIO15 RX (pin 10) → half-duplex adapter → servo bus (daisy-chain)
- Disable serial console/login shell in raspi-config first
- Servo power from 5–6 V BEC, common GND — never from the Pi 5 V pin

### Addressable LED
- GPIO18 (pin 12) → level converter LV1; HV1 → 330 Ω → LED DIN (HV ref = 5 V)
- LED VDD = 5 V, GND common, 470 µF cap

### Camera
- Pi CSI ribbon or USB port; no GPIO

### Motor drivers — 2× DRV8833 (dual H-bridge each)
DRV8833 #1
- AIN1 GPIO5 (pin 29), AIN2 GPIO6 (pin 31) → motor FL
- BIN1 GPIO13 (pin 33), BIN2 GPIO19 (pin 35) → motor FR

DRV8833 #2
- AIN1 GPIO16 (pin 36), AIN2 GPIO20 (pin 38) → motor RL
- BIN1 GPIO21 (pin 40), BIN2 GPIO26 (pin 37) → motor RR

Both boards: VCC→3V3, VM→battery+ (fused), nSLEEP→3V3, GND common, 100 µF across VM–GND. Motor leads go to OUT1/OUT2 and OUT3/OUT4.

## Power tree
Battery (2S LiPo 7.4 V or 6 V pack) → switch + 5 A fuse → expansion power kit
- VM rail → both DRV8833 VM pins
- 5 V 5 A buck → Raspberry Pi (pin 2/4 + pin 6, or USB-C)
- 5 V BEC → serial servo, WS2812 LED, TFT backlight
- Pi 3V3 → IMU, ToF sensors, level shifter LV side

Single star ground point at the power board. Never power motors from the Pi's 5 V.

## Notes / gaps
- ToF sensors are not in the doc's parts list (only a "lidar" note). Add 2× VL53L1X for the laser-scanning step, or the scan claim needs rework.
- The press-wheel potentiometer also needs an ADC (Pi has none) — either add an ADS1115 on I2C, or use the serial bus servo's position feedback as the displacement sensor.
- If the camera is an ESP32 DVP-style module rather than a Pi camera, it connects via the ESP32-S3, not the Pi CSI port.
- Pi GPIO is 3.3 V only: level-shift WS2812 DIN and any 5 V TFT logic.
- Enable I2C + SPI in raspi-config; disable the serial console for GPIO14/15.

Diagram: `tileguard_wiring.svg` / `tileguard_wiring.png` (same folder).
