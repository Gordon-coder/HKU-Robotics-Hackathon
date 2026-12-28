# TileGuard — Raspberry Pi Wiring Brief (prototype v1)

Components used: Raspberry Pi (4/5, 40-pin header), 2× DRV8833 dual H-bridge boards, 4-wheel mecanum chassis, MPU6050 IMU (clone), camera (visual-inertial SLAM), colour TFT (SPI), serial bus servo + half-duplex adapter (press arm + marker), addressable LED (WS2812) + level converter, expansion power kit.

No lidar/ToF sensors: localisation and mapping come from camera + IMU (SLAM), and the press test uses the serial bus servo's position/load feedback. GPIO23/24 are left free/reserved (previously planned for ToF XSHUT). ESP32-S3 is NOT used in the base wiring — only bring it in if the camera is an ESP32-native DVP module (USB-serial bridge to the Pi), or you need extra ADC/PWM/hard real-time control.

## Pin map (BCM numbering; physical pin in brackets)

### I2C1 — GPIO2 SDA (pin 3), GPIO3 SCL (pin 5)
- MPU6050 IMU (clone): 3V3 (pin 1), GND, SDA→GPIO2, SCL→GPIO3, AD0→GND (addr 0x68)
- Poll raw accel/gyro; clone DMP is unreliable — fuse in software (complementary/Madgwick)
- Keep wiring short, 3V3 only; foam-mount the module; optional 100 nF decoupling

### Camera — SLAM sensor
- Pi CSI ribbon (both latches closed) or USB port; no GPIO
- Enable camera in raspi-config; needs a feature-rich forward view for SLAM (not blank pavement alone)
- If the module is an ESP32 DVP camera: bridge through ESP32-S3 over USB-serial (dashed optional box)

### SPI0 — colour TFT
- SCLK GPIO11 (pin 23), MOSI GPIO10 (pin 19), CS GPIO8 (pin 24 / CE0)
- DC GPIO25 (pin 22), RST GPIO27 (pin 13), BL→3V3 (or GPIO17 via 100 Ω)
- MISO optional; 3V3 logic

### UART — serial bus servo
- GPIO14 TX (pin 8), GPIO15 RX (pin 10) → half-duplex adapter → servo bus (daisy-chain)
- Servo 1 = press arm: torque-limited move; read position/load feedback for press travel
- Servo 2 (optional) = chalk marker arm, second ID on the same bus
- Servo power from 5–6 V BEC, common GND — never from the Pi 5 V pin
- Disable serial console/login shell in raspi-config first; verify servo ID + baud (often 1 Mbit)

### Addressable LED
- GPIO18 (pin 12) → level converter LV1; HV1 → 330 Ω → LED DIN (HV ref = 5 V)
- LED VDD = 5 V, GND common, 470 µF cap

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
- Pi 3V3 → MPU6050, level shifter LV side

Single star ground point at the power board. Never power motors from the Pi's 5 V.

## Notes / gaps
- MPU6050 clone: tie AD0 to GND (0x68); some clones leave AD0 floating or have unreliable DMP. Use raw accel/gyro reads and software fusion.
- Camera is now required (SLAM is the localisation method). The old ToF/lidar plan and the ADS1115+pot fallback are removed — press displacement comes from the bus-servo position/load feedback.
- If the camera is a DVP-style module, it connects via the ESP32-S3, not the Pi CSI port.
- Pi GPIO is 3.3 V only: level-shift WS2812 DIN and any 5 V TFT logic.
- Enable I2C + SPI + camera in raspi-config; disable the serial console for GPIO14/15.
- SLAM on a feature-poor floor is weak — for the demo, add texture / ArUco markers to the board or use surrounding features.

Diagram: `tileguard_wiring.svg` / `tileguard_wiring.png` (same folder).
