# ESP32-S3 N16R8 — Bench Bring-Up (motors, IMU, servos, LEDs)

Board: ESP32-S3-DevKitC-1 N16R8 (16 MB flash, 8 MB octal PSRAM) or clone.
Firmware: `firmware/esp32_bringup/esp32_bringup.ino` (Arduino core 3.3.12).
Camera / SLAM and the TFT driver are deferred for this bench stage — this is for wiring and motor/servo/IMU checks.

## Pin map (BCM-style GPIO numbers on the ESP32-S3)

Avoided by design: GPIO0/3/45/46 (strapping), GPIO19/20 (native USB), GPIO26–32 (flash), GPIO35–37 (octal PSRAM on R8), GPIO43/44 (UART0 console).

| Function | ESP32-S3 GPIO | Notes |
|---|---|---|
| I2C SDA | GPIO8 | MPU6050 at 0x68 |
| I2C SCL | GPIO9 | 100 kHz safer for clones |
| MPU6050 | 3V3, GND, AD0→GND | 3V3 only; pull-ups on module |
| DRV8833 #1 A (FL) | AIN1 GPIO5, AIN2 GPIO6 | OUT1/OUT2 → FL motor leads |
| DRV8833 #1 B (FR) | BIN1 GPIO7, BIN2 GPIO15 | OUT3/OUT4 → FR motor leads |
| DRV8833 #2 A (RL) | AIN1 GPIO16, AIN2 GPIO17 | OUT1/OUT2 → RL motor leads |
| DRV8833 #2 B (RR) | BIN1 GPIO18, BIN2 GPIO21 | OUT3/OUT4 → RR motor leads |
| DRV8833 power | VCC→3V3, VM→battery+ (fused), nSLEEP→3V3, GND common | 100 µF across VM–GND each board |
| Bus servo UART1 | TX GPIO14, RX GPIO47 | via half-duplex adapter, 1 Mbit default in firmware |
| TFT (reserved) | SCK 12, MOSI 11, MISO 13, CS 10, DC 38, RST 39, BL 40 | not driven by bring-up sketch yet |
| Onboard WS2812 | GPIO48 | test with `led r g b` |
| External WS2812 | GPIO2 | 5 V LED + level shifter (3.3→5), 330 Ω + 470 µF |

## Power

- ESP32-S3: USB (native USB-C port) or the expansion power kit; 3.3 V logic only.
- DRV8833 VM: separate battery pack (2S LiPo 7.4 V or 6 V, fused), common GND with the ESP32.
- Never power motors from the ESP32 3V3 or 5 V pins.
- Servo: 5–6 V BEC from the battery, common GND.
- 100 µF (or larger) across each DRV8833 VM–GND; keep motor wires away from I2C.

## Flash and monitor

```bash
cd firmware/esp32_bringup
FQBN='esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi'
arduino-cli compile --fqbn "$FQBN" --output-dir build
arduino-cli upload -p /dev/ttyACM0 --fqbn "$FQBN" --input-dir build
```

Native-USB (303a:1001) note: after uploading, press RST/EN once (or replug) if the port stays silent; the onboard RGB should light dim blue. Serial output is USB CDC at 115200 baud (CDC On Boot must be enabled).

UART-bridge port (CH343/CP2102, e.g. `1a86:55d3` → `/dev/ttyACM0` or `/dev/ttyUSB0`): flash with `CDCOnBoot=default` so `Serial` maps to UART0:

```bash
FQBN='esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi'
arduino-cli compile --fqbn "$FQBN" --output-dir build
arduino-cli upload -p /dev/ttyACM0 --fqbn "$FQBN" --input-dir build
```

The dashboard server auto-detects either port (`/dev/ttyACM*`, `/dev/ttyUSB*`, `/dev/serial/by-id/*`).

## Serial menu

| Command | What it does |
|---|---|
| `help` | List commands |
| `scan` | I2C scan on GPIO8/9 (expects 0x68) |
| `imu [n]` | Read WHO_AM_I + init + n samples (accel g, gyro dps, pitch/roll) |
| `m <FL\|FR\|RL\|RR\|ALL> <fwd\|rev\|stop> [0-255]` | Drive one/wheel set |
| `mt` | Auto motor test: each wheel fwd/rev + all-wheel ramp |
| `ss` | Scan bus-servo IDs 1–20 (Feetech/STS ping protocol) |
| `spos <id>` | Read position register (STS addr 0x38) |
| `sload <id>` | Read load register (STS addr 0x3C) |
| `led <r> <g> <b>` | Onboard WS2812 (GPIO48) |
| `ledext <r> <g> <b>` | External WS2812 data on GPIO2 |
| `tft st7735 [black\|green\|red\|144]` | ST7735 init + colour bars/text test pattern |
| `tft ili9341` | ILI9341 init + test pattern |
| `tft off` | Blank the display |
| `stop` | Stop all motors |

## Bring-up order

1. Flash, press reset, confirm boot banner + `help` + `led 0 0 40` (onboard LED blue).
2. Wire the MPU6050: 3V3, GND, SDA→GPIO8, SCL→GPIO9, AD0→GND. Run `scan` → expect `0x68`; `imu` → WHO_AM_I + changing pitch/roll when tilted.
3. Wire the serial bus servo through the half-duplex adapter (TX GPIO14, RX GPIO47, servo 5–6 V BEC, common GND). Run `ss` → expect servo ID(s); `spos <id>` / `sload <id>` for feedback.
4. Wire one DRV8833 + one motor; wheels raised. `m FL fwd 100`, `m FL rev 100`, `m FL stop`; check direction and wiring.
5. Repeat per wheel, then run `mt` (all wheels, ramp).
6. External WS2812 via level shifter: `ledext`.
7. TFT: wire SCK12/MOSI11/CS10/DC38/RST39/BL40 (3V3/GND), then `tft st7735` (or `tft ili9341`) — colour bars + "TileGuard" text should appear. If the panel stays white/blank try another ST7735 tab (`black|green|red|144`) or the other driver.

## Current status

- Firmware compiles and uploads over `/dev/ttyACM0` (UART-bridge port after the native port failed; build with `CDCOnBoot=default`).
- Serial menu verified; `help` and LED commands work.
- MPU6050 detected at 0x68 and streaming pitch/roll/accel/gyro earlier; after the BLE reflash a fresh scan currently reports no I2C devices — reseat the MPU6050 wiring (or check AD0/3V3) if it stays absent.
- TFT test driver added (Adafruit GFX/ST7735/ILI9341; `tft st7735|ili9341` or dashboard TFT buttons) — verify against your panel.
- Bluetooth BLE NUS link verified: dashboard connected over BLE (`TILEGUARD_TRANSPORT=ble`), LED command round-tripped.
- Wheel outputs: DRV8833 H-bridge mode active by default (`wheels dc`); PCA9685 servo mode still available (`wheels servo`). PCA9685 detected at 0x40 (scan shows 0x40 + 0x68); `pca` reports ready, ch0-3 = FL/FR/RL/RR, 600-2400 µs range (1500 µs stop).
- Bus servo still to be wired/tested.

## Visual dashboard (optional)

`dashboard/server.py` serves a live web UI at http://127.0.0.1:8765 while the ESP32-S3 is on `/dev/ttyACM0`:

```bash
python3 dashboard/server.py
```

It shows a visual robot deck (tilts with the MPU6050 pitch/roll), artificial horizon, live IMU values, I2C device list, per-wheel motor buttons + auto test, bus-servo scan/position/load, LED colour picker, pin table and serial console. It polls `sample` for IMU and runs a quiet `scan` every ~6 s until the MPU6050 is found. Env overrides: `TILEGUARD_SERIAL`, `TILEGUARD_PORT`.

## Wheels: 360° continuous-rotation servos (default) or DRV8833

The wheel outputs support two modes, switched at runtime (default is now **DC / DRV8833** since the H-bridge boards arrived):

- **`wheels servo`** — 4× continuous-rotation servos as wheel motors, driven by an **Adafruit PCA9685 16-channel PWM breakout** on the shared I2C bus (SDA GPIO8 / SCL GPIO9, address 0x40 with A0–A5 open). Wiring: PCA9685 VCC → 3V3, GND → GND, SDA → GPIO8, SCL → GPIO9; servo power terminal V+ → separate **5–6 V BEC (≥5 A)** with common GND (never from ESP32 3V3/5V). Servo channels: **ch0 FL, ch1 FR, ch2 RL, ch3 RR**. The firmware probes 0x40 at boot (`pca` re-probes); if absent it falls back to direct GPIO LEDC on FL 5 / FR 7 / RL 16 / RR 18. PWM is 50 Hz, 1500 µs neutral/stop, full range 600–2400 µs (mapped from the duty slider; 1550–2400 forward, 1450–600 reverse). Use a true 360° servo (MG996R 360, metal-gear continuous), not a 180° servo.
- **`wheels dc` (default)** — DRV8833/TB6612 H-bridge mode: FL 5/6, FR 7/15, RL 16/17, RR 18/21, VM from a separate fused battery, common GND.

`scan` should list both 0x68 (MPU6050) and 0x40 (PCA9685) once the breakout is wired.

Dashboard Motor buttons and the serial `m <wheel> <fwd|rev|stop> [duty]` commands work identically in both modes; duty maps to servo speed above a small deadband. Servos drift/creep at neutral → calibrate each wheel with `trim <FL|FR|RL|RR|ALL> <µs>` (e.g. `trim FL -8`).

Servo caveats vs geared DC + H-bridge: lower torque/speed, coarse speed steps, no braking, stall current spikes; fine for a bench/demo robot, not ideal for heavy mecanum loads. Check `wheels` to see the active mode.

## Bluetooth (BLE) link

The firmware now exposes a Nordic UART Service (NUS) peripheral named **TileGuard**:

- Service `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
- RX (write commands) `6E400002-B5A3-F393-E0A9-E50E24DCCA9E`
- TX (notify replies) `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`

Commands and replies are the same text lines as the serial menu. The dashboard server bridges to it via Bleak:

```bash
TILEGUARD_TRANSPORT=ble python3 dashboard/server.py   # Bluetooth only
python3 dashboard/server.py                            # auto: USB serial if present, else BLE
```

A host Bluetooth adapter is required (this machine: Intel AX201, bluez). The dashboard stays at http://127.0.0.1:8765; the header Link chip shows **BLE TileGuard** when connected over Bluetooth. `TILEGUARD_TRANSPORT=serial` forces USB.


