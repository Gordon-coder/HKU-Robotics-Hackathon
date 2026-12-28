# TileGuard — HKU Robotics Hackathon 2026

**Theme: Robotics for Future Cities** · Team 26

TileGuard is a small night-patrol sidewalk robot that finds the loose paving tiles you cannot see. It maps the pavement as it drives, flags suspect tiles with its camera, presses each suspect tile to see if it moves, marks the hazard with chalk, and reports which tiles to fix first.

> Find the hazard before someone's foot does.

> **Current bench stage:** bring-up firmware on the ESP32-S3 N16R8 dev board (motors, MPU6050, bus servo, LEDs). Camera/SLAM and the Pi plan are deferred; see [`docs/ESP32_BRINGUP.md`](docs/ESP32_BRINGUP.md) and [`firmware/esp32_bringup/`](firmware/esp32_bringup/).

---

## The problem

Loose, raised and sunken paving tiles trip pedestrians, especially older people and anyone with limited mobility or vision. Some tiles look perfectly level until someone steps on them: on sand-laid block paving, rain washes out the bedding sand and leaves the tile free to rock like a seesaw.

Cameras and visual inspection can find visible damage, but none of them tests how a tile behaves under load. The Hong Kong Government's Smart LAB lists automated footway defect detection as a real need (N-0159).

## The solution

TileGuard combines three things:

1. **Camera-based inspection** — flags tiles that look suspicious (edges, height cues, cracks).
2. **Mechanical press test** — the decisive check: does the tile move under load?
3. **Visual-inertial SLAM** — locates the robot and puts every hazard on a map.

A tile that looks normal to the camera but moves when pressed is the hidden defect TileGuard is built to catch. No lidar is used: SLAM comes from the camera + MPU6050 IMU.

### How it works

1. **MAP / SCAN** — camera + MPU6050 run visual-inertial SLAM to track pose and build a map; a vision pass flags suspect tiles.
2. **TEST** — the robot stops at a candidate and a spring-loaded press wheel applies a controlled load to the tile.
3. **ANALYSE** — the serial bus servo's position/load feedback shows whether the tile moved under load.
4. **MARK** — a second bus servo lowers a chalk tip beside the hazard and marks it.
5. **REPORT** — each tile gets a rating (*fix now / fix soon / keep watching*) and a location on the SLAM condition map for repair crews.

If something is in the way, the robot stops and waits. Camera frames are processed on-device for SLAM and tile checks; nothing is uploaded.

## Prototype design

| Layer | Design |
|---|---|
| **Chassis** | Purchased 4-wheel mecanum chassis, 4 DC gear motors |
| **Brain** | Raspberry Pi 4/5 (40-pin GPIO, Raspberry Pi OS) |
| **Motor drive** | 2× DRV8833 dual H-bridge — #1 drives FL/FR, #2 drives RL/RR (bench fallback: 4× 360° continuous-rotation servos on a PCA9685 (I2C 0x40, ch0-3 = FL/FR/RL/RR), `wheels servo` — see docs/ESP32_BRINGUP.md) |
| **Sensors** | MPU6050 IMU (clone) on I2C at 0x68 · camera (Pi CSI/USB) for visual-inertial SLAM + tile candidates |
| **Press mechanism** | Sprung arm + small roller wheel; displacement and load read from the serial bus servo's position/load feedback |
| **Marker** | Second serial bus servo (daisy-chained, ID 2) lowering a chalk tip |
| **UI / feedback** | SPI colour TFT status screen + WS2812 addressable LED (via level converter) |
| **Optional** | ESP32-S3 only if the camera is an ESP32-native DVP module (USB-serial bridge) |
| **Power** | Battery → switch + 5 A fuse → expansion power kit: VM rail to DRV8833, 5 V 5 A buck to Pi, 5 V BEC to servo/LED/TFT, 3.3 V from Pi to sensors |

The CAD model (`CAD/robot.sc`) is the baseplate + electronics mount deck; it is kept as-is. See drawings and pin allocation in [`docs/TILEGUARD_WIRING_BRIEF.md`](docs/TILEGUARD_WIRING_BRIEF.md) and [`docs/tileguard_wiring.png`](docs/tileguard_wiring.png).

### Wiring at a glance

```
Battery → switch/5A fuse → expansion power kit
   ├─ VM ──→ DRV8833 #1 (FL, FR) & #2 (RL, RR)
   ├─ 5V buck ──→ Raspberry Pi (pin 2/4, GND pin 6)
   ├─ 5V BEC  ──→ serial servo, WS2812, TFT backlight
   └─ Pi 3V3  ──→ MPU6050, level shifter

Raspberry Pi
   I2C1 GPIO2/3   → MPU6050 (0x68, AD0→GND)
   CSI / USB      → camera (visual-inertial SLAM)
   SPI0 GPIO11/10/8, DC GPIO25, RST GPIO27 → TFT
   UART GPIO14/15 → half-duplex bus-servo adapter → press arm + marker
   GPIO18         → level shifter → WS2812 DIN
   DRV8833 #1     → AIN1 GPIO5, AIN2 GPIO6, BIN1 GPIO13, BIN2 GPIO19
   DRV8833 #2     → AIN1 GPIO16, AIN2 GPIO20, BIN1 GPIO21, BIN2 GPIO26
```

## Software plan

The Pi runs one small Python service plus helper commands, all sharing a hardware-abstraction layer so the logic can be tested in mock mode without the robot.

- **`tileguard-run`** — mission: drive/SLAM, vision candidates, stop/press, classify, mark, log, hazard map
- **`tileguard-calibrate`** — camera intrinsics/check, IMU bias + pitch zero, press-servo zero/span, straight-line trim → `calibration.json`
- **`tileguard-demo`** — scripted three-tile demo sequence with pass/fail output
- **`tileguard-selfcheck`** — bring-up test: I2C scan (MPU6050), camera capture, SLAM smoke test, motors, servos (position/load feedback), TFT, LED
- **`tileguard-report`** — turn the JSONL log into CSV + condition map
- **`tileguard-sim`** — synthetic pavement + fake SLAM/vision run (mock hardware)
- Optional `tileguard-teleop` and a local status page for the demo QR code

Core loop state machine:

```
BOOT → CALIBRATE → IDLE → DRIVE/SLAM+SCAN ──candidate──→ STOP → PRESS/TEST
                                   ↑                                    │
                                   └── RESUME ← LOG+MAP ← MARK ← CLASSIFY
                         (obstacle → WAIT; sensor/SLAM timeout → SAFE_STOP)
```

Module layout, thresholds, SLAM/vision pipeline, calibration procedure, data formats and test plan are in [`docs/SOFTWARE_PLAN.md`](docs/SOFTWARE_PLAN.md). Mechanical layout, demo board and build order are in [`docs/DESIGN.md`](docs/DESIGN.md).

## Demo

A 3-tile model pavement (~600 × 200 mm):

1. flat and firm tile — robot passes it
2. visibly raised tile — flagged by the camera/vision check, press-tested, marked on the map
3. flat-but-loose tile on soft foam — looks normal, moves when pressed; this is the reveal

ArUco markers / textured surround on the board give SLAM enough features to track on the short demo strip. Live record: tile pose on the SLAM map, press-servo travel, classification, chalk mark. A short video / QR link backs up the live demo.

## Repository layout

```
README.md                        project overview (this file)
docs/
  TILEGUARD_WIRING_BRIEF.md      Pi pin map, power tree, caveats
  tileguard_wiring.svg / .png    Pi connection diagram
  DESIGN.md                      prototype mechanical/electrical design + build order
  SOFTWARE_PLAN.md               software architecture, modules, algorithms, tests
  ESP32_BRINGUP.md               ESP32-S3 N16R8 bench wiring + serial test menu
firmware/
  esp32_bringup/esp32_bringup.ino  motors/IMU/bus-servo/LED bring-up sketch
dashboard/
  server.py                      live bring-up dashboard backend (serial → web)
  static/index.html              visual dashboard UI (http://127.0.0.1:8765)
CAD/robot.sc                     SolidCraft model (baseplate + electronics mount)
```

## Feasibility and sustainability

- Low-cost, off-the-shelf parts; Pi + two motor drivers + camera + MPU6050.
- Camera frames are processed on-device; no images uploaded or stored beyond the demo log.
- Finding individual loose tiles enables targeted repairs: less unnecessary replacement and construction waste.
- Aligned with SDG 9 (Industry, Innovation and Infrastructure).
- A production version needs weatherproofing, secure charging, lighting handling for the camera, and permission to operate on public pavements.

## Limitations

- TileGuard finds and reports hazards; repair crews still fix them.
- Camera-based inspection is sensitive to lighting, glare, puddles and occlusion; press testing confirms every flag.
- Monocular visual-inertial SLAM drifts without loop closure and can lose track on blank or repetitive surfaces; the demo uses markers/texture and timed drive as fallback.
- One press wheel covers a narrow strip; a wider version could use a row of wheels.
- Kerbs, steps and steep slopes limit where it can drive.

## Future work

- Add a depth camera or lidar (when available) for denser geometry alongside the vision check.
- Wider press array and per-tile force control.
- Loop closure / map merging across repeated patrol routes; condition progression over time.
- Solar/secure docking; alert API to a maintenance dashboard.

---

### Hackathon context

HKU Academy for the Talented · Robotics Hackathon 2026 · 27–30 Dec 2026 · Theme: *Robotics for Future Cities*.

Scoring: problem definition, innovation/originality, appropriate use of robotics, feasibility & sustainability, presentation and teamwork.

| Deliverable | Deadline |
|---|---|
| A1 poster (`Team_26_Poster.pdf`) | 29 Dec, 12:00 noon |
| Presentation slides (`Team_26_Slides.pptx`) | 29 Dec, 23:59 |
| Finalist updated slides (`Team_26_Slides_Final.pptx`) | 30 Dec, 13:20 |

Round 1: poster pitch 3 min + Q&A 2 min. Round 2: slide presentation 5 min + Q&A 3 min.
