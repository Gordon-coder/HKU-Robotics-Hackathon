# TileGuard — Prototype Design

Status: draft for build (HKU Robotics Hackathon, Team 26). CAD (`CAD/robot.sc`) is frozen — this document does not change it.

## 1. Role of the robot in one sentence

Drive slowly along a pavement strip, localize itself and map the route with visual-inertial SLAM (camera + MPU6050), flag suspect tiles with its camera, stop and physically press each suspect tile to see if it moves (bus-servo feedback), chalk-mark defects, and log each hazard on the map.

## 2. Mechanical design

### 2.1 Existing parts and layout

| Item | Placement / role |
|---|---|
| 4-wheel mecanum chassis | Base vehicle; four DC gear motors, FL/FR/RL/RR |
| CAD baseplate (200 × 120 × 10 mm) | Electronics deck mounted above the chassis on M3 standoffs through the 4 mm holes |
| CAD electronics mount | Kept as modeled; carries Pi / power distribution stack |
| Battery pack | Low on the chassis, centred, strapped; keeps centre of gravity low |
| 2× DRV8833 | One near the front pair (FL/FR), one near the rear pair (RL/RR); short motor leads |
| Pi 4/5 | Centre-rear of the deck, USB-C/5V feed from the buck on the left edge |
| Expansion power kit | Rear deck, next to the Pi; master switch and fuse reachable from outside |
| MPU6050 IMU (clone) | Centre of deck, flat, on foam tape to reduce motor vibration; 3V3 supply |
| Camera | Front-top on a bracket, tilted slightly down/forward (~20–30°) — sees both pavement and street features for SLAM; Pi CSI ribbon or USB |
| TFT | Front-top, angled up so judges and the operator can see state |
| WS2812 LED | Front edge, status glow (green scanning / amber testing / red hazard) |
| Level converter | On the deck next to the Pi, between GPIO18 and the LED data wire |
| Serial bus servo 1 | Under the front deck: press arm (torque-limited move + position/load feedback) |
| Serial bus servo 2 | Optional, daisy-chained on the same bus, ID 2: chalk marker arm |
| ESP32-S3 | Not installed. Kept in the box unless the camera turns out to be an ESP32-native DVP module |

### 2.2 Camera and IMU (SLAM sensor)

- The camera is the primary environmental sensor now that lidar/ToF is not available. It is rigidly mounted to the deck (same frame as the IMU) so camera–IMU poses can be calibrated once.
- Mounting angle: ~20–30° below horizontal, forward-facing. This keeps some distant features in view for visual tracking while still seeing the pavement ahead. Avoid a straight-down mount: pavement alone is repetitive and feature-poor.
- Camera input: Pi CSI ribbon (both latches closed) or USB; enable camera in `raspi-config` / use `libcamera`/`picamera2` or OpenCV V4L2.
- MPU6050 clone: I2C 0x68 with AD0→GND; use raw accel + gyro polling (clone DMP firmware is unreliable), calibrate gyro bias at rest, fuse with a complementary/Madgwick filter or feed into the SLAM/EKF. 3V3 only, short wires, foam-mounted, 100 nF decoupling if needed.
- SLAM approach (device-side):
  - **Visual-inertial odometry (VIO) / sparse SLAM** on the Pi: track image features (ORB/GFTT + optical flow) between frames, estimate relative motion, fuse with IMU and timed-drive odometry to fix monocular scale and smooth pose; maintain a sparse feature map and keyframes.
  - **Pose + map output**: robot pose `(x, y, yaw)` in metres relative to start, plus a sparse landmark map / 2D occupancy grid for the display and report.
  - **Demo-board affordance**: short tile strips are feature-poor. Put ArUco markers or a textured backdrop around the board (and/or a few markers on the tiles) so SLAM has features; fall back to IMU heading + timed-drive dead reckoning if visual tracking drops.
  - **Dependency-light first**: custom OpenCV visual odometry + MPU6050 fusion is the base plan; full ORB-SLAM3 / RTAB-Map on the Pi is a stretch option only if CPU budget allows (measure FPS first).
- Scale/drift honesty: monocular SLAM has no inherent metric scale — metric units come from IMU/drive calibration and marker sizes. Expect drift over the 1–2 m demo run; repeat keyframe/loop closure is future work.

### 2.3 Tile candidate detection (camera vision)

- Tile stability is decided by the press test; the camera provides candidates to test (and the map/localization).
- Candidate cues on the ground plane:
  - tile grid/seams and edges near the intended path (Hough/contour lines),
  - local appearance anomalies against the surrounding tiles (shadow/edge/crack/high-contrast patch),
  - calibrated homography: project a ground-plane region of interest ahead of the robot into bird's-eye view to measure apparent tile spacing and edge offsets; flag outliers.
- Keep vision conservative: false negatives are cheaper than too many stops. In demo mode a tile-grid detector can simply yield the centre of each tile crossing a fixed line ahead; the firm/raised/loose verdict still comes from the press test (and raised tiles are visibly higher).
- Optional IMU assist: a raised tile produces a brief pitch/accel bump when the front wheels cross it; log it as supporting evidence, not as a verdict.

### 2.4 Press-test mechanism (bus-servo feedback)

Goal: apply a consistent downward load to a suspect tile and measure how far the wheel actually travels — using the serial bus servo's own feedback, no ADC needed.

- Lightweight arm pivoted under the front of the deck, tip carrying a small roller wheel (30–40 mm) that touches the pavement.
- A light spring pulls the arm down; the serial bus servo lifts/limits the arm. Command a torque-limited move to a fixed test position so the roller presses with a repeatable force.
- Read the bus servo's **position feedback** in counts during settle and dwell; convert counts → mm with a calibrated scale. Read **load/current feedback** too: a tile that gives way shows extra position travel and/or a drop in load; a rocking tile shows oscillating travel/load.
- Firm tile: roller stops at the tile surface; measured travel ≈ predicted surface height.
- Loose tile: tile rocks or sinks; extra travel exceeds `LOOSE_MM` (and/or rocking amplitude is significant).
- Retract the arm to home after every test.
- Calibration: servo home count; counts/mm scale; travel on a firm tile (reference); travel on a deliberately loose tile (foam under a tile).

### 2.5 Chalk marker

- Second serial-bus servo (same bus, different ID) holds a short chalk stub in a sprung clip at the side/rear of the press wheel, offset ~40 mm sideways and ~50 mm behind.
- Sequence: lower chalk → short dab/creep while stationary → raise chalk.
- If a second servo is not available, a passive spring-loaded chalk tip held just above the ground can mark while the robot creeps forward for ~0.2 s.

### 2.6 Demo pavement

Build a rigid 600 × 200 mm board (foam board / MDF) carrying three 150 mm tiles in a row:

1. **Firm** — glued flat to the board.
2. **Raised** — 5–8 mm packing under the tile (visible defect; camera/vision candidate).
3. **Loose** — flat tile resting on soft foam / stacked foam so it looks level, but rocks when the press wheel rolls onto it.

Add ArUco markers at the board corners / textured backdrop so the camera-based SLAM can localize on this short strip. Optional 4th: sunken tile (5 mm recess). Video the run for the poster QR code.

## 3. Electrical design

Pin map, power tree and diagram: see `TILEGUARD_WIRING_BRIEF.md`, `tileguard_wiring.png`, `tileguard_wiring.svg`. Key points:

- Raspberry Pi is the only controller. ESP32-S3 is optional and unwired unless the camera is an ESP32 DVP module.
- 2× DRV8833: #1 = FL/FR, #2 = RL/RR. `nSLEEP` tied to 3V3. 100 µF across VM–GND at each board.
- Pi 5 needs 5 V / 5 A; Pi 4 needs 5 V / 3 A. Separate buck from the motor VM rail. Servo and LED on their own 5 V BEC. Single star ground at the power board.
- I2C bus: MPU6050 at 0x68 only (ToF/ADS1115 removed; GPIO23/24 free).
- Camera: CSI ribbon or USB port; keep the ribbon away from motor leads.
- Level shifter for the WS2812 data line; 330 Ω series resistor; 470 µF on LED 5 V.
- UART GPIO14/15 through a half-duplex bus-servo adapter; disable the Pi serial console.

## 4. Additional bill of materials (not on the parts tab)

| Part | Why | Fallback if unavailable |
|---|---|---|
| Camera bracket / mount | Rigid forward-down camera pose for SLAM + tile candidates | Foam board bracket (must be rigid) |
| ArUco markers / printed texture | Features for SLAM on the short, repetitive demo board | Surrounding room features + IMU/dead-reckoning fallback |
| 5 V 5 A buck (Pi 5) / 5 V 3 A (Pi 4) | Pi supply from battery; check what the expansion power kit provides | Separate UBEC rated for the Pi |
| 5 V BEC for servo/LED | Avoid servo brown-outs resetting the Pi | Thick 5 V buck branch with bulk capacitor |
| Battery pack (2S LiPo 7.4 V or 6 V), switch, 5 A fuse | Motor VM + distribution | 6×AA pack for bench only |
| Small roller wheel + light spring + arm stock | Press mechanism | Finger/lever with foam pad |
| Chalk stub + spring clip | Marking | Dry-erase/washable marker |
| M3 standoffs/screws, foam tape, zip ties | Mounting baseplate, Pi, IMU, camera, harness | Cardboard deck for bench test only |
| Foam board + 3 tiles + foam offcuts + packing | Demo pavement | Use floor tiles and cardboard shims |
| microSD card (Pi OS) | Boot media | — |

## 5. Bench calibration and threshold setting

Run in this order; record numbers in `calibration.json`:

1. **Electrical self-check** — I2C scan sees 0x68 (MPU6050); camera captures frames; motors spin the right way (flip wiring or signs in config); servos respond and report position/load; TFT/LED work.
2. **MPU6050** — at rest, log 200 samples → gyro bias; level check → pitch/roll zero offsets; verify tilt signs on a ramp. Confirm raw reads (no DMP).
3. **Camera / SLAM** — focus + exposure fixed; capture a test image; run the feature tracker on the demo board; record feature count and FPS; verify pose changes direction correctly when the robot is pushed forward by hand; place ArUco markers in view if tracking is weak.
4. **Press-servo zero/span** — home position; counts/mm scale; travel on firm tile; travel on loose tile; repeat 3× each to measure spread. Set `LOOSE_MM = max(3 mm, 4× spread)`.
5. **Thresholds** — derive from bench numbers:
   - `TILE_CONFIDENCE` / vision candidate threshold — tune so raised/sunken tiles are flagged without excessive false stops.
   - `LOOSE_MM` for press travel difference; rocking threshold optional.
   - Priority: fix now = clear loose/high; fix soon = moderate; watch = borderline.
6. **Drive trim** — straight-line test over 1 m; adjust left/right motor trims; record speed → m/s mapping for timed moves and dead-reckoning fallback.
7. **Demo dry run** — run over the 3-tile board 3×; check SLAM pose overlay, false positives, and that the loose tile is always caught.

## 6. Build order (risk-first)

1. Bench wiring + selfcheck on the Pi (no chassis motion).
2. MPU6050 raw reads + gyro bias + complementary filter; camera capture + feature tracking; verify SLAM pose update.
3. Motors on blocks, direction and speed trim; then floor drive with IMU heading.
4. Press arm: bus-servo position/load readback, firm vs loose travel calibration.
5. Chalk marker servo; TFT status screen; LED colours.
6. Integrated state machine in mock mode (`tileguard-sim`), then real chassis.
7. Demo board + ArUco markers; thresholds; record video; slides/poster assets.

Minimum viable demo if time runs short: drive using IMU + timed moves and log pose; stop at each scripted tile → press test (bus-servo feedback) → classify → chalk mark → TFT/status map. Show the camera/SLAM live trace alongside; do not block the demo on full SLAM convergence.

## 7. Milestones against hackathon deadlines

- **Now → poster (29 Dec 12:00):** bench bring-up, MPU6050/camera working, press arm moving with feedback, demo board built, wiring diagram + design docs in repo; capture photos/diagram for poster.
- **29 Dec → slides (23:59):** integrated run, thresholds calibrated, demo video recorded, slides made.
- **30 Dec morning:** rehearsal, Q&A prep, finalist slides (`Team_26_Slides_Final.pptx`) by 13:20.

## 8. Risks and mitigations

| Risk | Mitigation |
|---|---|
| MPU6050 clone quirks (AD0, DMP, bad solder) | Tie AD0→GND; read raw accel/gyro; watch I2C scan; decouple 3V3; keep spare module |
| Camera is ESP32 DVP module, not Pi CSI/USB | Use ESP32-S3 as USB-serial camera bridge (only then install it) |
| SLAM loses track on blank/repetitive floor | ArUco markers/texture on demo board; IMU heading + timed-drive fallback; slow motion |
| SLAM CPU load on Pi | 640×480 mono, 10–15 fps, feature cap, ORB/optical flow; skip frames for vision; measure FPS early |
| Monocular scale drift | Calibrate with known tile/marker size + IMU/drive; short 1–2 m demo run; report relative map |
| Lighting/glare changes | Fixed exposure/white balance where possible; soft diffuse light; shadows as candidates but press confirms |
| Motor noise on I2C/IMU | Separate harness, twisted motor leads, foam-mount IMU, short I2C stub, slow motion |
| Servo brown-out resets Pi | Separate 5 V BEC, bulk caps, star ground |
| Pi 5 supply below 5 A | Use rated buck/USB-C; check undervoltage warnings |
| Bus servo protocol/ID mismatch | Run selfcheck, verify ID and baud, set torque limit before press test |
| Press arm hits tile edge | Slow lowering, torque limit, retract on load spike; pad the roller |
