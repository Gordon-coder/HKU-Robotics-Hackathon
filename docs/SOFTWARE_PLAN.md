# TileGuard — Software Plan (device-side)

Target: Raspberry Pi 4/5 running Raspberry Pi OS (Bookworm 64-bit), Python 3.11, one Python environment. Everything sits behind a hardware-abstraction layer so the full state machine can run in `--mock` mode on a laptop/Pi without the robot.

Sensors: MPU6050 IMU (clone) on I2C + camera for visual-inertial SLAM and tile candidates; press displacement from serial bus-servo position/load feedback. No lidar/ToF, no ADS1115.

## 1. Pin and bus constants (`tileguard/config.py`)

```python
# I2C1 — GPIO2 SDA (pin 3), GPIO3 SCL (pin 5)
IMU_ADDR = 0x68                 # MPU6050 (clone); AD0 -> GND

# Camera — SLAM + tile candidates
CAMERA_INDEX = 0                # picamera2 (CSI) or V4L2 index (USB)
FRAME_SIZE = (640, 480)
CAMERA_FPS = 15

# SPI0 — display
TFT_SCLK, TFT_MOSI, TFT_CS = 11, 10, 8      # pins 23, 19, 24
TFT_DC, TFT_RST, TFT_BL = 25, 27, 17        # pins 22, 13, 11 (BL may tie to 3V3)

# UART — serial bus servos via half-duplex adapter
SERVO_UART = "/dev/ttyAMA0"     # TX GPIO14 pin 8, RX GPIO15 pin 10
SERVO_BAUD = 1_000_000          # verify against your servo model
PRESS_SERVO_ID = 1
MARKER_SERVO_ID = 2

# LED
LED_GPIO = 18                   # pin 12 -> level shifter LV1

# DRV8833 channels: (IN1, IN2) BCM
MOTORS = {
    "FL": (5, 6),    # DRV8833 #1 AIN1=GPIO5, AIN2=GPIO6      (pins 29, 31)
    "FR": (13, 19),  # DRV8833 #1 BIN1=GPIO13, BIN2=GPIO19    (pins 33, 35)
    "RL": (16, 20),  # DRV8833 #2 AIN1=GPIO16, AIN2=GPIO20    (pins 36, 38)
    "RR": (21, 26),  # DRV8833 #2 BIN1=GPIO21, BIN2=GPIO26    (pins 40, 37)
}

# Tunables — set from calibration, these are starting points only
SPEED_MPS = 0.12
IMU_RATE_HZ = 100
VIO_RATE_HZ = 10
PRESS_SETTLE_S = 0.4
PRESS_DWELL_S = 0.25
MARK_DWELL_S = 0.3
LOOSE_MM = 3.0
SENSOR_STALE_S = 0.5
```

## 2. Package and module layout (proposed `software/`)

```
software/
  pyproject.toml
  tileguard/
    config.py                 # constants + calibration load/save
    hal/
      base.py                 # Protocols: MotorDriver, IMU, Camera, PressArm, Marker, Display, Led
      motors.py               # DRV8833: diff-drive / mecanum mixing, PWM, watchdog stop
      imu.py                  # MPU6050 raw accel/gyro (no DMP), bias removal, complementary/Madgwick
      camera.py               # CSI (picamera2) or USB (OpenCV/V4L2) frame capture
      servo.py                # serial bus servo: IDs, torque limits, position/load read
      press.py                # PressArm: bus-servo torque-limited press + position/load feedback
      display.py              # TFT screens with Pillow (status, pose/map, result)
      led.py                  # WS2812 colour states
      mock.py                 # fake hardware: synthetic frames/tiles, instant values, records calls
    core/
      slam.py                 # visual-inertial odometry + pose + sparse/2D map
      vision.py               # ground-plane tile candidates (edges/grid/appearance)
      press_test.py           # lower, dwell, read position/load, retract, compute movement_mm
      classifier.py           # pure function: severity class from height/vision + movement
      navigator.py            # timed straight moves/turns, IMU heading hold, dead-reckoning fallback
      marker.py               # chalk dab sequence
      map_store.py            # hazard points + landmarks in world frame, save/load map
      report.py               # JSONL append, run summary JSON, CSV export, map render
      calibration.py          # guided routines; writes calibration.json
    apps/
      run.py                  # tileguard-run: one mission
      calibrate.py            # tileguard-calibrate
      demo.py                 # tileguard-demo: scripted 3-tile run
      selfcheck.py            # tileguard-selfcheck: per-peripheral PASS/FAIL
      sim.py                  # tileguard-sim: mock mission with generated frames/pavement
      report.py               # tileguard-report: latest run → CSV + map image
      teleop.py               # optional arrow-key drive for positioning
  tests/
    test_classifier.py
    test_vision.py
    test_slam.py              # synthetic pose trajectory / mock frames
    test_press_test.py
    test_report.py
    test_state_machine.py     # all tests run in mock mode, no hardware
  systemd/tileguard.service   # optional autostart of the local status server
```

Requirements (starting set): `gpiozero`, `lgpio` (Pi 5), `smbus2`, `spidev`, `pyserial`, `Pillow`, `opencv-python-headless`, `numpy`, `picamera2` (CSI) or V4L2 via OpenCV, a TFT SPI driver (e.g. `luma.lcd` or vendor ST7735/ILI9341 library), a WS2812 driver (`neopixel`/`rpi_ws281x`, SPI fallback), a serial-bus servo SDK (Feetech/Waveshare) or a small custom packet encoder, `pytest`. Optional stretch: `rtabmap`/ORB-SLAM3 binaries (measure CPU before committing).

## 3. Main state machine

```
BOOT
 └─> LOAD_CALIBRATION ──missing──> CALIBRATE (or error)
       └─> IDLE (display "ready", LED blue; start on button/CLI)
            └─> DRIVE_SLAM_SCAN  (camera VIO + IMU 100 Hz; motors at SPEED_MPS)
                  ├─ tile candidate (vision) ─> STOP → PRESS_TEST
                  ├─ obstacle / stop request ─> WAIT → resume or ABORT
                  ├─ camera/SLAM lost > timeout ─> fallback IMU+timed drive or SAFE_STOP
                  ├─ sensor stale > SENSOR_STALE_S / fault ─> SAFE_STOP
                  └─ route distance reached ─> FINISH
PRESS_TEST: lower arm (torque limit) → settle → read position/load → retract
 └─> CLASSIFY (fix_now | fix_soon | watch | ok)
       ├─ defect ─> MARK (chalk dab, raise) ─> MAP+LOG ─> RESUME DRIVE_SLAM_SCAN
       └─ ok ────> MAP+LOG ─> RESUME DRIVE_SLAM_SCAN
FINISH: stop motors, retract arm, save run summary + map, display summary
SAFE_STOP: motors off, arm retract, LED red, wait for user reset
```

- Every transition that ends in motion calls `motors.stop()` first.
- A watchdog thread (or loop check) stops the motors if no IMU/camera/SLAM update arrives in `SENSOR_STALE_S`.
- SLAM may drop frames or track poorly: the state machine continues on IMU heading + timed-drive odometry, marks pose confidence LOW, and never blocks motion control on SLAM.
- `IDLE` and `FINISH` accept a start/stop command from CLI, TFT button, or the optional web page.

## 4. Core algorithms

### 4.1 Visual-inertial SLAM (`slam.py`)

Device-side, dependency-light pipeline first (custom, OpenCV + NumPy):

1. **IMU front-end** (`imu.py`): poll MPU6050 raw accel/gyro at 100 Hz (do not use clone DMP); subtract rest gyro bias; low-pass; integrate orientation with a complementary/Madgwick filter.
2. **Vision front-end** (`camera.py` + `slam.py`): at ~10–15 fps, detect features (ORB or GFTT + pyramidal Lucas–Kanade tracking, cap ~300–500 features); match between frames/keyframes.
3. **Motion estimation**: two-view relative pose from matched features (essential matrix / PnP against previous keyframe); estimate scale from IMU pre-integration + calibrated drive odometry (monocular has no inherent scale).
4. **Fusion**: EKF or pose-graph-lite smoothing over `(x, y, yaw)` with IMU yaw/accel and wheel-command velocity; publish pose at 20 Hz with a `confidence` (tracked/inliers, tracking=OK/LOW/LOST).
5. **Map**: sparse 3D/2D landmarks in world frame + 2D occupancy grid (coarse, for TFT/report); keyframe store for re-localization/loop closure (stretch).
6. **Fallbacks**: if inliers < threshold or frames stale → pose prediction from IMU yaw + timed drive, flag LOW confidence; after timeout → SAFE_STOP (if moving unattended) or continue demo at low speed.
7. **Demo setup**: ArUco markers at the board corners and a textured backdrop; optional camera intrinsics calibration (checkerboard) or use the vendor/default intrinsics; fixed exposure/WB.

Stretch (only after the demo works): try RTAB-Map / ORB-SLAM3 on the Pi if FPS ≥ 8–10 at 640×480; otherwise keep the custom VIO.

### 4.2 Tile candidates (`vision.py`)

- Ground-plane ROI ahead of the robot; optional perspective warp (bird's-eye) using the calibrated camera pose.
- Cues: tile seams/edges (Hough/contours), local contrast/outliers vs neighbouring tiles, raised-edge shadows; optional ArUco/tile-grid detection on the demo board yielding each tile's centre in robot frame → convert to world frame with SLAM pose.
- Conservative threshold `TILE_CONFIDENCE`; debounce over N frames; emit `TileCandidate(world_xy, robot_xy, score, cue, timestamp)`.
- In demo mode, candidates can come from the known tile schedule (tile 1/2/3 positions) triggered when the pose crosses a line ahead — reliable demo, same downstream press pipeline.
- The verdict for hidden instability ALWAYS comes from the press test; vision only proposes candidates + supports visible defects.

### 4.3 Press test (`press_test.py`)

1. Record current pose `(x, y, yaw)` and last vision flag as `scan_height_mm` if available (else 0).
2. Lower the press arm using the bus servo: torque-limited move to the test position; wait `PRESS_SETTLE_S`, then sample servo position + load for `PRESS_DWELL_S` at ~50 Hz.
3. `travel_mm = (pos_final - pos_surface) * MM_PER_COUNT`; record peak-to-peak travel and load drop; retract arm home.
4. `movement_mm = travel_mm - expected_surface_offset_mm`; `rocking_mm = p2p(travel)`.
5. Feed `(visible_height_mm, movement_mm, rocking_mm, vision_score)` to classifier.

Bus-servo calibration (`calibration.py`): read position/load packets; home position; counts per mm (move a known 10 mm and measure); firm-tile travel reference; loose-tile travel reference; torque limit chosen so a firm tile does not trigger the servo's overload and the chassis does not tip.

### 4.4 Classifier (`classifier.py`)

Pure function, easy to unit test:

```python
def classify(height_mm, movement_mm, rocking_mm, cfg):
    if movement_mm >= cfg.LOOSE_MM or rocking_mm >= cfg.ROCK_MM or abs(height_mm) >= cfg.FIX_NOW_MM:
        return "fix_now"
    if abs(height_mm) >= cfg.FIX_SOON_MM or movement_mm >= cfg.WATCH_MOVE_MM:
        return "fix_soon"
    if abs(height_mm) >= cfg.WATCH_MM or rocking_mm >= cfg.WATCH_ROCK_MM:
        return "watch"
    return "ok"
```

Starting thresholds: `WATCH_MM = 3`, `FIX_SOON_MM = 5`, `FIX_NOW_MM = 8`, `LOOSE_MM = 3`, `WATCH_MOVE_MM = 1.5`, `ROCK_MM = 2`, `WATCH_ROCK_MM = 1` (all tuned from bench data; height_mm is 0 when no depth/height sensor — then movement decides).

### 4.5 Drive and navigation (`navigator.py`)

- No encoders in the parts list: timed moves with calibrated `m/s` per PWM plus IMU yaw hold; pose comes from SLAM when tracking and from dead reckoning otherwise.
- `drive(distance_m, speed_mps)` integrates elapsed time and checks SLAM/vision between control steps; stop promptly on candidate/obstacle/timeout.
- Mecanum mixing supports strafing later; for the demo use plain forward motion.
- Motor direction sign and left/right trim are calibration parameters.
- Stretch: wheel encoders on spare GPIOs for closed-loop distance.

### 4.6 Marker (`marker.py`)

Lower chalk servo (`MARK_DWELL_S`), dab (tiny creep or servo wiggle), raise. Optional red LED flash. Failure to move servo → log warning, continue.

### 4.7 Map and reporting (`map_store.py` + `report.py`)

Per-event JSONL, one object per tile tested:

```json
{"ts":"2026-12-29T10:44:12.310+08:00","run_id":"run_20261229_1040",
 "tile_index":3,"pose":{"x_m":0.82,"y_m":0.03,"yaw_deg":1.2,"confidence":"ok"},
 "vision_score":0.72,"candidate_cue":"edge+texture",
 "press_pos_counts":1234,"press_travel_mm":7.9,"movement_mm":3.4,"rocking_mm":1.2,
 "class":"fix_now","marked":true}
```

Run outputs under `runs/<run_id>/`:
- `events.jsonl` — one line per press test
- `map.json` — hazards `{x_m, y_m, class, tile_index}` + sparse landmark summary
- `summary.json` — counts per class, thresholds, calibration snapshot, duration, SLAM health (tracking %, mean inliers, FPS)
- `map.png` / `events.csv` — 2D hazard map + CSV via `tileguard-report`
- Optional local HTML status page for the QR-code demo (stretch)

## 5. Programs on the device

| Command | Purpose | Notes |
|---|---|---|
| `tileguard-selfcheck` | Bring-up: I2C scan (0x68 MPU6050), raw accel/gyro read, camera capture, SLAM smoke test (feature count/FPS), each motor forward/back briefly (wheels raised or low PWM), bus-servo scan + position/load read + sweep, TFT fill, LED colours | Prints PASS/FAIL per block; exits non-zero on failure |
| `tileguard-calibrate` | Guided calibration: gyro bias + pitch/roll zero, camera intrinsics/check + demo-board feature test, bus-servo home/scale/firm/loose travel, motor trims, speed; writes `calibration.json` | Interactive prompts; `--quick` uses current sensors only |
| `tileguard-run --length 1.5 --speed 0.12` | One mission on the pavement strip | Writes `runs/<run_id>/events.jsonl` + `map.json` + summary |
| `tileguard-demo` | Scripted 3-tile demo: firm passage, raised mark, loose press reveal; prints PASS/FAIL table + map | Uses real pipeline where possible; `--mock` for rehearsal |
| `tileguard-sim --profile demo` | Full mock run without hardware (synthetic frames + tile profile + fake SLAM pose) | Used in pytest and on a laptop |
| `tileguard-report [run_id]` | JSONL → CSV + map PNG/HTML | Optional local HTTP server for demo QR |
| `tileguard-teleop` | Manual drive for positioning / recovery | Optional; arrow keys or TFT buttons |

Suggested deployment: copy `software/` to `/home/pi/tileguard`, create `.venv`, install package (`pip install -e .`), run manually for demos. Optional `systemd/tileguard.service` only for the local status page; do not autostart motion on boot (require explicit start).

## 6. Calibration file (`calibration.json`)

```json
{
  "version": 1,
  "units": "mm",
  "imu": {"pitch_zero_deg": 0.3, "roll_zero_deg": -0.1,
          "gyro_bias_dps": [0.12, -0.08, 0.05]},
  "camera": {"index": 0, "width": 640, "height": 480, "fps": 15,
             "fx": 615.0, "fy": 615.0, "cx": 320.0, "cy": 240.0,
             "dist": [0.0, 0.0, 0.0, 0.0, 0.0]},
  "press": {"servo_id": 1, "home_pos": 120, "surface_pos": 900,
            "mm_per_count": 0.021, "torque_limit": 300,
            "firm_travel_mm": 8.2, "loose_travel_mm": 12.4},
  "drive": {"speed_mps": 0.12, "left_trim": 1.0, "right_trim": 1.0},
  "thresholds": {"WATCH_MM": 3.0, "FIX_SOON_MM": 5.0, "FIX_NOW_MM": 8.0,
                 "LOOSE_MM": 3.0, "WATCH_MOVE_MM": 1.5,
                 "ROCK_MM": 2.0, "WATCH_ROCK_MM": 1.0,
                 "TILE_CONFIDENCE": 0.6}
}
```

`config.py` loads this file at start; missing calibration → refuse to run mission unless `--mock` or `--quick`.

## 7. On-device UI

- **TFT screens**: boot/calibration status → idle ("TileGuard ready") → scanning (SLAM pose confidence + camera candidate indicator) → pressing (servo travel bar) → result (class colour + tile index) → finish summary + mini map. Draw with Pillow to an RGB image buffer.
- **LED states**: blue idle, green scanning/tracking, amber pressing, flashing red hazard found, solid red fault/low SLAM confidence.
- **Buttons**: optional start/stop on spare GPIO (not wired in the base map).

## 8. Testing plan

1. **Unit tests (mock, no hardware)**: classifier boundary cases; vision candidate debounce on synthetic frames; SLAM pose update on synthetic feature tracks; press-test servo packet mock; report round-trip; state-machine transitions with a fake HAL.
2. **`tileguard-selfcheck` on the bench** before any floor motion: I2C address 0x68 found; raw accel/gyro readings change when tilted; camera captures; feature tracker finds enough features and FPS; each wheel direction; servo ID/position/load; TFT/LED; press arm travel.
3. **Bench calibration** per DESIGN.md §5; save calibration; test SLAM pose by pushing the robot by hand ~0.5 m and watching `(x, y)` update in the right direction.
4. **Demo acceptance** (3 consecutive runs on the 3-tile board):
   - firm tile → no flag/no mark (or press returns ok)
   - raised tile → vision/candidate triggers stop, mark, class fix_soon/fix_now
   - flat loose tile → press triggers, class fix_now, mark
   - no false positive on the firm tile; hazard points land at the right tile on the map; cycle (stop → press → mark → resume) < 5 s
5. **Failure-path checks**: unplug I2C (IMU) or camera → motors stop, LED red, error on TFT; kill SLAM → fallback dead reckoning or safe stop.

## 9. Setup notes (Pi)

```bash
# one-time: raspi-config → Interface Options
#   I2C = on, SPI = on, Serial Port = on (hardware), Serial Console = off, Camera = enabled
sudo usermod -aG i2c,spi,gpio,dialout,video pi
python3 -m venv .venv && . .venv/bin/activate
pip install -e software
tileguard-selfcheck
tileguard-sim --profile demo      # verify logic before touching hardware
tileguard-calibrate
tileguard-demo
```

MPU6050 clone notes: address 0x68 with AD0→GND; do not rely on the DMP or on `WHO_AM_I` beyond a loose check; configure the low-pass filter and sample rate manually; expect some clones to need a slower I2C clock (100 kHz) and decoupling on 3V3.

Camera notes: CSI cameras use `picamera2` (Raspberry Pi OS); USB cameras use OpenCV/V4L2 index. Fix exposure/WB before calibration; ensure the mount is rigid relative to the IMU.

## 10. Stretch goals (only after the demo wins)

- Wheel encoders for closed-loop distance and accurate pose scale.
- Loop closure / keyframe relocalization; try RTAB-Map/ORB-SLAM3 if CPU allows.
- Depth camera / lidar upgrade for dense geometry alongside SLAM.
- Local web dashboard (Flask on the Pi, port 8080) showing the latest hazard map; QR code on the poster links to it while the Pi is on the same hotspot.
- Repeat-pass diff to show which tiles are getting worse.
