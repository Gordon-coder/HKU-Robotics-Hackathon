# TileGuard — 45-second demo script

Hi, we're Team 26 and this is TileGuard — a night-patrol robot that finds loose
pavement tiles before someone trips on them.

Today, checking sidewalks means inspectors walking routes, tapping tiles by hand.
It's slow, inconsistent, and problems get fixed only after a complaint. TileGuard
automates that loop. It patrols at night with a camera and IMU, building a map of
every tile as it goes. When it reaches a suspect tile, it presses down with a
servo probe and measures the displacement — so instead of "looks loose", we get
an objective reading. Faults are chalk-marked on the spot, and every result is
logged into a condition map that tells the city which tiles to repair first.

This prototype is built on an ESP32-S3: two DRV8833 H-bridge drivers control the
four DC gear motors on the mecanum chassis, an MPU6050 tracks heading and tilt,
and a serial bus servo provides the press-test displacement feedback, returning
position and load readings so the test is measured rather than guessed. A small
TFT shows status on the robot itself, and a Bluetooth dashboard streams live
telemetry — including the tilt view and IMU readings — and lets us drive, test
and calibrate each wheel wirelessly from a laptop.

The goal is simple: safer pavements, lower inspection cost, and repair data the
city can actually act on. That's TileGuard.

## 30-second cut

We're Team 26, and TileGuard is a night-patrol robot that finds loose paving
tiles. It drives a route using camera and IMU mapping, then presses suspect
tiles with a servo probe to measure displacement instead of relying on guesswork.
Faults are chalk-marked and logged into a condition map so the city knows what to
fix first. Our prototype runs on an ESP32-S3 with 360-degree servo wheels, an
MPU6050, and a Bluetooth dashboard showing live status and control. Safer
sidewalks, cheaper inspection, actionable data — that's TileGuard.
