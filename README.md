# Swole-o-gatchi

A Tamagotchi you feed with good reps. An ESP32 + MPU-6050 (GY-521) clips onto the
weight, tracks its height, and grades every rep:

Each set starts with **5 reference reps**: solid, controlled, full range. They are
the *only* standard of quality - there are no fixed inch or second thresholds. From
them the analyzer takes:

* **range of motion** - the shortest reference *travel*: how far the weight moved from
  the top of a rep to its bottom. Each rep is judged only by its own travel, never by
  absolute height, so slow drift of the height track can't affect grades.
* **negative** - the shortest reference negative

| Grade  | Both measures (range, negative)            |
|--------|--------------------------------------------|
| GOOD   | matches the reference, within how much the reference reps themselves varied |
| DECENT | at least 75% of the reference              |
| BAD    | anything else                              |

Doing *more* than the reference (more travel, a slower negative) is never penalized.
A pause at the top is shown in the report but isn't required for any grade. A
reference rep that is more than 25% off the others is treated as a fluke and ignored
for that measure, so one sloppy reference rep can't lower the bar. The GOOD slack is never smaller than what the tracker can
resolve (0.5 in, 0.05 s) - that's sensor precision, not a quality standard.
Settings live in `tools/rules.json` (`decent_frac`, `ref_outlier_frac`, and the two
precision values).

## Project layout

```
src/main.cpp                 ESP32 firmware: hardware only (sensor, buttons, LED, flash, serial, Wi-Fi uploads)
src/oled.cpp                 128x64 OLED driver (what to show: SwoleApp::screen)
include/secrets.example.h    Wi-Fi settings template -> copy to include/secrets.h (gitignored)
lib/SwoleApp/                the device's state machine: stages, buttons, calibration, LED
lib/RepTracker/              on-device height tracking + rep detection
lib/RepScorer/               C++ grading rules
lib/AnomalyMonitor/          auto-stop on absurd movement (port of tools/swole/anomaly.py)
lib/ImuCal/                  6-face accelerometer calibration
test/                        C++ unit tests        ->  pio test -e native
tools/logger.py              records the ESP32 stream to data/<label>_NN.csv (USB)
tools/wifi_logger.py         saves every button session to data/<label>_NN.csv over Wi-Fi
tools/analyze.py             height track, rep detection, grades, plot
tools/swole/                 analysis library (orientation, ZUPT, reps, scorer, synthetic data)
tools/tests/                 Python tests          ->  python -m pytest tools/tests
tools/rules.json             grading rules
data/                        your recordings (+ plots)
```

## Wiring (GY-521 -> ESP32 DevKit)

| GY-521 | ESP32 |
|--------|-------|
| VCC    | 3V3   |
| GND    | GND   |
| SCL    | D22   |
| SDA    | D21   |

Leave AD0, XDA, XCL and INT unconnected.

Buttons (4-prong push buttons: use two **diagonal** prongs; GND can be shared with the
sensor):

| Button          | ESP32          | Job |
|-----------------|----------------|-----|
| start (white)   | GPIO23 <-> GND | start / end a session; hold 5 s to calibrate |
| set (red)       | GPIO5 <-> GND  | start / finish a set |

Don't hold the set button while powering up (GPIO5 is a boot strapping pin).

The on-board **BOOT** button works as the set button too. (Don't hold BOOT while
powering up or pressing EN: that puts the ESP32 into upload mode instead of starting
the firmware.)

Screen (optional): 0.96" 128x64 OLED, GME12864-11 / SSD1306, on its own I2C bus so
redrawing it never stalls the sensor:

| OLED | ESP32 |
|------|-------|
| VCC  | 3V3   |
| GND  | GND   |
| SCL  | D15   |
| SDA  | D4    |

It shows only what you need right now: a title, one big number and a hint.

| When | Screen |
|------|--------|
| idle | IDLE / press START |
| tare | HOLD STILL |
| reference reps | REF REPS, big 2/5 |
| ready | READY / press SET |
| set | last grade (GOOD / DECENT / BAD), big rep count, SET to finish |
| set finished | SET DONE, big rep count, G5 D2 B1 SET=next |
| calibrating | CALIBRATE, big 3/6 |
| auto-stop | STOPPED, with the reason |
| no sensor | NO SENSOR / check IMU wiring |

## Using the device (no PC needed)

```
IDLE ──start──► TARE: hold still 3 s (restarts if you move)
                 ├─ start ────► cancel → IDLE
                 └─ 3 s still ► REFERENCE: 5 solid, controlled reps
REFERENCE ──start──► cancel → IDLE
          ──5 agreeing reps──► WAITING
WAITING   ──set────► SET: every rep graded live
          ──start──► end the session → IDLE
SET       ──set────► summary → WAITING (press set again for the next set,
                                        same reference reps)

Anywhere: hold start 5 s ──► CALIBRATION WAITING
             ├─ start press ─► rest the sensor on each of its 6 sides, ~2 s each
             │                 → saved to flash (or rejected, old one kept) → IDLE
             └─ set ─────────► cancel, nothing changed → IDLE
```

A start press only counts if you let go within 1 s, and it's ignored during a set, so a
bump can't throw a set away. The set button does nothing outside WAITING and SET (it
prints a hint).

| LED                       | Meaning |
|---------------------------|---------|
| short blink every 2 s     | idle - press start |
| fast blink                | tare - hold still |
| solid                     | reference reps (or serial recording) |
| double blink              | ready - press set for a set (start ends the session) |
| dark                      | set running; after each rep: 1 long = GOOD, 2 = DECENT, 3 fast = BAD |
| triple blink              | calibration waiting - press start |
| 250 ms on/off             | calibrating - rest it on each side |
| 1 s of rapid blinking     | the set auto-stopped (see below) |

The calibration hold works from any state: a set in progress prints its summary first,
a serial recording is stopped. Letting go between 1 and 5 s does nothing. Every message
(reps, grades, summary) is also printed over USB serial.

Once tare finishes, the device also **stops the set by itself** on absurd movement:
the same drop / tumbling / rolled-over rules as the PC logger (see section 3). Reps graded
before that still count in the summary.

## 1. Flash the firmware

In VS Code: PlatformIO **Upload** (-> arrow in the bottom bar). Then open the serial
monitor (plug icon). You should see `# chip WHO_AM_I=0x68 (MPU-6050)` and `# READY`.
Type `r` to stream data, `s` to stop. Lying flat, `az` should read about 9.8.
**Close the serial monitor** before using the logger.

### Wireless uploads (optional)

The first upload must be over USB (the ESP32 can't be flashed wirelessly from scratch).
To upload over Wi-Fi after that:

1. Copy `include/secrets.example.h` to `include/secrets.h` and fill in your Wi-Fi name,
   password (2.4 GHz network) and an upload password. `secrets.h` is gitignored.
2. Upload once over USB. The serial monitor then shows
   `# WIFI connected, ip=...`.
3. From then on, with the board powered anywhere on the same network:
   ```
   $env:SWOLE_OTA_PASSWORD = "your-upload-password"     # PowerShell; once per terminal
   pio run -e ota -t upload
   ```
   If `swole-o-gatchi.local` isn't found, add `--upload-port <ip from step 2>`.
   Windows may ask to allow Python through the firewall the first time: allow it on
   private networks, or the upload stalls at "Waiting for device".

An upload stops whatever the device was doing, and it restarts when done. Without
`secrets.h` the firmware is USB-only, as before.

## 2. Install the Python tools (once)

```
pip install -r tools/requirements.txt
```

## 2b. Calibrate the accelerometer (once, ~2 minutes)

Many GY-521 boards don't read exactly 1 g at rest (this one reads ~8.0 m/s^2 instead
of 9.81). The analyzer rescales automatically, but a proper per-axis calibration is
better:

```
python tools/calibrate_imu.py
```

Rest the sensor on each of its 6 faces when asked. It saves `tools/imu_cal.json`, and
`analyze.py` uses it automatically from then on.

The device keeps its own calibration in flash: hold the start button 5 s (or send
`c` over serial) and rest it on each side. Until one is saved, the firmware uses the
calibration measured on the original board.

## 3. Record

```
python tools/logger.py --label curl_clean
```

1. Hold the weight still until the logger says GO (3 s). If the weight moves, the
   countdown restarts - a little shaking in place is fine.
2. **5 solid, controlled reference reps** (full range, controlled negative), then
   pause 2-3 s. The logger prompts you for these.
3. Your set.
4. Hold still 2 s **before** setting the weight down, then press **Enter** to stop
   (Ctrl+C also works, except in Git Bash - use `winpty python ...` there).

Recording **stops by itself** on absurd movement after GO, and the analyzer ignores
everything from that moment on:

| Trigger | Rule | Normal sets reach |
|---------|------|-------------------|
| drop | near-weightless (< 2 m/s^2) for 0.2 s - a 1 ft fall | 0.15 s |
| tumbling | rotating faster than ~460 deg/s | ~350 deg/s |
| rolled over | tilted 45 deg beyond anything earlier in the set, for 1 s | - (learned per set) |

Hard bumps (up to the sensor's 4 g limit) and brief weightless turnarounds happen in
normal sets, so they don't stop recording on their own. The tilt check needs the first
8 s of the set to learn how far your lift normally tilts.

Tips from real recordings:
* The first still must be truly still - rest the weight against your thigh or the bench.
* A brief pause at the bottom of each rep (even 0.1 s) gives the tracker a reset point.
* Anything after the last stop (e.g. dropping the dumbbell on the floor) is ignored.

Film the set next to a tape measure the first few times so you can check accuracy.

## 3b. Record button sessions over Wi-Fi (no cable)

With Wi-Fi set up (see "Wireless uploads"), the board can send each button session to
the PC while you lift. Leave this running:

```
python tools/wifi_logger.py --host 172.25.221.177 --label curl
```

Then use the buttons as usual. Every session, from the start press until it ends (start
press while ready, auto-stop or calibration hold), is saved as `data/curl_NN.csv`, with
all its sets, and analyzed right away: the grade table prints and the plot is saved next
to the CSV. Sessions cancelled before the tare finished aren't saved. The host is the IP
the board prints at startup. Use a normal terminal, not the PlatformIO one (its Python
lacks numpy).

The board only sends sensor data while a logger is connected. It keeps ~2.5 s of data
through a Wi-Fi hiccup; anything longer leaves a gap, and the CSV gets a
`# WARN stream dropped ...` line.

## 4. Analyze

```
python tools/analyze.py data/curl_clean_01.csv
python tools/analyze.py --demo          # synthetic set, no hardware needed
python tools/analyze.py data/old_01.csv --ref-reps 1    # older recordings: 1 calibration rep
```

The report lists the reference reps as `REF`, the reference range, and warnings if a
reference rep was ignored as a fluke. Each working rep's notes say which measure fell
short of the reference. The plot draws each rep's travel as a bar, labelled in inches.

Add `--debug` to see every candidate stop and why it was accepted or rejected.

Prints a per-rep table (grade, travel, how far short of the reference travel, stop
time, negative time, why it wasn't GOOD) and saves a plot next to the CSV.

## How height is measured

1. Gyro bias and gravity are measured during the still period at the start.
2. A Madgwick filter tracks orientation (accelerometer trusted only when still).
3. Acceleration is rotated to the world frame, gravity removed, and integrated.
4. **Zero-velocity updates:** wherever the weight is confirmed stopped, velocity is
   pinned to 0 and drift in between is removed. A quiet period only counts as a stop
   if speed is ~0 *and* the weight changes direction around it - a slow, steady
   negative also has almost no acceleration and must not be mistaken for a stop.
   **Touch-and-go reps** (no pause at all) are handled too: in a curl the forearm
   swings ~110 deg each way, and wherever that rotation reverses the weight is at the
   top or bottom with zero vertical speed. The gyro sees these turnarounds directly,
   so they are used as extra zero-velocity points. (Lifts that barely rotate, like a
   machine press, still need a brief pause at the bottom.)
5. Accelerometer bias is estimated from the stops (the weight rests in different
   orientations at the top and bottom) and removed in a second pass.

### Tested accuracy

On a real 25 lb dumbbell curl set the bottoms of all reps land within ~1 in of each
other and the curl travel reads ~21-24 in.

Synthetic sets (realistic MPU-6050 noise and bias, 16 in ROM, max height error):

| Negative | dumbbell (rotates a little) | machine / no rotation |
|----------|-----------------------------|-----------------------|
| 1-3 s    | < 1 in                      | < 1 in                |
| 4 s      | 2-4 in                      | fails                 |
| 5 s+     | fails                       | fails                 |

**Known limit:** an IMU can't tell a very slow, perfectly steady movement from standing
still. For slow (4 s+) negatives - especially on machines - add a VL53L1X
time-of-flight distance sensor for height and keep the IMU for timing.

## Troubleshooting

| Symptom | Cause / fix |
|---------|-------------|
| Height drifts far below 0 | Fixed Nov 2026 (see `tools/tests/test_real_world.py`). Run with `--debug`; if most stops say "moving (speed too high)", pause briefly at the bottom of each rep. |
| "no still period at the start" | Hold the weight completely still for 2-3 s before the first rep. |
| "accelerometer reads X at rest" | Run `tools/calibrate_imu.py`. |
| "hit its range limit" | The weight was set down hard - harmless if it happens after the set. |
| "ignored the last N s" | No stop after the final movement; hold still 2 s before setting the weight down. |
