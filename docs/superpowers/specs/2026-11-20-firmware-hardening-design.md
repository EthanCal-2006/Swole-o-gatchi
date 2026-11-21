# Firmware hardening + calibration button — design

Date: 2026-11-20
Status: awaiting approval

## Intent

The on-device rep grader works the way the lifter wants ("it works just like I want
it to"), but it is a prototype bolted onto the PC logger firmware: one 519-line
`src/main.cpp`, a hardcoded calibration copied from the PC, auto-stop only in the PC
logger, and a button flow that can only be tested by pressing buttons on the board.
The goal is to turn it into real firmware **without changing how it behaves**, and to
add a second button that recalibrates the accelerometer on the device.

Why now: it's the base for everything next (the pet, feedback, wireless). Those
should land on code that is tested on the PC, not on a monolith.

## Goals

1. **Calibration button (new).** A second push button on **GPIO23** (to GND, internal
   pull-up). Pressing it **during the app's tare** enters calibration mode, which
   waits. Pressing it again starts a 6-face calibration that works exactly like the
   existing `c` serial command (rest the sensor on each of its 6 sides in any order;
   each is captured after 1 s of stillness). The result is fitted, checked, and saved
   to flash.
2. **On-board calibration replaces the PC values.** The saved calibration is used;
   the hardcoded `FALLBACK_B/S` values stay only as a fallback for a board where
   nothing has been saved yet (today's behaviour).
3. **Auto-stop on the device.** Port the PC logger's absurd-movement detection
   (`tools/swole/anomaly.py`: drop / tumble / rolled over) so it works without a PC.
4. **Restructure.** All app decisions move into a hardware-free library; `main.cpp`
   becomes thin hardware wiring.
5. **Tests on the PC** for the whole button/stage flow, the calibration path and
   auto-stop.
6. **README** documents wiring for both buttons and the full button flow.

## Non-goals

- How grades are shown to the lifter (still LED blinks + serial; separate decision).
- Touch-and-go presses with no pause (known tracking limit, unchanged).
- Pet, wireless, battery.
- Changes to rep detection or grading (`RepTracker`, `RepScorer` behaviour is frozen).

## Anti-goals (a failure even if it "works")

- Any change in rep counts or grades on the existing recordings. The existing
  `test_rep_tracker` results must be identical.
- A calibration that can be wiped by accident: a stray press mid-set must never start
  or change a calibration.
- Breaking the PC tools: `tools/logger.py` and `tools/calibrate_imu.py` must keep
  working against the serial protocol (`r s i c x z`, `D,...` lines, `# key=value`
  metadata, `# CAL ...` lines).

## Constraints

- ESP32 DevKit + MPU-6050, 200 Hz sampling, static DRAM is tight (the tracker's
  3000-sample buffers forced `BUF` down from 4000). Current build: RAM 33.3%.
  The app object holds the tracker and must stay a global (static memory).
- Buttons: GPIO5 (main) and GPIO23 (calibration), both to GND with `INPUT_PULLUP`.
  Neither is a problem at boot as long as GPIO5 isn't held during power-up.
- Native tests: PlatformIO `native` env, Unity, `test_build_src = no` — so anything
  tested must live in `lib/`.

## Approaches considered

1. **Move the app's decisions into a library; `main.cpp` is thin wiring.** *(picked)*
   Testable on the PC with fake button presses and real recordings; follows the
   project's existing pattern (ImuCal, RepTracker, RepScorer + native tests). Cost: a
   one-time restructure of `main.cpp`.
2. **Add everything to `main.cpp` as it is.** Fastest, but ~700 lines and the new
   paths are testable only by hand on the board.
3. **Many small modules behind interfaces** (buttons, LED, storage, sensor, app).
   More layers than a two-button, one-LED device needs, without tests option 1 can't
   already run.

The lifter picked **1**. For calibration they picked **one press starts the whole
6-face run** (over one press per face, which adds a step per face with no accuracy
gain because the press itself nudges the sensor).

## Behaviour

### Button flow (decided by the lifter)

```
IDLE ──main──► TARE (hold still 3 s; restarts if you move)
                ├─ main ─────────► cancel → IDLE                    (as now)
                ├─ 3 s still ────► REFERENCE (5 reps)               (as now)
                └─ cal ──────────► CAL WAITING
                                     ├─ cal ──► CALIBRATING (6 faces, auto-capture)
                                     │            ├─ fit OK  → save to flash → TARE (restart)
                                     │            ├─ rejected → keep old cal  → TARE (restart)
                                     │            └─ main    → abort, no change → IDLE
                                     └─ main ─► cancel, no change → IDLE
REFERENCE ──main──► cancel → IDLE                                   (as now)
          ──5 agreeing reps──► WAITING
WAITING   ──main──► SET
SET       ──main──► summary → IDLE
```

- The calibration button does something **only in TARE and CAL WAITING / CALIBRATING
  as shown**. Everywhere else it is ignored (a one-line `#` serial note is fine).
- Both buttons act on press (25 ms debounce, as now). No holds.
- After calibration (success or rejection) tare restarts, now using the current
  calibration, because the lifter was in the middle of starting a set.
- A rejected fit prints the same reason the `c` command prints today and keeps the
  previous calibration.
- Face captures use **raw (uncalibrated)** accel, exactly as the `c` command does.
- Serial `x` during a button-started calibration aborts it like the main button does
  (no change, back to IDLE).

### Serial commands (unchanged)

`r s i c x z` behave exactly as today. `c` still runs the same calibration from idle
and returns to idle afterwards; `x` aborts either kind of calibration. While the app
is running, `r` and `c` refuse with the same "busy" message as today.

### LED

Existing patterns are unchanged. New:

| State        | Pattern |
|--------------|---------|
| CAL WAITING  | *builder's call* — distinct from every existing pattern (e.g. triple blink every 1.5 s) |
| CALIBRATING  | 250 ms toggle, as the `c` command does today |
| auto-stopped | *builder's call* — e.g. 1 s of rapid blinking, then the idle heartbeat |

### Auto-stop on the device

Port `AnomalyMonitor` with the same rules and defaults as `tools/swole/anomaly.py`:

| Trigger | Rule |
|---------|------|
| drop | \|a\| < 2 m/s² for ≥ 0.2 s |
| tumbling | \|ω\| > 8 rad/s |
| rolled over | gravity direction (0.5 s mean) tilted 45° beyond the envelope of tilts at least 2 s old, held 1 s, only after the first 8 s |

- Runs on calibrated accel from the moment tare finishes (REFERENCE, WAITING, SET) —
  the same span the PC logger checks ("after GO").
- On trigger: print `# APP AUTO-STOP: <reason>`; in SET print the summary first (reps
  graded so far stand); then go to IDLE.
- Memory: the 0.5 s gravity window (100 samples) and the 2 s tilt-lag queue are fixed
  ring buffers — no heap.

## Structure

```
lib/AnomalyMonitor/src/AnomalyMonitor.h   port of tools/swole/anomaly.py (pure C++)
lib/SwoleApp/src/SwoleApp.h(.cpp)         the state machine below (pure C++)
src/main.cpp                              I2C sensor, 2 buttons, LED pin, NVS, Serial
```

`SwoleApp` owns every mode (IDLE, RECORDING, CALIBRATING-from-serial, and the app
stages above), the tare check, tracker, reference/scoring, calibration capture and
fit (`imucal::StillWindow`, `FaceSet`, `fitAccelCal`, `plausible`), and the anomaly
monitor. It talks to the hardware only through inputs and a sink:

```cpp
namespace swoleapp {
struct Sink {                       // implemented by main.cpp (Serial/NVS) and by tests
  virtual void line(const char* text) = 0;              // one serial line, no newline
  virtual void saveCal(const imucal::AccelCal& c) = 0;  // persist to flash
  virtual void eraseCal() = 0;
};
class App {
 public:
  void begin(Sink& sink, const imucal::AccelCal& saved);
  void mainButton(uint32_t ms);
  void calButton(uint32_t ms);
  void command(char c, uint32_t ms);                    // r s i c x z
  void sample(uint32_t us, const float rawAcc[3], const float gyr[3]);
  bool sampling() const;                                // main.cpp reads the IMU only when true
  bool ledOn(uint32_t ms) const;                        // LED pattern as a pure function of time
};
}
```

The exact shape is the builder's call; the requirement is that **every decision is in
`lib/` and every hardware call is in `main.cpp`**. Sensor register setup, chip info
(`WHO_AM_I`, temperature) and the 200 Hz scheduler stay in `main.cpp`; `i` output that
needs those can be printed by `main.cpp` around the app's part.

## Tests (native)

- `test_rep_tracker`: unchanged and must still pass with identical results.
- `test_anomaly` (new): same cases as `tools/tests/test_anomaly.py` — a drop, a tumble,
  a roll-over each trigger with the right reason; every real recording in
  `tools/tests/data/` and the synthetic sets run through without triggering.
- `test_swole_app` (new), with a fake sink and a fake clock:
  - main press from idle → TARE; still samples for 3 s → REFERENCE
  - main press in TARE / REFERENCE → IDLE
  - a real recording replayed through `App` gives the same reps and grades as
    `test_rep_tracker` (flow didn't change behaviour)
  - cal press in REFERENCE, WAITING, SET, IDLE → ignored, state unchanged
  - cal press in TARE → CAL WAITING; main press there → IDLE, nothing saved
  - cal, cal, then six synthetic still faces → `saveCal` called once with a plausible
    fit → back in TARE
  - an implausible set of faces → rejected, `saveCal` not called, previous calibration
    still in use → back in TARE
  - main press during CALIBRATING → IDLE, nothing saved
  - a synthetic drop during SET → summary + auto-stop line → IDLE
  - serial `c` from idle → calibrates → back to IDLE (not TARE)
  - LED: each state's pattern sampled at a few times matches the table

## Hardware check (manual, after flashing)

Short list for the lifter: wire GPIO23 button; a full set still works as before; a
calibration from tare saves (shown by `i`) and survives a reboot; a cal press mid-set
does nothing; dropping the dumbbell onto a cushion during a set auto-stops it.

## Left to the builder

- Exact `SwoleApp` API shape, file split, and whether `Sink` is virtual or a struct of
  callbacks.
- The two new LED patterns (must be distinct from existing ones).
- Wording of new serial lines, keeping the `# APP ...` / `# CAL ...` prefixes.
- How synthetic face poses are generated in tests.
