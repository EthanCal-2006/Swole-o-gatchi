# Firmware Hardening + Calibration Button Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Move every decision of the ESP32 firmware into a PC-tested library, add a 5 s-hold calibration button on GPIO23, and run absurd-movement auto-stop on the device — without changing rep counts or grades.

**Architecture:** `lib/SwoleApp` is one state machine (idle, serial recording, app stages, calibration) that takes button/command/sample inputs and talks out only through a `Sink` (serial lines, save/erase calibration) and a pure `ledOn(ms)`. `lib/AnomalyMonitor` is a C++ port of `tools/swole/anomaly.py`. `src/main.cpp` shrinks to I2C, two buttons, LED pin, NVS, Serial and the 200 Hz scheduler.

**Tech Stack:** C++17 (native) / Arduino-ESP32, PlatformIO, Unity tests (`pio test -e native`).

**Spec:** `docs/superpowers/specs/2026-11-20-firmware-hardening-design.md`

PlatformIO is not on PATH in Git Bash: use `~/.platformio/penv/Scripts/pio.exe`. Board on COM7; a VS Code serial monitor holding COM7 makes uploads fail — ask the user to close it.

## Global Constraints

- Rep counts and grades on every existing recording stay **identical**; `test/test_rep_tracker` must pass unchanged in behaviour. `RepTracker.h` and `RepScorer.h` are not modified.
- Serial protocol unchanged: commands `r s i c x z`; `D,t_us,ax,ay,az,gx,gy,gz` lines (`%lu,%.4f x3,%.5f x3`); `# key=value` metadata (`# acc_cal_offset=`, `# acc_cal_scale=`, `# acc_cal=none ...`); `# CAL ...`, `# REC START`, `# REC STOP samples=N`, `# APP ...`, `# REF ...`, `# REP ...` lines keep today's exact text. New lines keep the `# APP` / `# CAL` prefixes.
- Buttons: main GPIO5, calibration GPIO23, both to GND with `INPUT_PULLUP`, 25 ms debounce. Main acts on press.
- Calibration hold: **5000 ms** continuous; fires the moment 5000 ms is reached while still held; release afterwards ignored; release before does nothing.
- Auto-stop defaults (verbatim from `anomaly.py`): free fall |a| < 2.0 m/s² for ≥ 0.2 s; tumble |ω| > 8.0 rad/s; tilt margin 45°, hold 1.0 s, learn 8.0 s, gravity window 0.5 s, envelope lag 2.0 s.
- No heap in firmware libraries (fixed arrays only). The `App` object holds the tracker and must be a global/static (DRAM is tight: tracker `BUF = 3000`).
- Calibration fallback `FALLBACK_B {0.45304, -0.16570, -1.96843}`, `FALLBACK_S {0.99813, 1.00480, 0.98694}` used only while the saved calibration is identity.
- Commits end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Don't push.

## Review Focus

1. **A calibration hold that spans a state change** (cal held from mid-set while the main button ends the set at 2 s) — the hold still fires at 5 s from whatever state it's in.
2. **`millis()` wraparound during a hold** — a hold started at `0xFFFFF000` must fire 5000 ms later (unsigned subtraction).
3. **Auto-stop must not run during calibration or recording** — flipping the sensor onto 6 faces looks exactly like "rolled over".
4. **Serial `c` while calibration is waiting** — starts the capture (same as a cal press) instead of refusing; `r` refuses while waiting/calibrating.
5. **Grade blinks never mask a state LED** — a grade blink pending when the set ends (or a hold fires) is dropped, so CAL WAITING's pattern shows immediately.

---

## File Structure

```
test/common/test_data.h                  Create: CSV loader, straightSet(), reptrack replay — shared by tests
test/test_rep_tracker/test_main.cpp      Modify: use test/common/test_data.h (no behaviour change)
lib/AnomalyMonitor/src/AnomalyMonitor.h  Create: port of tools/swole/anomaly.py
test/test_anomaly/test_main.cpp          Create
lib/SwoleApp/src/SwoleApp.h              Create: App, State, Sink
lib/SwoleApp/src/SwoleApp.cpp            Create
test/test_swole_app/test_main.cpp        Create
src/main.cpp                             Rewrite: hardware wiring only
README.md                                Modify: wiring + button flow
```

PlatformIO only treats `test/test_*` folders as suites, so `test/common/` is shared code; include it as `#include "../common/test_data.h"`.

---

### Task 1: Shared test data + AnomalyMonitor

**Files:**
- Create: `test/common/test_data.h`, `lib/AnomalyMonitor/src/AnomalyMonitor.h`, `test/test_anomaly/test_main.cpp`
- Modify: `test/test_rep_tracker/test_main.cpp`

**Interfaces:**
- Produces (`test_data.h`, namespace-free, all `static`/`inline`):
  - `struct Sample { float t, a[3], g[3]; };` — `a` calibrated with `CAL_B/CAL_S`; also `float raw[3]` (uncalibrated, for feeding `App`)
  - `bool loadRecording(const char* name, std::vector<Sample>& out, float& tareStart)` — searches `tools/tests/data/`, `data/`, `../../tools/tests/data/` (moved from `test_rep_tracker`)
  - `std::vector<Sample> straightSet(bool startAtTop, int reps, float romM, float negS, float conS)` (moved verbatim)
  - `struct Replay { std::vector<reptrack::Rep> reps; float goT; reptrack::Tracker tr; }; Replay replayTracker(const std::vector<Sample>&, float tareStart)` (moved from `replay()`)
- Produces (`AnomalyMonitor.h`, namespace `anomaly`):
  ```cpp
  class AnomalyMonitor {
   public:
    float freeFallAcc = 2.0f, freeFallS = 0.2f, tumbleRadS = 8.0f, tiltMarginDeg = 45.0f,
          tiltHoldS = 1.0f, learnS = 8.0f, gravityWindowS = 0.5f, envLagS = 2.0f;
    void reset();
    bool update(float t, const float acc[3], const float gyr[3]);  // true only on the triggering sample
    bool triggered() const;
    float onsetT() const;
    const char* reason() const;   // "" until triggered
  };
  ```

- [ ] **Step 1: Move the loader, `straightSet`, and `replay` into `test/common/test_data.h`; make `test_rep_tracker` include it.** Pure move; the only addition is `Sample::raw`.

- [ ] **Step 2: Run** `pio test -e native -f test_rep_tracker -v`. Expected: PASS, same rep counts printed as before (touch_and_go 11±1, shaky 11, overshoot 12±1, calibrated_rest 10, test_05 11, test_06 14, both straight sets 6).

- [ ] **Step 3: Write the failing tests** in `test/test_anomaly/test_main.cpp` (helpers append samples at 200 Hz continuing `t`):

```cpp
void test_real_sets_never_trigger();      // every tools/tests/data/*.csv + data/test_05,06 (skip missing):
                                          // feed calibrated a from tareStart + 3 s; TEST_ASSERT_FALSE(mon.triggered()) (print reason on fail)
void test_straight_sets_never_trigger();  // straightSet(true/false, 6, 0.40, 2.0, 1.0) from t = 3 s: not triggered
void test_drop_stops_at_the_drop();       // straightSet(false,5,...) + 0.3 s fall (acc noise sd 0.2, gyr {0.5,0.2,0.1})
                                          // + 4 samples acc {25,12,30} gyr {3,1,0.5} + 3 s rest acc {9.81,0,0}
                                          // -> triggered, strstr(reason,"free fall"), |onsetT - t_drop| < 0.05
void test_tumble_stops();                 // + 0.2 s acc {0,0,9.81} gyr {9,3,1} -> strstr(reason,"rotating")
void test_press_rolling_onto_its_side_stops(); // straightSet(true,6,...) + 1 s roll: acc {9.81 sin a, 0, 9.81 cos a},
                                          // a 0..pi/2, gyr {0, pi/2, 0}; + 3 s rest {9.81,0,0}
                                          // -> strstr(reason,"tilted"), t_roll < onsetT < t_roll + 1.5
void test_triggers_once_then_resets();    // after a trigger update() returns false; reset() -> triggered() false
```

- [ ] **Step 4: Run** `pio test -e native -f test_anomaly -v`. Expected: compile FAIL (`AnomalyMonitor.h` missing).

- [ ] **Step 5: Implement `AnomalyMonitor`** — same algorithm as `tools/swole/anomaly.py`, line for line. The two deques become ring buffers: gravity window `(t, acc[3])` capacity 128 with a running sum; recent-tilt queue `(t, tilt)` capacity 512; on overflow drop the oldest (folding it into the envelope for the tilt queue). Reason strings use the Python formats via `snprintf` into `char[112]`: `"free fall for %.2f s (weight dropped?)"`, `"rotating at %.0f deg/s (weight tumbling?)"`, `"tilted %.0f deg from the start, beyond the %.0f deg seen during the set (weight set down or flipped?)"`.

- [ ] **Step 6: Run** `pio test -e native -v`. Expected: all suites PASS. If a real recording triggers, run `tools/tests/test_anomaly.py` on it before changing any threshold — the port must match Python, not be tuned.

- [ ] **Step 7: Commit** — `git add test/common lib/AnomalyMonitor test/test_anomaly test/test_rep_tracker && git commit -m "Port auto-stop (AnomalyMonitor) to C++; share test data helpers"`

---

### Task 2: SwoleApp — today's behaviour behind a testable interface

**Files:**
- Create: `lib/SwoleApp/src/SwoleApp.h`, `lib/SwoleApp/src/SwoleApp.cpp`, `test/test_swole_app/test_main.cpp`

**Interfaces:**
- Consumes: `reptrack::TareCheck`, `reptrack::Tracker`, `swole::referenceCalibration/scoreRep/gradeName`, `imucal::StillWindow/FaceSet/fitAccelCal/plausible/AccelCal`; `test_data.h` from Task 1.
- Produces (namespace `swoleapp`):
  ```cpp
  enum class State { Idle, Recording, Tare, Reference, Waiting, Set, CalWaiting, Calibrating };
  struct Sink {
    virtual void line(const char* text) = 0;               // one line, no trailing newline
    virtual void saveCal(const imucal::AccelCal& c) = 0;
    virtual void eraseCal() = 0;
    virtual ~Sink() = default;
  };
  class App {
   public:
    void begin(Sink& sink, const imucal::AccelCal& saved);
    void mainButton(uint32_t ms);
    void calButton(bool down, uint32_t ms);                // Task 3
    void tick(uint32_t ms);                                // Task 3
    void command(char c, uint32_t ms);                     // r s i c x z
    void sample(uint32_t us, const float rawAcc[3], const float gyr[3]);
    bool sampling() const;                                 // false in Idle and CalWaiting
    bool ledOn(uint32_t ms) const;
    State state() const;
    const imucal::AccelCal& calibration() const;           // the saved one (identity if none)
  };
  ```

Behaviour to move from `src/main.cpp` with today's exact serial text: recording (`r`/`s`, `D,` lines from `accelCal.apply`, `# REC START` + cal + columns, `# REC STOP samples=N`); serial calibration (`c` → Calibrating from Idle/Recording, `x` abort, `z` erase, face capture/fit/reject messages, `saveCal` via sink, always ends in Idle); `i` prints the cal lines and the `# commands:` line (main.cpp prints chip/config/format/temp lines before calling it); app stages and `onRep` reference/scoring logic; LED patterns. Busy refusals keep today's text. The calibrated-accel fallback lives here.

LED table for `ledOn(ms)`: grade blinks (GOOD 1×800/300, DECENT 2×200/200, BAD 3×90/110) override; Idle `ms%2000 < 150`; Recording on; Tare `ms%200 < 100`; Reference on; Waiting double blink (`ph<100 || 250≤ph<350`, period 1500); Set off; Calibrating `(ms/250)%2`; CalWaiting triple blink (`ph<100 || 250≤ph<350 || 500≤ph<600`, period 1500). Entering any state other than Set clears pending grade blinks (Review Focus 5).

- [ ] **Step 1: Write the failing tests** (fake `Sink` records lines and `saveCal` calls; `App` is `static`):

```cpp
void test_main_press_from_idle_starts_tare();          // state()==Tare, a line starts with "# APP START"
void test_three_still_seconds_finish_tare();           // 3.2 s of still raw samples -> state()==Reference
void test_main_press_in_tare_or_reference_cancels();   // -> Idle, line "# APP END (cancelled)"
void test_replay_matches_tracker_grades();             // real_curl_calibrated_rest.csv: mainButton at tareStart,
    // feed Sample::raw, press main as soon as state()==Waiting; count "# REF" == 5, "# REP" lines ==
    // replayTracker(...).reps.size() - 5, and each REP line's grade == scoreRep on that tracker rep vs
    // referenceCalibration of its first 5
void test_record_streams_D_lines();                    // command('r'), 3 samples -> 3 lines "D,<us>,..." then 's' ->
    // "# REC STOP samples=3"
void test_serial_c_calibrates_and_returns_to_idle();   // command('c'), feed 6 synthetic faces -> saveCal once,
    // plausible values, state()==Idle, line "# CAL DONE (saved to flash)"
void test_led_patterns();                              // per state: ledOn at chosen ms matches the table above
```

Synthetic faces (reuse `test_imu_cal`'s model: `raw = truth / TS + TB` with `TB {0.12,-0.30,-1.10}`, `TS {1.02,0.97,1.15}`): per face 1.0 s of movement (alternate ±1.0 m/s² on every axis) then 2.0 s still with noise sd 0.01.

- [ ] **Step 2: Run** `pio test -e native -f test_swole_app -v`. Expected: compile FAIL.

- [ ] **Step 3: Implement `App`** (Task 3's `calButton`/`tick` can be empty stubs; auto-stop comes in Task 4). Format with `snprintf` into a `char[160]` member and call `sink.line`. App time `t = (us - appStartUs) * 1e-6f`; LED/blink time from `us / 1000` in `sample()` and the `ms` arguments.

- [ ] **Step 4: Run** `pio test -e native -v`. Expected: all suites PASS.

- [ ] **Step 5: Commit** — `git commit -m "SwoleApp: firmware state machine as a tested library"`

---

### Task 3: Calibration button (5 s hold, any time)

**Files:** Modify `lib/SwoleApp/src/SwoleApp.{h,cpp}`, `test/test_swole_app/test_main.cpp`

**Interfaces:** Implements `calButton(bool down, uint32_t ms)` (debounced level changes) and `tick(uint32_t ms)` (called every loop; lets a hold fire while held). Consumes Task 2's `App`.

Behaviour (spec, "Button flow"): hold fires at `ms - pressStartMs >= 5000` (unsigned). On firing, leave the current state: Set → summary line first (`# APP SUMMARY: ...` as today) then `# APP END (calibration)`; Tare/Reference/Waiting → `# APP END (calibration)`; Recording → `# REC STOP samples=N`; Idle → nothing; CalWaiting/Calibrating → hold ignored. Then State `CalWaiting` and a line `# CAL READY: press the calibration button to start, main button to cancel`. In CalWaiting a cal press-down (or serial `c`) starts Calibrating with the same start text as serial `c`; main press or `x` in CalWaiting/Calibrating → `# CAL ABORTED`, Idle, no `saveCal`. Success/rejection → Idle. A cal press anywhere else does nothing.

- [ ] **Step 1: Write the failing tests:**

```cpp
void test_short_hold_does_nothing_anywhere();      // for Idle, Tare, Reference, Waiting, Set, Recording:
                                                   // down, tick(+4900), up -> state unchanged, no new lines
void test_hold_from_each_state_enters_cal_waiting(); // Idle/Tare/Reference/Waiting: tick(+5000) while held -> CalWaiting
                                                   // before release; release -> still CalWaiting
void test_hold_mid_set_prints_summary_first();     // "# APP SUMMARY" line precedes "# CAL READY"
void test_hold_while_recording_stops_recording();  // "# REC STOP samples=" then CalWaiting
void test_hold_while_calibrating_is_ignored();     // Calibrating stays Calibrating
void test_cal_waiting_main_press_cancels();        // -> Idle, saveCal count 0
void test_button_calibration_saves_and_returns_to_idle(); // hold, press, 6 faces -> saveCal 1, Idle,
                                                   // calibration() == saved values
void test_rejected_fit_keeps_old_calibration();    // faces with TS {2.0,2.0,2.0} -> "# CAL REJECTED", saveCal 0,
                                                   // calibration() unchanged, Idle
void test_hold_spanning_a_state_change_still_fires(); // Review Focus 1: hold starts in Set, main at +2000 ends set,
                                                   // tick(+5000) -> CalWaiting
void test_hold_survives_millis_wraparound();       // Review Focus 2: down at 0xFFFFF000, tick(0xFFFFF000+5000) fires
void test_serial_c_in_cal_waiting_starts_capture(); // Review Focus 4: -> Calibrating; 'r' there -> busy line, unchanged
```

- [ ] **Step 2: Run** `pio test -e native -f test_swole_app -v`. Expected: the new tests FAIL.
- [ ] **Step 3: Implement** `calButton`/`tick` and the CalWaiting transitions.
- [ ] **Step 4: Run** `pio test -e native -v`. Expected: all PASS.
- [ ] **Step 5: Commit** — `git commit -m "Calibration button: 5 s hold enters calibration from any state"`

---

### Task 4: Auto-stop in the app

**Files:** Modify `lib/SwoleApp/src/SwoleApp.{h,cpp}`, `test/test_swole_app/test_main.cpp`

**Interfaces:** Consumes `anomaly::AnomalyMonitor` (Task 1). No public API change.

Behaviour: `reset()` when tare finishes; `update(t, calibratedAcc, gyr)` on every sample in Reference, Waiting, Set only. On trigger: in Set print the summary first; then `# APP AUTO-STOP: <reason>`, `# APP END (auto-stop)`, Idle; LED: 1 s of `ms%100 < 50` from the trigger, then the idle heartbeat.

- [ ] **Step 1: Write the failing tests:**

```cpp
void test_drop_mid_set_auto_stops();           // replay real_curl_calibrated_rest.csv into Set (saved cal identity,
                                               // so the fallback applies), then append the Task 1 drop sequence
                                               // converted to raw with raw = truth / FALLBACK_S + FALLBACK_B
                                               // -> summary line, then "# APP AUTO-STOP: free fall", state Idle
void test_real_set_does_not_auto_stop();       // the full replay from Task 2 contains no "AUTO-STOP"
void test_calibration_never_auto_stops();      // Review Focus 3: button calibration with 6 face flips -> no "AUTO-STOP"
void test_recording_never_auto_stops();        // 'r' + the drop sequence -> still Recording
void test_auto_stop_led();                     // ledOn fast-blinks for 1 s after the trigger, then heartbeat
```

- [ ] **Step 2: Run** `pio test -e native -f test_swole_app -v`. Expected: new tests FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `pio test -e native -v`. Expected: all PASS.
- [ ] **Step 5: Commit** — `git commit -m "Auto-stop on the device during reference, waiting and set"`

---

### Task 5: Thin `main.cpp`, README, flash

**Files:** Rewrite `src/main.cpp`; modify `README.md`.

**Interfaces:** Consumes `swoleapp::App` / `Sink`. `main.cpp` keeps: pin constants (`PIN_SDA 21`, `PIN_SCL 22`, `PIN_LED 2`, `PIN_BTN 5`, `PIN_CAL 23`), MPU-6050 register setup and `readImu`, `chipName`, NVS `loadCal/saveCal/eraseCal` (namespace `"imucal"`, `CAL_MAGIC 0x53574331`), Serial at 921600, the 200 Hz scheduler with resync, a `SerialSink : swoleapp::Sink`, two debounced buttons (main press → `mainButton`; cal level change → `calButton`), `app.tick(millis())` and `digitalWrite(PIN_LED, app.ledOn(millis()))` every loop, `i` printing chip/config/format/temp lines then `app.command('i')`. The header comment documents both buttons and the flow. `static swoleapp::App app;` at file scope.

- [ ] **Step 1: Rewrite `src/main.cpp`.**
- [ ] **Step 2: Run** `pio run -e esp32dev`. Expected: SUCCESS; RAM within a few KB of today's 108956 bytes (33.3%).
- [ ] **Step 3: Run** `pio test -e native -v`. Expected: all PASS.
- [ ] **Step 4: Update `README.md`:** project layout (new libs/tests); wiring table gains `Main button | GPIO5 <-> GND` and `Calibration button | GPIO23 <-> GND (diagonal prongs)`; a "Using the device" section with the spec's button-flow diagram, LED table and the 5 s hold; mention on-device auto-stop.
- [ ] **Step 5: Commit** — `git commit -m "Thin main.cpp over SwoleApp; document both buttons"`
- [ ] **Step 6: Flash** (user closes the serial monitor first): `pio run -e esp32dev -t upload --upload-port COM7`. Expected: SUCCESS. This replaces the throwaway button-test firmware.
- [ ] **Step 7: Hardware check with the user** (spec "Hardware check"): a full set works as before; a 5 s cal hold → calibration → `i` shows the new values, still there after a reboot; a quick cal tap mid-set does nothing; a 5 s hold mid-set prints the summary then calibration waits; a dumbbell dropped onto a cushion mid-set auto-stops. Report results as observed.
