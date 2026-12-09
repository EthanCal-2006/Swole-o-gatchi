// The firmware's state machine (buttons, serial commands, stages, calibration, LED),
// driven with fake button presses, a fake clock and real recordings.
//   pio test -e native -f test_swole_app -v
#include <string.h>
#include <unity.h>

#include <RepScorer.h>
#include <SwoleApp.h>
#include "../common/test_data.h"

using swoleapp::App;
using swoleapp::State;

struct FakeSink : swoleapp::Sink {
  std::vector<std::string> lines;
  int saves = 0, erases = 0;
  imucal::AccelCal saved;
  std::vector<std::string> rows;   // data lines streamed to a listening PC
  bool listening = false;
  void data(const char* text) override { rows.push_back(text); }
  bool wantsData() const override { return listening; }
  void line(const char* text) override { lines.push_back(text); }
  void saveCal(const imucal::AccelCal& c) override { saves++; saved = c; }
  void eraseCal() override { erases++; }
  bool has(const char* prefix) const {
    for (auto& l : lines) if (l.rfind(prefix, 0) == 0) return true;
    return false;
  }
  int count(const char* prefix) const {
    int n = 0;
    for (auto& l : lines) n += l.rfind(prefix, 0) == 0;
    return n;
  }
  int indexOf(const char* prefix) const {
    for (size_t i = 0; i < lines.size(); i++) if (lines[i].rfind(prefix, 0) == 0) return (int)i;
    return -1;
  }
};

static App app;            // holds the tracker's big buffers: keep it static
static FakeSink sink;
static uint32_t nowUs;     // fake clock

static uint32_t ms() { return nowUs / 1000; }

static void startFresh(const imucal::AccelCal& saved = imucal::AccelCal()) {
  sink = FakeSink();
  nowUs = 1000000;
  app.begin(sink, saved);
}

static void feed(const float raw[3], const float g[3]) {
  app.sample(nowUs, raw, g);
  nowUs += 5000;
}

static uint32_t seed = 1;
static float noise(float sd) {
  seed = seed * 1664525u + 1013904223u;
  return sd * (((seed >> 8) & 0xFFFF) / 32768.0f - 1.0f);
}

static void still(float seconds, float gx = 0, float gy = 0, float gz = 9.81f) {
  for (int i = 0; i < (int)(seconds * 200); i++) {
    const float a[3] = {gx + noise(0.01f), gy + noise(0.01f), gz + noise(0.01f)};
    const float g[3] = {noise(0.001f), noise(0.001f), noise(0.001f)};
    feed(a, g);
  }
}

// ---- synthetic 6-face calibration: raw = truth / TS + TB (as in test_imu_cal) ----
static const float TB[3] = {0.12f, -0.30f, -1.10f};
static const float TS_OK[3] = {1.02f, 0.97f, 1.15f};

static void faces(const float ts[3]) {
  for (int f = 0; f < 6; f++) {
    float truth[3] = {0, 0, 0};
    truth[f / 2] = (f % 2 ? -1.0f : 1.0f) * imucal::G;
    float raw[3];
    for (int i = 0; i < 3; i++) raw[i] = truth[i] / ts[i] + TB[i];
    for (int i = 0; i < 200; i++) {                      // 1 s of handling between faces
      const float s = (i % 2) ? 1.0f : -1.0f;
      const float a[3] = {raw[0] + s, raw[1] + s, raw[2] + s}, g[3] = {0.3f * s, 0, 0};
      feed(a, g);
    }
    still(2.0f, raw[0], raw[1], raw[2]);
  }
}

// A short press of the start button: released within 1 s.
static void startPress(uint32_t t = ms()) {
  app.startButton(true, t);
  app.startButton(false, t + 150);
}

void setUp() {}
void tearDown() {}

void test_start_press_from_idle_starts_tare() {
  startFresh();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  app.startButton(true, ms());
  TEST_ASSERT_EQUAL(State::Idle, app.state());    // fires on release: a calibration hold never starts it
  app.startButton(false, ms() + 150);
  TEST_ASSERT_EQUAL(State::Tare, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP START"));
}

void test_start_release_after_1s_does_nothing() {
  startFresh();
  app.startButton(true, ms());
  app.tick(ms() + 1500);
  app.startButton(false, ms() + 1500);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_FALSE(sink.has("# APP START"));
}

void test_three_still_seconds_finish_tare() {
  startFresh();
  startPress();
  still(2.5f);
  TEST_ASSERT_EQUAL(State::Tare, app.state());
  still(0.7f);
  TEST_ASSERT_EQUAL(State::Reference, app.state());
}

void test_start_press_in_tare_or_reference_cancels() {
  startFresh();
  startPress();
  startPress(ms() + 1000);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP END (cancelled)"));
  startPress(ms() + 2000);
  still(3.2f);
  TEST_ASSERT_EQUAL(State::Reference, app.state());
  startPress();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
}

// The set button only starts and finishes sets: elsewhere it explains and changes nothing.
void test_set_press_outside_a_set_only_hints() {
  const State states[] = {State::Idle, State::Tare, State::Reference};
  for (State s : states) {
    startFresh();
    if (s != State::Idle) startPress();
    if (s == State::Reference) still(3.2f);
    TEST_ASSERT_EQUAL(s, app.state());
    const size_t before = sink.lines.size();
    app.setButton(ms());
    TEST_ASSERT_EQUAL(s, app.state());
    TEST_ASSERT_EQUAL(before + 1, sink.lines.size());
    TEST_ASSERT_TRUE(sink.lines.back().rfind("# press the start button", 0) == 0 ||
                     sink.lines.back().rfind("# finish the reference reps", 0) == 0);
  }
}

// Grade token of "# REP n  GRADE ..."
static std::string repGrade(const std::string& line) {
  char g[16] = "";
  int n;
  sscanf(line.c_str(), "# REP %d %15s", &n, g);
  return g;
}

void test_replay_matches_tracker_grades() {
  std::vector<Sample> s;
  float tare = 0;
  if (!loadRecording("real_curl_calibrated_rest.csv", s, tare)) TEST_IGNORE_MESSAGE("recording not found");
  startFresh();                       // nothing saved: the fallback calibration (= CAL_B/CAL_S) applies
  bool started = false, pressed = false;
  for (auto& x : s) {
    nowUs = 1000000 + (uint32_t)(x.t * 1e6f);
    if (!started && x.t >= tare) { startPress(); started = true; }
    app.sample(nowUs, x.raw, x.g);
    if (!pressed && app.state() == State::Waiting) {
      const uint32_t base = (ms() / 1500 + 1) * 1500;     // double blink every 1.5 s
      TEST_ASSERT_TRUE(app.ledOn(base + 50));
      TEST_ASSERT_FALSE(app.ledOn(base + 150));
      TEST_ASSERT_TRUE(app.ledOn(base + 300));
      TEST_ASSERT_FALSE(app.ledOn(base + 800));
      app.setButton(ms());
      pressed = true;
      TEST_ASSERT_EQUAL(State::Set, app.state());
      TEST_ASSERT_FALSE(app.ledOn(ms() + 10));             // set: dark between grades
    }
  }
  Replay ref = replayTracker(s, tare);
  TEST_ASSERT_TRUE(ref.reps.size() > 5);
  swole::RepMetrics r5[5];
  for (int k = 0; k < 5; k++) r5[k] = swole::RepMetrics{ref.reps[k].travelM, 0, 0, ref.reps[k].negS};
  const swole::Calibration cal = swole::referenceCalibration(r5, 5);

  TEST_ASSERT_EQUAL_INT(5, sink.count("# REF "));
  std::vector<std::string> reps;
  for (auto& l : sink.lines) if (l.rfind("# REP ", 0) == 0) reps.push_back(l);
  TEST_ASSERT_EQUAL_INT((int)ref.reps.size() - 5, (int)reps.size());
  for (size_t k = 0; k < reps.size(); k++) {
    const reptrack::Rep& x = ref.reps[k + 5];
    const char* want = swole::gradeName(swole::scoreRep(swole::RepMetrics{x.travelM, 0, 0, x.negS}, cal).grade);
    printf("  %s\n", reps[k].c_str());
    TEST_ASSERT_EQUAL_STRING(want, repGrade(reps[k]).c_str());
  }
}

void test_record_streams_D_lines() {
  startFresh();
  app.command('r', ms());
  TEST_ASSERT_EQUAL(State::Recording, app.state());
  TEST_ASSERT_TRUE(sink.has("# REC START"));
  TEST_ASSERT_TRUE(sink.has("# columns: t_us,ax,ay,az,gx,gy,gz"));
  const float a[3] = {0.5f, -0.25f, 9.75f}, g[3] = {0.01f, 0.02f, 0.03f};
  const uint32_t first = nowUs;
  for (int i = 0; i < 3; i++) feed(a, g);
  TEST_ASSERT_EQUAL_INT(3, sink.count("D,"));
  char want[96];
  snprintf(want, sizeof want, "D,%lu,0.5000,-0.2500,9.7500,0.01000,0.02000,0.03000", (unsigned long)first);
  TEST_ASSERT_EQUAL_STRING(want, sink.lines[sink.indexOf("D,")].c_str());
  app.command('s', ms());
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# REC STOP samples=3"));
}

void test_serial_c_calibrates_and_returns_to_idle() {
  startFresh();
  app.command('c', ms());
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  faces(TS_OK);
  TEST_ASSERT_EQUAL_INT(1, sink.saves);
  for (int i = 0; i < 3; i++) {
    TEST_ASSERT_FLOAT_WITHIN(0.02f, TB[i], sink.saved.b[i]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, TS_OK[i], sink.saved.s[i]);
    TEST_ASSERT_EQUAL_FLOAT(sink.saved.b[i], app.calibration().b[i]);
  }
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_EQUAL_STRING("# CAL DONE (saved to flash)", sink.lines.back().c_str());
}

void test_led_patterns() {
  startFresh();
  TEST_ASSERT_TRUE(app.ledOn(4000 + 100));      // idle heartbeat: 150 ms every 2 s
  TEST_ASSERT_FALSE(app.ledOn(4000 + 500));
  startPress();                                 // tare: fast blink
  TEST_ASSERT_TRUE(app.ledOn(4000 + 50));
  TEST_ASSERT_FALSE(app.ledOn(4000 + 150));
  still(3.2f);                                  // reference: solid
  TEST_ASSERT_EQUAL(State::Reference, app.state());
  TEST_ASSERT_TRUE(app.ledOn(4000 + 150));
  TEST_ASSERT_TRUE(app.ledOn(4000 + 1700));
  startPress();                                 // cancel
  app.command('r', ms());                       // recording: solid
  TEST_ASSERT_TRUE(app.ledOn(4000 + 500));
  app.command('c', ms());                       // calibrating: 250 ms toggle
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  TEST_ASSERT_TRUE(app.ledOn(4000 + 100));
  TEST_ASSERT_FALSE(app.ledOn(4000 + 300));
}

// ---- calibration button: 5 s hold, any time ----------------------------------------

// Replays a real set to reach Waiting, or Set with 5 graded reps.
static bool replayTo(State target) {
  std::vector<Sample> s;
  float tare = 0;
  if (!loadRecording("real_curl_calibrated_rest.csv", s, tare)) return false;
  startFresh();
  bool started = false;
  for (auto& x : s) {
    nowUs = 1000000 + (uint32_t)(x.t * 1e6f);
    if (!started && x.t >= tare) { startPress(); started = true; }
    app.sample(nowUs, x.raw, x.g);
    if (app.state() == State::Waiting) {
      if (target == State::Waiting) return true;
      app.setButton(ms());
    }
  }
  nowUs += 5000;
  return app.state() == target;
}

static void reach(State s) {
  switch (s) {
    case State::Idle: startFresh(); break;
    case State::Tare: startFresh(); startPress(); break;
    case State::Reference: startFresh(); startPress(); still(3.2f); break;
    case State::Waiting:
    case State::Set: if (!replayTo(s)) TEST_IGNORE_MESSAGE("recording not found"); break;
    case State::Recording: startFresh(); app.command('r', ms()); break;
    default: break;
  }
  TEST_ASSERT_EQUAL(s, app.state());
}

static const char* stateName(State s) {
  static const char* n[] = {"Idle", "Recording", "Tare", "Reference", "Waiting", "Set", "CalWaiting", "Calibrating"};
  return n[(int)s];
}

void test_short_hold_does_nothing_anywhere() {
  const State states[] = {State::Idle, State::Tare, State::Reference, State::Waiting, State::Set, State::Recording};
  for (State s : states) {
    reach(s);
    const size_t before = sink.lines.size();
    const uint32_t t0 = ms();
    app.startButton(true, t0);
    for (uint32_t dt = 0; dt <= 4900; dt += 100) app.tick(t0 + dt);
    app.startButton(false, t0 + 4900);
    app.tick(t0 + 6000);
    TEST_ASSERT_EQUAL_MESSAGE(s, app.state(), stateName(s));
    TEST_ASSERT_EQUAL_MESSAGE(before, sink.lines.size(), stateName(s));
  }
}

// holds the calibration button until 5 s, checking it fires while still held
static void hold5(uint32_t t0) {
  app.startButton(true, t0);
  app.tick(t0 + 4999);
  TEST_ASSERT_NOT_EQUAL(State::CalWaiting, app.state());
  app.tick(t0 + 5000);
}

void test_hold_from_each_state_enters_cal_waiting() {
  const State states[] = {State::Idle, State::Tare, State::Reference, State::Waiting};
  for (State s : states) {
    reach(s);
    const uint32_t t0 = ms();
    hold5(t0);
    TEST_ASSERT_EQUAL_MESSAGE(State::CalWaiting, app.state(), stateName(s));
    TEST_ASSERT_TRUE(sink.has("# CAL READY"));
    if (s != State::Idle) TEST_ASSERT_TRUE_MESSAGE(sink.has("# APP END (calibration)"), stateName(s));
    app.startButton(false, t0 + 5300);              // letting go starts nothing
    app.tick(t0 + 6000);
    TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
    TEST_ASSERT_FALSE(app.sampling());
    const uint32_t base = (ms() / 1500 + 1) * 1500;   // triple blink
    TEST_ASSERT_TRUE(app.ledOn(base + 550));
    TEST_ASSERT_FALSE(app.ledOn(base + 700));
  }
}

void test_hold_mid_set_prints_summary_first() {
  reach(State::Set);
  hold5(ms());
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
  const int summary = sink.indexOf("# APP SUMMARY"), ready = sink.indexOf("# CAL READY");
  TEST_ASSERT_TRUE(summary >= 0);
  TEST_ASSERT_TRUE(summary < ready);
}

void test_hold_while_recording_stops_recording() {
  reach(State::Recording);
  still(0.01f);                                   // 2 samples
  hold5(ms());
  TEST_ASSERT_TRUE(sink.has("# REC STOP samples=2"));
  TEST_ASSERT_TRUE(sink.indexOf("# REC STOP") < sink.indexOf("# CAL READY"));
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
}

void test_hold_while_calibrating_is_ignored() {
  startFresh();
  app.command('c', ms());
  const size_t before = sink.lines.size();
  hold5(ms());
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  TEST_ASSERT_EQUAL(before, sink.lines.size());
}

void test_cal_waiting_main_press_cancels() {
  startFresh();
  hold5(ms());
  app.startButton(false, ms() + 5100);
  app.setButton(ms() + 6000);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# CAL ABORTED"));
  hold5(ms() + 7000);                             // serial 'x' cancels too
  app.command('x', ms() + 13000);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_EQUAL_INT(0, sink.saves);
}

void test_main_press_while_calibrating_aborts() {
  startFresh();
  hold5(ms());
  app.startButton(false, ms() + 5100);
  app.startButton(true, ms() + 6000);
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  still(1.5f);
  app.setButton(ms());
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# CAL ABORTED"));
  TEST_ASSERT_EQUAL_INT(0, sink.saves);
}

void test_button_calibration_saves_and_returns_to_idle() {
  startFresh();
  hold5(ms());
  app.startButton(false, ms() + 5100);
  app.startButton(true, ms() + 6000);               // the start press
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  TEST_ASSERT_TRUE(sink.has("# CAL START"));
  app.startButton(false, ms() + 6200);
  faces(TS_OK);
  TEST_ASSERT_EQUAL_INT(1, sink.saves);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  for (int i = 0; i < 3; i++) {
    TEST_ASSERT_FLOAT_WITHIN(0.02f, TB[i], app.calibration().b[i]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, TS_OK[i], app.calibration().s[i]);
  }
}

void test_rejected_fit_keeps_old_calibration() {
  imucal::AccelCal old;
  old.b[0] = 0.1f; old.b[1] = 0.2f; old.b[2] = 0.3f;
  startFresh(old);
  hold5(ms());
  app.startButton(false, ms() + 5100);
  app.startButton(true, ms() + 6000);
  app.startButton(false, ms() + 6200);
  const float tsBad[3] = {2.0f, 2.0f, 2.0f};
  faces(tsBad);
  TEST_ASSERT_TRUE(sink.has("# CAL REJECTED"));
  TEST_ASSERT_EQUAL_INT(0, sink.saves);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  for (int i = 0; i < 3; i++) {
    TEST_ASSERT_EQUAL_FLOAT(old.b[i], app.calibration().b[i]);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, app.calibration().s[i]);
  }
}

void test_hold_spanning_a_state_change_still_fires() {
  reach(State::Set);
  const uint32_t t0 = ms();
  app.startButton(true, t0);
  app.setButton(t0 + 2000);                      // set ends while the hold goes on
  TEST_ASSERT_EQUAL(State::Waiting, app.state());
  app.tick(t0 + 5000);
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
}

void test_hold_survives_millis_wraparound() {
  startFresh();
  const uint32_t t0 = 0xFFFFF000u;
  app.startButton(true, t0);
  app.tick(t0 + 4999u);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  app.tick(t0 + 5000u);                           // wraps past 0
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
}

void test_serial_c_in_cal_waiting_starts_capture() {
  startFresh();
  hold5(ms());
  app.startButton(false, ms() + 5100);
  app.command('r', ms() + 5500);
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
  TEST_ASSERT_TRUE(sink.has("# busy"));
  app.command('c', ms() + 6000);
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
}

// ---- sets: the set button starts and finishes them; the start button ends the session ----

void test_finishing_a_set_waits_for_the_next() {
  reach(State::Set);
  app.setButton(ms());
  TEST_ASSERT_EQUAL(State::Waiting, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP SUMMARY"));
  TEST_ASSERT_TRUE(sink.indexOf("# APP SUMMARY") < sink.indexOf("# APP SET DONE"));
  TEST_ASSERT_FALSE(sink.has("# APP END"));
  const int sets = sink.count("# APP SET: go!");
  app.setButton(ms() + 1000);                     // same reference, next set
  TEST_ASSERT_EQUAL(State::Set, app.state());
  TEST_ASSERT_EQUAL_INT(sets + 1, sink.count("# APP SET: go!"));
}

void test_start_press_while_waiting_ends_the_session() {
  reach(State::Waiting);
  startPress();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP END (session ended)"));
}

void test_start_press_mid_set_is_ignored() {
  reach(State::Set);
  const size_t before = sink.lines.size();
  startPress();
  TEST_ASSERT_EQUAL(State::Set, app.state());
  TEST_ASSERT_EQUAL(before + 1, sink.lines.size());
  TEST_ASSERT_TRUE(sink.lines.back().rfind("# finish the set with the set button", 0) == 0);
}

// ---- auto-stop ---------------------------------------------------------------------

// Feeds one calibrated sample as raw (the fallback calibration = CAL_B/CAL_S applies).
static void feedTrue(const float a[3], const float g[3]) {
  float raw[3];
  for (int i = 0; i < 3; i++) raw[i] = a[i] / CAL_S[i] + CAL_B[i];
  feed(raw, g);
}

// A dropped weight: 0.3 s of free fall, a hard landing, then resting on its side.
// Returns the ms at which the app left its state (0 if it never did).
static uint32_t drop() {
  const State before = app.state();
  uint32_t leftAt = 0;
  auto step = [&](const float a[3], const float g[3]) {
    feedTrue(a, g);
    if (!leftAt && app.state() != before) leftAt = ms();
  };
  for (int i = 0; i < 60; i++) {
    const float a[3] = {noise(0.2f), noise(0.2f), noise(0.2f)}, g[3] = {0.5f, 0.2f, 0.1f};
    step(a, g);
  }
  for (int i = 0; i < 4; i++) {
    const float a[3] = {25, 12, 30}, g[3] = {3, 1, 0.5f};
    step(a, g);
  }
  for (int i = 0; i < 600; i++) {
    const float a[3] = {9.81f + noise(0.03f), noise(0.03f), noise(0.03f)}, g[3] = {0, 0, 0};
    step(a, g);
  }
  return leftAt;
}

void test_drop_mid_set_auto_stops() {
  reach(State::Set);
  drop();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  const int summary = sink.indexOf("# APP SUMMARY"), stop = sink.indexOf("# APP AUTO-STOP: free fall");
  TEST_ASSERT_TRUE(summary >= 0);
  TEST_ASSERT_TRUE(stop > summary);
  TEST_ASSERT_TRUE(sink.has("# APP END (auto-stop)"));
}

void test_drop_during_reference_auto_stops() {
  reach(State::Reference);
  drop();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP AUTO-STOP: free fall"));
}

void test_real_set_does_not_auto_stop() {
  std::vector<Sample> s;
  float tare = 0;
  if (!loadRecording("real_curl_calibrated_rest.csv", s, tare)) TEST_IGNORE_MESSAGE("recording not found");
  replayTo(State::Set);
  TEST_ASSERT_FALSE(sink.has("# APP AUTO-STOP"));
  TEST_ASSERT_EQUAL(State::Set, app.state());
}

void test_calibration_never_auto_stops() {
  startFresh();
  hold5(ms());
  app.startButton(false, ms() + 5100);
  app.startButton(true, ms() + 6000);
  app.startButton(false, ms() + 6200);
  faces(TS_OK);
  TEST_ASSERT_FALSE(sink.has("# APP AUTO-STOP"));
  TEST_ASSERT_EQUAL_INT(1, sink.saves);
}

void test_recording_never_auto_stops() {
  reach(State::Recording);
  drop();
  TEST_ASSERT_EQUAL(State::Recording, app.state());
  TEST_ASSERT_FALSE(sink.has("# APP AUTO-STOP"));
}

void test_auto_stop_led() {
  reach(State::Set);
  const uint32_t t = drop();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  // a moment in the first second where the rapid blink is on but the heartbeat is off
  uint32_t m = t + 1;
  while (!((m % 100) < 50 && (m % 2000) >= 150)) m++;
  TEST_ASSERT_TRUE(m < t + 1000);
  TEST_ASSERT_TRUE(app.ledOn(m));
  // after the first second: back to the idle heartbeat
  uint32_t h = t + 1000;
  while (h % 2000 != 1010) h++;                   // rapid blink would be on here, heartbeat is off
  TEST_ASSERT_FALSE(app.ledOn(h));
  while (h % 2000 != 100) h++;
  TEST_ASSERT_TRUE(app.ledOn(h));
}

// ---- screen: 128x64 OLED, so only what you need right now ----------------------------

static swoleapp::Screen shown() {
  swoleapp::Screen sc;
  app.screen(sc);
  // must fit: title 10 chars (size 2), big 5 chars (size 4), hint 21 chars (size 1)
  TEST_ASSERT_TRUE(strlen(sc.title) <= 10);
  TEST_ASSERT_TRUE(strlen(sc.big) <= 5);
  TEST_ASSERT_TRUE(strlen(sc.hint) <= 21);
  return sc;
}

void test_screen_walks_through_a_session() {
  startFresh();
  swoleapp::Screen sc = shown();
  TEST_ASSERT_EQUAL_STRING("press START", sc.hint);
  startPress();
  sc = shown();
  TEST_ASSERT_EQUAL_STRING("HOLD STILL", sc.title);
  still(3.2f);
  sc = shown();
  TEST_ASSERT_EQUAL_STRING("REF REPS", sc.title);
  TEST_ASSERT_EQUAL_STRING("0/5", sc.big);
}

void test_screen_during_and_after_a_set() {
  reach(State::Waiting);
  swoleapp::Screen sc = shown();
  TEST_ASSERT_EQUAL_STRING("READY", sc.title);
  TEST_ASSERT_EQUAL_STRING("press SET", sc.hint);
  reach(State::Set);                                // replay: graded reps so far
  sc = shown();
  const int reps = sink.count("# REP ");
  TEST_ASSERT_TRUE(reps > 0);
  char want[8];
  snprintf(want, sizeof want, "%d", reps);
  TEST_ASSERT_EQUAL_STRING(want, sc.big);           // rep count, big
  std::string last;
  for (auto& l : sink.lines) if (l.rfind("# REP ", 0) == 0) last = repGrade(l);
  TEST_ASSERT_EQUAL_STRING(last.c_str(), sc.title); // last grade on top
  app.setButton(ms());
  sc = shown();
  TEST_ASSERT_EQUAL_STRING("SET DONE", sc.title);
  TEST_ASSERT_EQUAL_STRING(want, sc.big);           // the finished set's reps stay up
  TEST_ASSERT_TRUE(strncmp(sc.hint, "G", 1) == 0);  // "G5 D2 B1 ..." summary
}

void test_screen_calibration_and_auto_stop() {
  startFresh();
  app.command('c', ms());
  swoleapp::Screen sc = shown();
  TEST_ASSERT_EQUAL_STRING("CALIBRATE", sc.title);
  TEST_ASSERT_EQUAL_STRING("0/6", sc.big);
  reach(State::Set);
  drop();
  sc = shown();
  TEST_ASSERT_EQUAL_STRING("STOPPED", sc.title);
  startPress();                                     // the next session clears it
  sc = shown();
  TEST_ASSERT_EQUAL_STRING("HOLD STILL", sc.title);
}

// ---- streaming a session to a PC (tools/wifi_logger.py) -------------------------------

void test_session_streams_data_only_when_a_pc_listens() {
  startFresh();
  startPress();
  still(1.0f);
  TEST_ASSERT_EQUAL_INT(0, (int)sink.rows.size());  // nobody listening: no formatting cost
  startFresh();
  sink.listening = true;
  startPress();
  still(1.0f);
  TEST_ASSERT_EQUAL_INT(200, (int)sink.rows.size());
  TEST_ASSERT_TRUE(sink.rows[0].rfind("D,", 0) == 0);
  // raw accel through the board's own calibration, like the 'r' recording mode (none saved
  // here, so the raw values): the analyzer applies tools/imu_cal.json on top
  unsigned long t;
  float ax, ay, az, gx, gy, gz;
  TEST_ASSERT_EQUAL_INT(7, sscanf(sink.rows[0].c_str(), "D,%lu,%f,%f,%f,%f,%f,%f", &t, &ax, &ay, &az, &gx, &gy, &gz));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 9.81f, az);
}

void test_session_header_marks_tare_and_auto_stop() {
  startFresh();
  sink.listening = true;
  startPress();
  TEST_ASSERT_TRUE(sink.indexOf("# APP START") < sink.indexOf("# acc_cal"));   // calibration in the header
  still(3.2f);
  TEST_ASSERT_EQUAL(State::Reference, app.state());
  const int i = sink.indexOf("# tare_start_s=");
  TEST_ASSERT_TRUE(i >= 0);
  float ts = -1;
  sscanf(sink.lines[i].c_str(), "# tare_start_s=%f", &ts);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, ts);         // still from the first sample on
  drop();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# auto_stop_s="));
  TEST_ASSERT_TRUE(sink.has("# auto_stop_reason=free fall"));
  TEST_ASSERT_TRUE(sink.indexOf("# auto_stop_s=") < sink.indexOf("# APP END"));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_start_press_from_idle_starts_tare);
  RUN_TEST(test_start_release_after_1s_does_nothing);
  RUN_TEST(test_three_still_seconds_finish_tare);
  RUN_TEST(test_start_press_in_tare_or_reference_cancels);
  RUN_TEST(test_set_press_outside_a_set_only_hints);
  RUN_TEST(test_finishing_a_set_waits_for_the_next);
  RUN_TEST(test_start_press_while_waiting_ends_the_session);
  RUN_TEST(test_start_press_mid_set_is_ignored);
  RUN_TEST(test_replay_matches_tracker_grades);
  RUN_TEST(test_record_streams_D_lines);
  RUN_TEST(test_serial_c_calibrates_and_returns_to_idle);
  RUN_TEST(test_led_patterns);
  RUN_TEST(test_short_hold_does_nothing_anywhere);
  RUN_TEST(test_hold_from_each_state_enters_cal_waiting);
  RUN_TEST(test_hold_mid_set_prints_summary_first);
  RUN_TEST(test_hold_while_recording_stops_recording);
  RUN_TEST(test_hold_while_calibrating_is_ignored);
  RUN_TEST(test_cal_waiting_main_press_cancels);
  RUN_TEST(test_main_press_while_calibrating_aborts);
  RUN_TEST(test_button_calibration_saves_and_returns_to_idle);
  RUN_TEST(test_rejected_fit_keeps_old_calibration);
  RUN_TEST(test_hold_spanning_a_state_change_still_fires);
  RUN_TEST(test_hold_survives_millis_wraparound);
  RUN_TEST(test_serial_c_in_cal_waiting_starts_capture);
  RUN_TEST(test_drop_mid_set_auto_stops);
  RUN_TEST(test_drop_during_reference_auto_stops);
  RUN_TEST(test_real_set_does_not_auto_stop);
  RUN_TEST(test_calibration_never_auto_stops);
  RUN_TEST(test_recording_never_auto_stops);
  RUN_TEST(test_auto_stop_led);
  RUN_TEST(test_screen_walks_through_a_session);
  RUN_TEST(test_screen_during_and_after_a_set);
  RUN_TEST(test_screen_calibration_and_auto_stop);
  RUN_TEST(test_session_streams_data_only_when_a_pc_listens);
  RUN_TEST(test_session_header_marks_tare_and_auto_stop);
  return UNITY_END();
}
