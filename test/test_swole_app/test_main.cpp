// The firmware's state machine (buttons, serial commands, stages, calibration, LED),
// driven with fake button presses, a fake clock and real recordings.
//   pio test -e native -f test_swole_app -v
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

void setUp() {}
void tearDown() {}

void test_main_press_from_idle_starts_tare() {
  startFresh();
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  app.mainButton(ms());
  TEST_ASSERT_EQUAL(State::Tare, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP START"));
}

void test_three_still_seconds_finish_tare() {
  startFresh();
  app.mainButton(ms());
  still(2.5f);
  TEST_ASSERT_EQUAL(State::Tare, app.state());
  still(0.7f);
  TEST_ASSERT_EQUAL(State::Reference, app.state());
}

void test_main_press_in_tare_or_reference_cancels() {
  startFresh();
  app.mainButton(ms());
  app.mainButton(ms());
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# APP END (cancelled)"));
  app.mainButton(ms());
  still(3.2f);
  TEST_ASSERT_EQUAL(State::Reference, app.state());
  app.mainButton(ms());
  TEST_ASSERT_EQUAL(State::Idle, app.state());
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
    if (!started && x.t >= tare) { app.mainButton(ms()); started = true; }
    app.sample(nowUs, x.raw, x.g);
    if (!pressed && app.state() == State::Waiting) {
      const uint32_t base = (ms() / 1500 + 1) * 1500;     // double blink every 1.5 s
      TEST_ASSERT_TRUE(app.ledOn(base + 50));
      TEST_ASSERT_FALSE(app.ledOn(base + 150));
      TEST_ASSERT_TRUE(app.ledOn(base + 300));
      TEST_ASSERT_FALSE(app.ledOn(base + 800));
      app.mainButton(ms());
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
  app.mainButton(ms());                         // tare: fast blink
  TEST_ASSERT_TRUE(app.ledOn(4000 + 50));
  TEST_ASSERT_FALSE(app.ledOn(4000 + 150));
  still(3.2f);                                  // reference: solid
  TEST_ASSERT_EQUAL(State::Reference, app.state());
  TEST_ASSERT_TRUE(app.ledOn(4000 + 150));
  TEST_ASSERT_TRUE(app.ledOn(4000 + 1700));
  app.mainButton(ms());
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
    if (!started && x.t >= tare) { app.mainButton(ms()); started = true; }
    app.sample(nowUs, x.raw, x.g);
    if (app.state() == State::Waiting) {
      if (target == State::Waiting) return true;
      app.mainButton(ms());
    }
  }
  nowUs += 5000;
  return app.state() == target;
}

static void reach(State s) {
  switch (s) {
    case State::Idle: startFresh(); break;
    case State::Tare: startFresh(); app.mainButton(ms()); break;
    case State::Reference: startFresh(); app.mainButton(ms()); still(3.2f); break;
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
    app.calButton(true, t0);
    for (uint32_t dt = 0; dt <= 4900; dt += 100) app.tick(t0 + dt);
    app.calButton(false, t0 + 4900);
    app.tick(t0 + 6000);
    TEST_ASSERT_EQUAL_MESSAGE(s, app.state(), stateName(s));
    TEST_ASSERT_EQUAL_MESSAGE(before, sink.lines.size(), stateName(s));
  }
}

// holds the calibration button until 5 s, checking it fires while still held
static void hold5(uint32_t t0) {
  app.calButton(true, t0);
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
    app.calButton(false, t0 + 5300);              // letting go starts nothing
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
  app.calButton(false, ms() + 5100);
  app.mainButton(ms() + 6000);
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
  app.calButton(false, ms() + 5100);
  app.calButton(true, ms() + 6000);
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  still(1.5f);
  app.mainButton(ms());
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  TEST_ASSERT_TRUE(sink.has("# CAL ABORTED"));
  TEST_ASSERT_EQUAL_INT(0, sink.saves);
}

void test_button_calibration_saves_and_returns_to_idle() {
  startFresh();
  hold5(ms());
  app.calButton(false, ms() + 5100);
  app.calButton(true, ms() + 6000);               // the start press
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
  TEST_ASSERT_TRUE(sink.has("# CAL START"));
  app.calButton(false, ms() + 6200);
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
  app.calButton(false, ms() + 5100);
  app.calButton(true, ms() + 6000);
  app.calButton(false, ms() + 6200);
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
  app.calButton(true, t0);
  app.mainButton(t0 + 2000);                      // set ends while the hold goes on
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  app.tick(t0 + 5000);
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
}

void test_hold_survives_millis_wraparound() {
  startFresh();
  const uint32_t t0 = 0xFFFFF000u;
  app.calButton(true, t0);
  app.tick(t0 + 4999u);
  TEST_ASSERT_EQUAL(State::Idle, app.state());
  app.tick(t0 + 5000u);                           // wraps past 0
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
}

void test_serial_c_in_cal_waiting_starts_capture() {
  startFresh();
  hold5(ms());
  app.calButton(false, ms() + 5100);
  app.command('r', ms() + 5500);
  TEST_ASSERT_EQUAL(State::CalWaiting, app.state());
  TEST_ASSERT_TRUE(sink.has("# busy"));
  app.command('c', ms() + 6000);
  TEST_ASSERT_EQUAL(State::Calibrating, app.state());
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
  app.calButton(false, ms() + 5100);
  app.calButton(true, ms() + 6000);
  app.calButton(false, ms() + 6200);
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

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_main_press_from_idle_starts_tare);
  RUN_TEST(test_three_still_seconds_finish_tare);
  RUN_TEST(test_main_press_in_tare_or_reference_cancels);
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
  return UNITY_END();
}
