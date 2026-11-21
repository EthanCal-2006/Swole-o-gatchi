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

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_main_press_from_idle_starts_tare);
  RUN_TEST(test_three_still_seconds_finish_tare);
  RUN_TEST(test_main_press_in_tare_or_reference_cancels);
  RUN_TEST(test_replay_matches_tracker_grades);
  RUN_TEST(test_record_streams_D_lines);
  RUN_TEST(test_serial_c_calibrates_and_returns_to_idle);
  RUN_TEST(test_led_patterns);
  return UNITY_END();
}
