// Auto-stop (absurd movement) detection, ported from tools/swole/anomaly.py.
//   pio test -e native -f test_anomaly -v
#include <unity.h>

#include <AnomalyMonitor.h>
#include "../common/test_data.h"

using anomaly::AnomalyMonitor;

static const float FS = 200.0f;

void setUp() {}
void tearDown() {}

// Feeds every sample from `start` on; returns true if the monitor triggered.
static bool feed(AnomalyMonitor& mon, const std::vector<Sample>& s, float start) {
  for (auto& x : s)
    if (x.t >= start && mon.update(x.t, x.a, x.g)) return true;
  return false;
}

// Appends n samples at 200 Hz continuing the time axis.
static void append(std::vector<Sample>& s, int n, const float acc[3], const float gyr[3], float accNoise = 0) {
  uint32_t seed = 777;
  for (int i = 0; i < n; i++) {
    Sample x;
    x.t = s.empty() ? 0 : s.back().t + 1.0f / FS;
    for (int k = 0; k < 3; k++) {
      seed = seed * 1664525u + 1013904223u;
      x.a[k] = acc[k] + accNoise * (((seed >> 8) & 0xFFFF) / 32768.0f - 1.0f);
      x.g[k] = gyr[k];
      x.raw[k] = x.a[k];
    }
    s.push_back(x);
  }
}

static void rest(std::vector<Sample>& s, float seconds, const float gravity[3]) {
  const float still[3] = {0, 0, 0};
  append(s, (int)(seconds * FS), gravity, still, 0.03f);
}

static void checkRealNeverTriggers(const char* name) {
  std::vector<Sample> s;
  float tare = 0;
  if (!loadRecording(name, s, tare)) { printf("  %s: not found, skipped\n", name); return; }
  AnomalyMonitor mon;
  mon.reset();
  const bool hit = feed(mon, s, tare + 3.0f);
  printf("  %s: %s\n", name, hit ? mon.reason() : "no trigger");
  TEST_ASSERT_FALSE_MESSAGE(hit, name);
}

void test_real_sets_never_trigger() {
  const char* names[] = {"real_curl_25lb.csv", "real_curl_calibrated_rest.csv", "real_curl_long_rest.csv",
                         "real_curl_overshoot_holds.csv", "real_curl_shaky_holds.csv",
                         "real_curl_touch_and_go.csv", "test_05.csv", "test_06.csv"};
  for (auto n : names) checkRealNeverTriggers(n);
}

void test_straight_sets_never_trigger() {
  for (int top = 0; top < 2; top++) {
    AnomalyMonitor mon;
    mon.reset();
    TEST_ASSERT_FALSE(feed(mon, straightSet(top, 6, 0.40f, 2.0f, 1.0f), 3.0f));
  }
}

void test_drop_stops_at_the_drop() {
  std::vector<Sample> s = straightSet(false, 5, 0.40f, 2.0f, 1.0f);
  const float tDrop = s.back().t + 1.0f / FS;
  const float zero[3] = {0, 0, 0}, fallGyr[3] = {0.5f, 0.2f, 0.1f};
  append(s, (int)(0.3f * FS), zero, fallGyr, 0.2f);              // ~0.45 m free fall
  const float hitAcc[3] = {25, 12, 30}, hitGyr[3] = {3, 1, 0.5f};
  append(s, 4, hitAcc, hitGyr);
  const float side[3] = {9.81f, 0, 0};
  rest(s, 3.0f, side);                                           // lands on its side
  AnomalyMonitor mon;
  mon.reset();
  TEST_ASSERT_TRUE(feed(mon, s, 3.0f));
  TEST_ASSERT_NOT_NULL(strstr(mon.reason(), "free fall"));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, tDrop, mon.onsetT());
}

void test_tumble_stops() {
  std::vector<Sample> s = straightSet(false, 5, 0.40f, 2.0f, 1.0f);
  const float up[3] = {0, 0, 9.81f}, spin[3] = {9, 3, 1};
  append(s, (int)(0.2f * FS), up, spin);
  AnomalyMonitor mon;
  mon.reset();
  TEST_ASSERT_TRUE(feed(mon, s, 3.0f));
  TEST_ASSERT_NOT_NULL(strstr(mon.reason(), "rotating"));
}

void test_press_rolling_onto_its_side_stops() {
  // a press barely tilts; then it is rolled 90 deg onto its side, slowly enough that
  // neither free fall nor tumbling fires
  std::vector<Sample> s = straightSet(true, 6, 0.40f, 2.0f, 1.0f);
  const float tRoll = s.back().t;
  const int n = (int)(1.0f * FS);
  for (int i = 0; i < n; i++) {
    const float ang = (3.14159265f / 2) * i / (n - 1);
    const float acc[3] = {9.81f * sinf(ang), 0, 9.81f * cosf(ang)}, gyr[3] = {0, 3.14159265f / 2, 0};
    append(s, 1, acc, gyr);
  }
  const float side[3] = {9.81f, 0, 0};
  rest(s, 3.0f, side);
  AnomalyMonitor mon;
  mon.reset();
  TEST_ASSERT_TRUE(feed(mon, s, 3.0f));
  TEST_ASSERT_NOT_NULL(strstr(mon.reason(), "tilted"));
  TEST_ASSERT_TRUE(mon.onsetT() > tRoll && mon.onsetT() < tRoll + 1.5f);
}

void test_triggers_once_then_resets() {
  std::vector<Sample> s = straightSet(false, 5, 0.40f, 2.0f, 1.0f);
  const float up[3] = {0, 0, 9.81f}, spin[3] = {9, 3, 1};
  append(s, (int)(0.2f * FS), up, spin);
  AnomalyMonitor mon;
  mon.reset();
  TEST_ASSERT_TRUE(feed(mon, s, 3.0f));
  TEST_ASSERT_TRUE(mon.triggered());
  const Sample& last = s.back();
  TEST_ASSERT_FALSE(mon.update(last.t + 0.005f, last.a, last.g));   // reported only once
  mon.reset();
  TEST_ASSERT_FALSE(mon.triggered());
  TEST_ASSERT_EQUAL_STRING("", mon.reason());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_real_sets_never_trigger);
  RUN_TEST(test_straight_sets_never_trigger);
  RUN_TEST(test_drop_stops_at_the_drop);
  RUN_TEST(test_tumble_stops);
  RUN_TEST(test_press_rolling_onto_its_side_stops);
  RUN_TEST(test_triggers_once_then_resets);
  return UNITY_END();
}
