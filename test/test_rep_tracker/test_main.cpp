// Replays real recordings through the on-device rep tracker (PROTOTYPE checks).
//   pio test -e native -f test_rep_tracker -v
#include <unity.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

// #define REPTRACK_DEBUG   // print every movement segment
#include <RepScorer.h>
#include <RepTracker.h>

using namespace reptrack;

// tools/imu_cal.json (the board's 6-face calibration)
static const float CAL_B[3] = {0.45304f, -0.16570f, -1.96843f};
static const float CAL_S[3] = {0.99813f, 1.00480f, 0.98694f};

struct Sample { float t, a[3], g[3]; };

static bool load(const char* path, std::vector<Sample>& out, float& tareStart) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  char line[256];
  double t0 = -1;
  tareStart = 0;
  while (fgets(line, sizeof line, f)) {
    if (line[0] == '#') {
      const char* k = strstr(line, "tare_start_s=");
      if (k) tareStart = (float)atof(k + 13);
      continue;
    }
    double tu; float v[6];
    const char* s = line[0] == 'D' ? line + 2 : line;
    if (sscanf(s, "%lf,%f,%f,%f,%f,%f,%f", &tu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 7) continue;
    if (t0 < 0) t0 = tu;
    Sample sm;
    sm.t = (float)((tu - t0) * 1e-6);
    for (int i = 0; i < 3; i++) { sm.a[i] = CAL_S[i] * (v[i] - CAL_B[i]); sm.g[i] = v[3 + i]; }
    out.push_back(sm);
  }
  fclose(f);
  return true;
}

struct Result { std::vector<Rep> reps; float goT = -1; Tracker tr; };

static Result replay(const std::vector<Sample>& s, float tareStart) {
  Result r;
  TareCheck tare;
  tare.reset();
  size_t i = 0;
  for (; i < s.size() && s[i].t < tareStart; i++) {}
  for (; i < s.size(); i++) {
    tare.update(s[i].t, s[i].a, s[i].g);
    if (tare.done()) { r.goT = s[i].t; i++; break; }
  }
  if (!tare.done()) return r;
  float grav[3], bias[3];
  tare.gravity(grav);
  tare.gyroBias(bias);
  r.tr.begin(grav, bias);
  Rep rep;
  for (; i < s.size(); i++)
    if (r.tr.update(s[i].t, s[i].a, s[i].g, rep)) r.reps.push_back(rep);
  return r;
}

static Result run(const char* name) {
  std::string paths[] = {std::string("tools/tests/data/") + name, std::string("data/") + name,
                         std::string("../../tools/tests/data/") + name};
  std::vector<Sample> s;
  float tare = 0;
  for (auto& p : paths)
    if (load(p.c_str(), s, tare)) break;
  if (s.empty()) TEST_IGNORE_MESSAGE("recording not found");
  Result r = replay(s, tare);
  printf("\n%s: GO at %.1f s, %u anchors (%u turnarounds), %u overflows, %u reps\n", name, r.goT,
         (unsigned)r.tr.anchors, (unsigned)r.tr.turnarounds, (unsigned)r.tr.overflows, (unsigned)r.reps.size());
  if (r.reps.size() >= 6) {
    swole::RepMetrics ref[5];
    for (int k = 0; k < 5; k++) ref[k] = swole::RepMetrics{r.reps[k].travelM, 0, 0, r.reps[k].negS};
    swole::Calibration cal = swole::referenceCalibration(ref, 5);
    printf("  reference: %.1f in, negative %.2f s\n", cal.romM / swole::M_PER_IN, cal.negS);
    for (size_t k = 0; k < r.reps.size(); k++) {
      const Rep& x = r.reps[k];
      const char* g = "REF";
      if (k >= 5) g = swole::gradeName(swole::scoreRep(swole::RepMetrics{x.travelM, 0, 0, x.negS}, cal).grade);
      printf("  %2u  %-6s t=%5.1f  travel %5.1f in  neg %.2f s\n", (unsigned)k + 1, g, x.tEnd,
             x.travelM / swole::M_PER_IN, x.negS);
    }
  }
  return r;
}

void setUp() {}
void tearDown() {}

// Python analyzer finds 11 reps of ~23-26 in here (touch-and-go curls, no pauses)
void test_touch_and_go() {
  Result r = run("real_curl_touch_and_go.csv");
  TEST_ASSERT_INT_WITHIN(1, 11, (int)r.reps.size());
}
// curls with pauses and shaky holds at the top
// paused curls where the shaking top hold hides the stop: reps found by splitting at the top
void test_shaky_holds() { TEST_ASSERT_EQUAL_INT(11, (int)run("real_curl_shaky_holds.csv").reps.size()); }
void test_overshoot_holds() {
  TEST_ASSERT_INT_WITHIN(1, 12, (int)run("real_curl_overshoot_holds.csv").reps.size());
}
void test_calibrated_rest() { TEST_ASSERT_EQUAL_INT(10, (int)run("real_curl_calibrated_rest.csv").reps.size()); }
// sessions in data/ (skipped if those recordings were deleted); counts match the Python analyzer
void test_session_05() { TEST_ASSERT_EQUAL_INT(11, (int)run("test_05.csv").reps.size()); }
void test_session_06() { TEST_ASSERT_EQUAL_INT(14, (int)run("test_06.csv").reps.size()); }

// ---- synthetic straight up/down movement (sensor flat, no rotation), short pauses ----
// startAtTop: like a press (lower first, then push back up); else like a curl.
static std::vector<Sample> straightSet(bool startAtTop, int reps, float romM, float negS, float conS) {
  const float fs = 200.0f, g = 9.80665f;
  std::vector<float> h;
  auto hold = [&](float s, float level) { for (int i = 0; i < (int)(s * fs); i++) h.push_back(level); };
  auto move = [&](float s, float from, float to) {      // cosine-eased, zero speed at both ends
    const int n = (int)(s * fs);
    for (int i = 0; i < n; i++) h.push_back(from + (to - from) * 0.5f * (1 - cosf(3.14159265f * i / n)));
  };
  const float top = startAtTop ? 0.0f : romM, bottom = startAtTop ? -romM : 0.0f;
  const float start = startAtTop ? top : bottom;
  hold(4.0f, start);
  for (int r = 0; r < reps; r++) {
    if (startAtTop) { move(negS, top, bottom); hold(0.3f, bottom); move(conS, bottom, top); hold(0.5f, top); }
    else { move(conS, bottom, top); hold(0.5f, top); move(negS, top, bottom); hold(0.3f, bottom); }
  }
  hold(2.0f, start);
  std::vector<Sample> s(h.size());
  uint32_t seed = 12345;
  auto noise = [&](float sd) {                          // small deterministic sensor noise
    seed = seed * 1664525u + 1013904223u;
    return sd * (((seed >> 8) & 0xFFFF) / 32768.0f - 1.0f);
  };
  for (size_t i = 0; i < h.size(); i++) {
    const size_t a = i > 0 ? i - 1 : i, b = i + 1 < h.size() ? i + 1 : i;
    const float acc = (h[b] - 2 * h[i] + h[a]) * fs * fs;
    s[i].t = i / fs;
    s[i].a[0] = noise(0.02f); s[i].a[1] = noise(0.02f); s[i].a[2] = g + acc + noise(0.02f);
    for (int k = 0; k < 3; k++) s[i].g[k] = noise(0.002f);
  }
  return s;
}

static void checkStraight(bool startAtTop) {
  const float rom = 0.40f;   // 15.7 in
  Result r = replay(straightSet(startAtTop, 6, rom, 2.0f, 1.0f), 0.0f);
  printf("\n%s-start: GO %.2f s, %u anchors, %u reps:", startAtTop ? "top" : "bottom", r.goT,
         (unsigned)r.tr.anchors, (unsigned)r.reps.size());
  for (auto& x : r.reps) printf(" %.1fin/%.2fs", x.travelM / swole::M_PER_IN, x.negS);
  printf("\n");
  TEST_ASSERT_EQUAL_INT(6, (int)r.reps.size());
  for (auto& x : r.reps) {
    TEST_ASSERT_FLOAT_WITHIN(0.6f * swole::M_PER_IN, rom, x.travelM);   // full ROM every rep
    TEST_ASSERT_FLOAT_WITHIN(0.35f, 2.0f, x.negS);                      // the 2 s lowering
  }
}

// a press: starts at the top, lowers first - the first lowering used to be dropped and
// every later rep paired one rep's press with the next rep's lowering
void test_reps_that_start_at_the_top() { checkStraight(true); }
void test_reps_that_start_at_the_bottom() { checkStraight(false); }

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_reps_that_start_at_the_top);
  RUN_TEST(test_reps_that_start_at_the_bottom);
  RUN_TEST(test_touch_and_go);
  RUN_TEST(test_shaky_holds);
  RUN_TEST(test_overshoot_holds);
  RUN_TEST(test_calibrated_rest);
  RUN_TEST(test_session_05);
  RUN_TEST(test_session_06);
  return UNITY_END();
}
