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
#include "../common/test_data.h"

using namespace reptrack;

using Result = Replay;
static Result replay(const std::vector<Sample>& s, float tareStart) { return replayTracker(s, tareStart); }

static Result run(const char* name) {
  std::vector<Sample> s;
  float tare = 0;
  loadRecording(name, s, tare);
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
