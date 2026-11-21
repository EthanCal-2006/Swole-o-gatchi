// Native unit tests for RepScorer (mirror tools/tests/test_scorer.py)
//   pio test -e native
#include <unity.h>
#include <RepScorer.h>

using namespace swole;

static RepMetrics rep(float topIn = 16.0f, float bottomIn = 0.0f, float stop = 0.5f, float neg = 2.0f) {
  return RepMetrics{topIn * M_PER_IN, bottomIn * M_PER_IN, stop, neg};
}

// travel 16.0-16.4 in, negatives 2.0-2.2 s
static const RepMetrics REFS[5] = {rep(16.0f, 0.0f, 0.5f, 2.0f), rep(16.3f, 0.1f, 0.6f, 2.2f),
                                   rep(16.6f, 0.2f, 0.55f, 2.1f), rep(16.1f, 0.0f, 0.5f, 2.0f),
                                   rep(16.4f, 0.1f, 0.6f, 2.2f)};

static Calibration cal() { return referenceCalibration(REFS, 5); }

static void expectGrade(const char* g, const RepMetrics& m, const Rules& r = Rules()) {
  TEST_ASSERT_EQUAL_STRING(g, gradeName(scoreRep(m, cal(), r).grade));
}

void setUp() {}
void tearDown() {}

void test_reference_targets() {
  uint16_t used = 0;
  Calibration c = referenceCalibration(REFS, 5, Rules(), &used);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 16.0f * M_PER_IN, c.romM);       // shortest reference travel
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, c.negS);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f * M_PER_IN, c.romTolM);     // spread 0.4 in < precision
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, c.negTolS);
  TEST_ASSERT_EQUAL_HEX16(0x1F, used);
}

void test_good() {
  expectGrade("GOOD", rep());
  expectGrade("GOOD", rep(15.6f));
  expectGrade("GOOD", rep(16.0f, 0.0f, 0.5f, 1.85f));
  expectGrade("GOOD", rep(16.0f, 0.0f, 0.0f));          // no pause at the top: not required
  expectGrade("GOOD", rep(20.0f, -3.0f, 2.0f, 4.0f));   // more than the reference is fine
}

void test_only_travel_counts() {
  expectGrade("GOOD", rep(26.0f, 10.0f));               // track drifted up 10 in
  expectGrade("GOOD", rep(-4.0f, -20.0f));              // track drifted down 20 in
  expectGrade("BAD", rep(30.0f, 19.0f));                // 11 in of travel is short anywhere
}

void test_decent() {
  expectGrade("DECENT", rep(14.0f));
  expectGrade("DECENT", rep(16.0f, 0.0f, 0.5f, 1.6f));
}

void test_bad() {
  expectGrade("BAD", rep(11.0f));
  expectGrade("BAD", rep(16.0f, 0.0f, 0.5f, 1.4f));
}

void test_decent_frac_configurable() {
  Rules r;
  r.decentFrac = 0.6f;
  expectGrade("DECENT", rep(16.0f, 0.0f, 0.5f, 1.4f), r);
}

void test_faults() {
  RepScore s = scoreRep(rep(14.0f, 0.0f, 0.1f, 1.2f), cal());
  TEST_ASSERT_TRUE(s.faults & FAULT_SHORT_ROM);
  TEST_ASSERT_TRUE(s.faults & FAULT_FAST_NEG);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 14.0f, s.romIn);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, s.romShortIn);
}

void test_reference_fluke_ignored() {
  RepMetrics refs[5] = {rep(16.0f), rep(16.2f), rep(11.0f), rep(15.9f), rep(16.1f)};
  uint16_t used = 0;
  Calibration c = referenceCalibration(refs, 5, Rules(), &used);
  TEST_ASSERT_EQUAL_HEX16(0x1B, used);   // rep index 2 dropped
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 15.9f * M_PER_IN, c.romM);
}

void test_reference_timing_fluke_ignored() {
  RepMetrics refs[5] = {rep(16, 0, 0.5f, 2.0f), rep(16, 0, 0.5f, 2.1f), rep(16, 0, 0.5f, 0.6f),
                        rep(16, 0, 0.5f, 2.2f), rep(16, 0, 0.5f, 2.0f)};
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, referenceCalibration(refs, 5).negS);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_reference_targets);
  RUN_TEST(test_good);
  RUN_TEST(test_only_travel_counts);
  RUN_TEST(test_decent);
  RUN_TEST(test_bad);
  RUN_TEST(test_decent_frac_configurable);
  RUN_TEST(test_faults);
  RUN_TEST(test_reference_fluke_ignored);
  RUN_TEST(test_reference_timing_fluke_ignored);
  return UNITY_END();
}
