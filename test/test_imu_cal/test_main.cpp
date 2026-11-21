// Native unit tests for ImuCal:  pio test -e native
#include <unity.h>
#include <ImuCal.h>

#include <math.h>
#include <stdlib.h>

using namespace imucal;

void setUp() {}
void tearDown() {}

// Simulated faulty sensor: raw = truth / s + b  (so the fit should recover b and s)
static const float TB[3] = {0.12f, -0.30f, -1.10f};
static const float TS[3] = {1.02f, 0.97f, 1.15f};

static void rawFor(float gx, float gy, float gz, float out[3]) {
  const float t[3] = {gx, gy, gz};
  for (int i = 0; i < 3; i++) out[i] = t[i] / TS[i] + TB[i];
}

// direction of gravity in sensor frame for face f, tilted by `tiltDeg` around another axis
static void faceRaw(int f, float tiltDeg, float out[3]) {
  float v[3] = {0, 0, 0};
  int ax = f / 2, other = (ax + 1) % 3;
  float sign = (f % 2) ? -1.0f : 1.0f;
  float th = tiltDeg * 3.14159265f / 180.0f;
  v[ax] = sign * G * cosf(th);
  v[other] = G * sinf(th);
  rawFor(v[0], v[1], v[2], out);
}

void test_fit_recovers_offset_and_scale_from_level_faces() {
  float poses[6][3];
  for (int f = 0; f < 6; f++) faceRaw(f, 0.0f, poses[f]);
  AccelCal c;
  float rms = fitAccelCal(poses, 6, c);
  TEST_ASSERT_TRUE(rms >= 0 && rms < 1e-3f);
  for (int i = 0; i < 3; i++) {
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, TB[i], c.b[i]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, TS[i], c.s[i]);
  }
  TEST_ASSERT_TRUE(plausible(c, rms));
}

void test_fit_tolerates_tilted_faces() {
  float poses[6][3];
  const float tilts[6] = {4, -6, 8, 3, -5, 7};
  for (int f = 0; f < 6; f++) faceRaw(f, tilts[f], poses[f]);
  AccelCal c;
  float rms = fitAccelCal(poses, 6, c);
  TEST_ASSERT_TRUE(rms >= 0 && rms < 0.01f);
  // corrected reading has magnitude g in an arbitrary new pose
  float raw[3], cal[3];
  rawFor(3.0f, -4.0f, sqrtf(G * G - 25.0f), raw);
  c.apply(raw, cal);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, G, sqrtf(cal[0] * cal[0] + cal[1] * cal[1] + cal[2] * cal[2]));
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 3.0f, cal[0]);
}

void test_faceset_classifies_and_rejects_edges() {
  FaceSet fs;
  float r[3];
  faceRaw(PZ, 0, r);   TEST_ASSERT_EQUAL_INT(PZ, fs.add(r));
  faceRaw(NY, 10, r);  TEST_ASSERT_EQUAL_INT(NY, fs.add(r));
  float edge[3] = {6.9f, 0.0f, 6.9f};     // balanced on an edge: 45 deg
  TEST_ASSERT_EQUAL_INT(-1, fs.add(edge));
  TEST_ASSERT_EQUAL_INT(2, fs.count());
  TEST_ASSERT_FALSE(fs.complete());
}

void test_still_window() {
  StillWindow w(200);
  float a[3] = {0.8f, 0.0f, 7.9f}, g[3] = {-0.04f, 0.03f, -0.02f};   // gyro bias is fine
  srand(1);
  bool done = false;
  for (int k = 0; k < 200; k++) {
    float an[3], gn[3];
    for (int i = 0; i < 3; i++) {
      an[i] = a[i] + 0.02f * ((rand() / (float)RAND_MAX) - 0.5f) * 3.4f;
      gn[i] = g[i] + 0.001f * ((rand() / (float)RAND_MAX) - 0.5f) * 3.4f;
    }
    done = w.update(an, gn);
  }
  TEST_ASSERT_TRUE(done);
  TEST_ASSERT_TRUE(w.still());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.9f, w.meanAcc()[2]);

  // a hand wobbling the sensor: 0.3 m/s^2 swings
  for (int k = 0; k < 200; k++) {
    float an[3] = {a[0] + 0.3f * sinf(k * 0.2f), a[1], a[2]};
    done = w.update(an, g);
  }
  TEST_ASSERT_TRUE(done);
  TEST_ASSERT_FALSE(w.still());
}

void test_plausible_rejects_garbage() {
  AccelCal c;
  TEST_ASSERT_TRUE(plausible(c, 0.01f));
  TEST_ASSERT_FALSE(plausible(c, 0.5f));      // poses inconsistent
  c.s[1] = 2.0f;
  TEST_ASSERT_FALSE(plausible(c, 0.01f));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_fit_recovers_offset_and_scale_from_level_faces);
  RUN_TEST(test_fit_tolerates_tilted_faces);
  RUN_TEST(test_faceset_classifies_and_rejects_edges);
  RUN_TEST(test_still_window);
  RUN_TEST(test_plausible_rejects_garbage);
  return UNITY_END();
}
