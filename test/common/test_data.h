// Shared test data for the native test suites: real recordings, synthetic sets, and a
// replay through the rep tracker. (test/common is not a suite: PlatformIO only runs test_*.)
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

#include <RepTracker.h>

// tools/imu_cal.json (the board's 6-face calibration; same values as the firmware fallback)
static const float CAL_B[3] = {0.45304f, -0.16570f, -1.96843f};
static const float CAL_S[3] = {0.99813f, 1.00480f, 0.98694f};

struct Sample {
  float t, a[3], g[3];   // a: calibrated accel
  float raw[3];          // uncalibrated accel, as the sensor reports it
};

inline bool loadFile(const char* path, std::vector<Sample>& out, float& tareStart) {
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
    for (int i = 0; i < 3; i++) {
      sm.raw[i] = v[i];
      sm.a[i] = CAL_S[i] * (v[i] - CAL_B[i]);
      sm.g[i] = v[3 + i];
    }
    out.push_back(sm);
  }
  fclose(f);
  return true;
}

// Looks in tools/tests/data/ and data/ (from the project root or the test build dir).
inline bool loadRecording(const char* name, std::vector<Sample>& out, float& tareStart) {
  const std::string paths[] = {std::string("tools/tests/data/") + name, std::string("data/") + name,
                               std::string("../../tools/tests/data/") + name};
  for (auto& p : paths)
    if (loadFile(p.c_str(), out, tareStart)) return true;
  return false;
}

// ---- synthetic straight up/down movement (sensor flat, no rotation), short pauses ----
// startAtTop: like a press (lower first, then push back up); else like a curl.
inline std::vector<Sample> straightSet(bool startAtTop, int reps, float romM, float negS, float conS) {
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
    for (int k = 0; k < 3; k++) s[i].raw[k] = s[i].a[k] / CAL_S[k] + CAL_B[k];
  }
  return s;
}

// ---- tare, then every rep the tracker finds ----
struct Replay { std::vector<reptrack::Rep> reps; float goT = -1; reptrack::Tracker tr; };

inline Replay replayTracker(const std::vector<Sample>& s, float tareStart) {
  Replay r;
  reptrack::TareCheck tare;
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
  reptrack::Rep rep;
  for (; i < s.size(); i++)
    if (r.tr.update(s[i].t, s[i].a, s[i].g, rep)) r.reps.push_back(rep);
  return r;
}
