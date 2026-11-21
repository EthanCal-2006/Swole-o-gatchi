// RepScorer — good / decent / bad rep grading (C++ port of tools/swole/scorer.py)
//
// Plain C++ with no Arduino dependencies, so it runs on the ESP32 and in the
// native unit tests (pio test -e native). Units: metres and seconds.
//
// The lifter's REFERENCE reps are the only standard of quality - there are no fixed
// inch or second thresholds. referenceCalibration() turns the reference reps into:
//   range    : the shortest consistent reference TRAVEL (top minus bottom of the same
//              rep). Only each rep's own travel is compared, never absolute heights,
//              so drift of the height track can't affect grades.
//   negative : the shortest consistent reference negative
// plus how much the reference reps varied (the slack a GOOD rep gets, never less than
// the tracker's measurement precision).
//
//   GOOD   : matches the reference on every measure, within that slack
//   DECENT : at least decentFrac of the reference on every measure
//   BAD    : anything else
// Doing MORE than the reference is never penalized. A pause at the top is not
// required for any grade (RepMetrics::topStopS is measured but not graded).
#pragma once

#include <stdint.h>

namespace swole {

constexpr float M_PER_IN = 0.0254f;

enum class Grade : uint8_t { Bad = 0, Decent = 1, Good = 2 };

// Bit flags explaining why a rep was not GOOD (for on-device feedback)
enum Fault : uint8_t {
  FAULT_NONE      = 0,
  FAULT_SHORT_ROM = 1 << 1,   // travelled less than the reference
  FAULT_FAST_NEG  = 1 << 3,   // negative faster than the reference
};

struct Rules {
  float decentFrac = 0.75f;        // DECENT: at least this fraction of the reference
  float refOutlierFrac = 0.25f;    // reference rep this far from the median is a fluke
  float heightPrecisionIn = 0.5f;  // tracker precision (not a quality standard)
  float timePrecisionS = 0.05f;
};

// The reference. Fields left at 0 mean "no requirement" / "no slack".
// (No default member initializers, so this stays an aggregate under C++11.)
struct Calibration {
  float romM;      // reference travel, top to bottom
  float negS;
  float romTolM;
  float negTolS;
};

struct RepMetrics {
  float topM;
  float bottomM;
  float topStopS;   // measured, not graded
  float negS;
  float romM() const { return topM - bottomM; }
};

struct RepScore {
  Grade grade;
  float romIn;        // this rep's travel
  float romShortIn;   // how far short of the reference travel (0 if not short)
  uint8_t faults;     // why it wasn't GOOD
};

inline float maxf(float a, float b) { return a > b ? a : b; }
inline float absf(float a) { return a < 0 ? -a : a; }

// value / reference, or "infinitely good" when the reference sets no requirement
inline float ratioOf(float value, float ref) { return ref > 0 ? value / ref : 1e9f; }

inline RepScore scoreRep(const RepMetrics& m, const Calibration& cal, const Rules& r = Rules()) {
  const float rom = m.romM();
  const float shortBy = maxf(0.0f, cal.romM - rom);
  const bool romOk = shortBy <= cal.romTolM;
  const bool negOk = m.negS >= cal.negS - cal.negTolS;
  const bool good = romOk && negOk;
  const bool decent = ratioOf(rom, cal.romM) >= r.decentFrac && ratioOf(m.negS, cal.negS) >= r.decentFrac;

  uint8_t faults = FAULT_NONE;
  if (!good) {
    if (!romOk) faults |= FAULT_SHORT_ROM;
    if (!negOk) faults |= FAULT_FAST_NEG;
  }
  RepScore s;
  s.grade = good ? Grade::Good : (decent ? Grade::Decent : Grade::Bad);
  s.romIn = rom / M_PER_IN;
  s.romShortIn = shortBy / M_PER_IN;
  s.faults = faults;
  return s;
}

// ---- reference reps --------------------------------------------------------------------

constexpr int DEFAULT_REF_REPS = 5;
constexpr int MAX_REF_REPS = 16;

inline float medianOf(const float* xs, int n) {
  float s[MAX_REF_REPS];
  for (int i = 0; i < n; i++) {                 // insertion sort, n is tiny
    float v = xs[i];
    int j = i;
    while (j > 0 && s[j - 1] > v) { s[j] = s[j - 1]; j--; }
    s[j] = v;
  }
  return (n % 2) ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

// Smallest value among those within frac of the median, the spread of those values,
// and (optionally) a bit mask of which values were consistent.
inline void referenceTarget(const float* v, int n, float frac, float& target, float& spread,
                            uint16_t* mask = nullptr) {
  const float med = medianOf(v, n);
  bool any = false;
  float lo = 0, hi = 0;
  uint16_t m = 0;
  for (int pass = 0; pass < 2 && !any; pass++) {   // pass 1: no consensus -> use all
    for (int i = 0; i < n; i++) {
      if (pass == 0 && absf(v[i] - med) > frac * absf(med)) continue;
      if (!any || v[i] < lo) lo = v[i];
      if (!any || v[i] > hi) hi = v[i];
      m |= (uint16_t)(1u << i);
      any = true;
    }
  }
  target = lo;
  spread = hi - lo;
  if (mask) *mask = m;
}

// Build the reference from the lifter's reference reps (n clamped to MAX_REF_REPS,
// n >= 1). If usedMask is given, bit i is set for each rep that defined the travel.
inline Calibration referenceCalibration(const RepMetrics* refs, int n, const Rules& r = Rules(),
                                        uint16_t* usedMask = nullptr) {
  if (n > MAX_REF_REPS) n = MAX_REF_REPS;
  float roms[MAX_REF_REPS], negs[MAX_REF_REPS];
  for (int i = 0; i < n; i++) {
    roms[i] = refs[i].romM();
    negs[i] = refs[i].negS;
  }
  Calibration c = {};
  float spread;
  referenceTarget(roms, n, r.refOutlierFrac, c.romM, spread, usedMask);
  c.romTolM = maxf(spread, r.heightPrecisionIn * M_PER_IN);
  referenceTarget(negs, n, r.refOutlierFrac, c.negS, spread);
  c.negTolS = maxf(spread, r.timePrecisionS);
  return c;
}

inline const char* gradeName(Grade g) {
  switch (g) {
    case Grade::Good: return "GOOD";
    case Grade::Decent: return "DECENT";
    default: return "BAD";
  }
}

}  // namespace swole
