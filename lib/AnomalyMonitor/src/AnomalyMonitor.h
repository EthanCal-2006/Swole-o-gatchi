// AnomalyMonitor — live detection of absurd movement during a set, so the device can
// stop on its own. C++ port of tools/swole/anomaly.py (same rules, same defaults).
//
// Real lifting (measured over every recording so far) never does any of these:
//   free fall  : |a| below 2 m/s^2 for 0.2 s or more. A weight dropped even 1 ft is
//                weightless for ~0.25 s; real sets peaked at 0.15 s.
//   tumbling   : rotation faster than 8 rad/s (~460 deg/s). Real sets peaked at 6.1 rad/s.
//   axis change: the sensor tilts 45 deg or more BEYOND anything it reached earlier in
//                the set (only tilts at least 2 s old count), and stays there for 1 s.
//                Learned per set, so a curl's ~110 deg swing is normal while a press
//                that suddenly rolls over is not. Judged only after the first 8 s.
// Single hard spikes and brief weightless moments happen in normal sets, so they are
// not triggers on their own.
//
// Fixed-size ring buffers, no heap. Sized for 200 Hz; at higher rates the oldest
// entries are dropped early.
#pragma once

#include <math.h>
#include <stdio.h>

namespace anomaly {

class AnomalyMonitor {
 public:
  float freeFallAcc = 2.0f, freeFallS = 0.2f, tumbleRadS = 8.0f, tiltMarginDeg = 45.0f,
        tiltHoldS = 1.0f, learnS = 8.0f, gravityWindowS = 0.5f, envLagS = 2.0f;

  void reset() {
    triggered_ = false;
    reason_[0] = '\0';
    onset_ = 0;
    haveT0_ = haveRef_ = false;
    envDeg_ = 0;
    winHead_ = winCount_ = 0;
    sum_[0] = sum_[1] = sum_[2] = 0;
    recHead_ = recCount_ = 0;
    falling_ = tilting_ = false;
  }

  bool triggered() const { return triggered_; }
  float onsetT() const { return onset_; }
  const char* reason() const { return reason_; }

  // Feed one sample (calibrated accel m/s^2, gyro rad/s). True only on the triggering sample.
  bool update(float t, const float acc[3], const float gyr[3]) {
    if (triggered_) return false;
    if (!haveT0_) { t0_ = t; haveT0_ = true; }
    const float a = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    const float g = sqrtf(gyr[0] * gyr[0] + gyr[1] * gyr[1] + gyr[2] * gyr[2]);

    if (a < freeFallAcc) {
      if (!falling_) { falling_ = true; fallStart_ = t; }
      else if (t - fallStart_ >= freeFallS) {
        snprintf(reason_, sizeof reason_, "free fall for %.2f s (weight dropped?)", t - fallStart_);
        return trigger(fallStart_);
      }
    } else {
      falling_ = false;
    }

    if (g > tumbleRadS) {
      snprintf(reason_, sizeof reason_, "rotating at %.0f deg/s (weight tumbling?)", g * RAD2DEG);
      return trigger(t);
    }

    // gravity direction: mean acceleration over the last window (rep motion averages out)
    if (winCount_ == WIN) popWin();
    const int wi = (winHead_ + winCount_) % WIN;
    winT_[wi] = t;
    for (int i = 0; i < 3; i++) { winA_[wi][i] = acc[i]; sum_[i] += acc[i]; }
    winCount_++;
    while (winCount_ && t - winT_[winHead_] > gravityWindowS) popWin();
    if (t - winT_[winHead_] < 0.8f * gravityWindowS) return false;
    double gv[3], norm = 0;
    for (int i = 0; i < 3; i++) { gv[i] = sum_[i] / winCount_; norm += gv[i] * gv[i]; }
    norm = sqrt(norm);
    if (norm < 1e-6) return false;
    for (int i = 0; i < 3; i++) gv[i] /= norm;
    if (!haveRef_) {
      for (int i = 0; i < 3; i++) ref_[i] = gv[i];
      haveRef_ = true;
      return false;
    }
    double dot = gv[0] * ref_[0] + gv[1] * ref_[1] + gv[2] * ref_[2];
    dot = dot > 1 ? 1 : (dot < -1 ? -1 : dot);
    const float tilt = (float)(acos(dot) * RAD2DEG);

    // the envelope only includes tilts at least envLagS old, so a sudden new orientation
    // stands out instead of smoothly growing the envelope
    if (recCount_ == REC) popRec();
    const int ri = (recHead_ + recCount_) % REC;
    recT_[ri] = t;
    recTilt_[ri] = tilt;
    recCount_++;
    while (recCount_ && t - recT_[recHead_] > envLagS) popRec();

    if (t - t0_ >= learnS && tilt > envDeg_ + tiltMarginDeg) {
      if (!tilting_) { tilting_ = true; tiltStart_ = t; }
      else if (t - tiltStart_ >= tiltHoldS) {
        snprintf(reason_, sizeof reason_,
                 "tilted %.0f deg from the start, beyond the %.0f deg seen during the set "
                 "(weight set down or flipped?)", tilt, envDeg_);
        return trigger(tiltStart_);
      }
    } else {
      tilting_ = false;
    }
    return false;
  }

 private:
  static constexpr float RAD2DEG = 57.29577951f;
  static constexpr int WIN = 128;    // > 0.5 s at 200 Hz
  static constexpr int REC = 512;    // > 2 s at 200 Hz

  bool trigger(float onset) {
    triggered_ = true;
    onset_ = onset;
    return true;
  }
  void popWin() {
    for (int i = 0; i < 3; i++) sum_[i] -= winA_[winHead_][i];
    winHead_ = (winHead_ + 1) % WIN;
    winCount_--;
  }
  void popRec() {
    if (recTilt_[recHead_] > envDeg_) envDeg_ = recTilt_[recHead_];
    recHead_ = (recHead_ + 1) % REC;
    recCount_--;
  }

  bool triggered_ = false, haveT0_ = false, haveRef_ = false, falling_ = false, tilting_ = false;
  char reason_[112] = "";
  float onset_ = 0, t0_ = 0, fallStart_ = 0, tiltStart_ = 0, envDeg_ = 0;
  double ref_[3] = {0, 0, 0}, sum_[3] = {0, 0, 0};
  float winT_[WIN], winA_[WIN][3];
  int winHead_ = 0, winCount_ = 0;
  float recT_[REC], recTilt_[REC];
  int recHead_ = 0, recCount_ = 0;
};

}  // namespace anomaly
