// RepTracker — live rep detection on the ESP32 (PROTOTYPE / throwaway spike).
//
// One-pass, streaming version of tools/swole/pipeline.py + reps.py:
//   * Madgwick orientation -> vertical acceleration with gravity removed
//   * zero-velocity "anchors" where the weight is known to be stopped:
//       - dead-still periods (start and end of the run)
//       - quiet periods whose integrated speed is ~0 at their middle
//       - rotation turnarounds: where the forearm's swing reverses (curls)
//   * between two anchors the velocity is re-integrated and its linear drift removed,
//     giving one clean movement "segment" (up or down) with its displacement
//   * a rep = a movement OUT followed by a movement BACK, in either direction. The
//     first real movement after the tare sets which way reps start: up for curls
//     (start at the bottom), down for presses (start at the top). Only relative
//     displacement matters, never absolute height.
//       travel = the lowering half's displacement, negative = its moving time
//
// Plain C++ (no Arduino), so it also runs in the native tests (pio test -e native),
// which replay real recordings through it.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace reptrack {

struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
};

// World-z row of the sensor->world rotation (same convention as tools/swole/madgwick.py)
inline void upRow(const Quat& q, float r[3]) {
  r[0] = 2 * (q.x * q.z - q.w * q.y);
  r[1] = 2 * (q.y * q.z + q.w * q.x);
  r[2] = 1 - 2 * (q.x * q.x + q.y * q.y);
}

inline Quat quatFromAccel(const float a[3]) {
  const float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  const float ax = a[0] / n, ay = a[1] / n, az = a[2] / n;
  const float roll = atan2f(ay, az), pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  const float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
  Quat q;
  q.w = cr * cp; q.x = sr * cp; q.y = cr * sp; q.z = -sr * sp;
  return q;
}

inline void madgwickStep(Quat& q, const float g[3], const float a[3], float beta, float dt) {
  const float q1 = q.w, q2 = q.x, q3 = q.y, q4 = q.z;
  float d1 = 0.5f * (-q2 * g[0] - q3 * g[1] - q4 * g[2]);
  float d2 = 0.5f * (q1 * g[0] + q3 * g[2] - q4 * g[1]);
  float d3 = 0.5f * (q1 * g[1] - q2 * g[2] + q4 * g[0]);
  float d4 = 0.5f * (q1 * g[2] + q2 * g[1] - q3 * g[0]);
  const float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (n > 1e-6f && beta > 0) {
    const float ax = a[0] / n, ay = a[1] / n, az = a[2] / n;
    const float f1 = 2 * (q2 * q4 - q1 * q3) - ax;
    const float f2 = 2 * (q1 * q2 + q3 * q4) - ay;
    const float f3 = 2 * (0.5f - q2 * q2 - q3 * q3) - az;
    float s1 = -2 * q3 * f1 + 2 * q2 * f2;
    float s2 = 2 * q4 * f1 + 2 * q1 * f2 - 4 * q2 * f3;
    float s3 = -2 * q1 * f1 + 2 * q4 * f2 - 4 * q3 * f3;
    float s4 = 2 * q2 * f1 + 2 * q3 * f2;
    const float sn = sqrtf(s1 * s1 + s2 * s2 + s3 * s3 + s4 * s4);
    if (sn > 1e-12f) {
      d1 -= beta * s1 / sn; d2 -= beta * s2 / sn; d3 -= beta * s3 / sn; d4 -= beta * s4 / sn;
    }
  }
  q.w += d1 * dt; q.x += d2 * dt; q.y += d3 * dt; q.z += d4 * dt;
  const float qn = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  q.w /= qn; q.x /= qn; q.y /= qn; q.z /= qn;
}

// ---- starting hold ("tare") ------------------------------------------------------------
// Same rules as tools/swole/tare.py: 3 s with no movement (shaking in place is fine);
// any movement restarts the count. Collects gravity and gyro bias from the hold.
class TareCheck {
 public:
  float holdS = 3.0f, accStdMax = 0.3f, accDevMax = 1.0f, gyrDevMax = 0.3f;

  void reset() { n_ = 0; for (int i = 0; i < 3; i++) { sa_[i] = sg_[i] = 0; } wn_ = 0; wi_ = 0; done_ = false; }
  bool done() const { return done_; }
  float elapsed(float t) const { return n_ ? t - t0_ : 0.0f; }
  // Returns true if the count had to restart because of movement.
  bool update(float t, const float a[3], const float g[3]) {
    if (done_) return false;
    bool moved = false;
    if (n_ >= 20) {
      for (int i = 0; i < 3; i++) {
        if (fabsf(a[i] - sa_[i] / n_) > accDevMax) moved = true;
      }
      float dg = 0;
      for (int i = 0; i < 3; i++) { float d = g[i] - sg_[i] / n_; dg += d * d; }
      if (sqrtf(dg) > gyrDevMax) moved = true;
    }
    // 0.25 s window std per axis
    for (int i = 0; i < 3; i++) win_[wi_][i] = a[i];
    wi_ = (wi_ + 1) % W; if (wn_ < W) wn_++;
    if (!moved && wn_ >= 10) {
      for (int i = 0; i < 3 && !moved; i++) {
        float m = 0, v = 0;
        for (int k = 0; k < wn_; k++) m += win_[k][i];
        m /= wn_;
        for (int k = 0; k < wn_; k++) { float d = win_[k][i] - m; v += d * d; }
        if (sqrtf(v / wn_) > accStdMax) moved = true;
      }
    }
    if (moved) {
      const bool announce = n_ > 0 && t - t0_ >= 0.3f;
      n_ = 0; for (int i = 0; i < 3; i++) sa_[i] = sg_[i] = 0;
      return announce;
    }
    if (n_ == 0) t0_ = t;
    n_++;
    for (int i = 0; i < 3; i++) { sa_[i] += a[i]; sg_[i] += g[i]; }
    if (t - t0_ >= holdS) done_ = true;
    return false;
  }
  void gravity(float out[3]) const { for (int i = 0; i < 3; i++) out[i] = sa_[i] / n_; }
  void gyroBias(float out[3]) const { for (int i = 0; i < 3; i++) out[i] = sg_[i] / n_; }

 private:
  static constexpr int W = 50;
  float win_[W][3];
  int wn_ = 0, wi_ = 0;
  uint32_t n_ = 0;
  float t0_ = 0, sa_[3] = {0, 0, 0}, sg_[3] = {0, 0, 0};
  bool done_ = false;
};

// ---- rep tracking -----------------------------------------------------------------------

struct Params {
  float quietAccThr = 0.20f, quietGyrThr = 0.15f, quietMinS = 0.08f;   // candidate stop
  float deadAccThr = 0.06f, deadGyrThr = 0.05f, deadMinS = 0.10f;      // certainly stopped
  float zuptVGate = 0.10f;          // a quiet period counts if speed there is below this
  float longStillS = 1.5f;          // ...or if it stays dead still this long (a real rest)
  float rotMinDeg = 30.0f;          // rotation turnaround: swing at least this each way...
  float rotAxisMinFrac = 0.7f;      // ...about one dominant axis
  float rotMovingRadS = 0.5f;
  float betaStill = 0.3f, betaMove = 0.005f;
  float minSegM = 0.05f;            // a movement smaller than this (~2 in) is not a rep half
  float negVThr = 0.02f;            // negative = time moving faster than this
};

struct Rep {
  float travelM;   // distance covered by the lowering half
  float negS;      // lowering time
  float tEnd;      // when the rep ended (back where it started), s
};

class Tracker {
 public:
  Params p;
  uint32_t anchors = 0, turnarounds = 0, overflows = 0;

  void begin(const float gravity[3], const float gyroBias[3]) {
    q_ = quatFromAccel(gravity);
    gMag_ = sqrtf(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
    for (int i = 0; i < 3; i++) { bias_[i] = gyroBias[i]; theta_[i] = 0; axis_[i] = (i == 0); }
    for (int i = 0; i < 9; i++) cov_[i] = 0;
    movingN_ = 0; zzInit_ = false; dir_ = 0; n_ = 0; absN_ = 0; tLast_ = -1;
    quietLen_ = 0; deadLen_ = 0; deadAnchored_ = false;
    startDir_ = 0; haveOut_ = false; outDisp_ = 0; outMove_ = 0; smI_ = 0; smN_ = 0;
  }

  // Feed one calibrated sample (m/s^2, rad/s). Returns true when a rep just finished.
  bool update(float t, const float acc[3], const float gyrRaw[3], Rep& out) {
    const float dt = tLast_ < 0 ? 0.005f : t - tLast_;
    tLast_ = t;
    float g[3];
    for (int i = 0; i < 3; i++) g[i] = gyrRaw[i] - bias_[i];
    const float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    const float gn = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);

    // 10-sample moving average of |a|-g and |gyro| for stop detection
    smA_[smI_] = fabsf(an - gMag_); smG_[smI_] = gn;
    smI_ = (smI_ + 1) % SM; if (smN_ < SM) smN_++;
    float accDev = 0, gyrDev = 0;
    for (int k = 0; k < smN_; k++) { accDev += smA_[k]; gyrDev += smG_[k]; }
    accDev /= smN_; gyrDev /= smN_;
    const bool quiet = accDev < p.quietAccThr && gyrDev < p.quietGyrThr;
    const bool dead = accDev < p.deadAccThr && gyrDev < p.deadGyrThr;

    madgwickStep(q_, g, acc, quiet ? p.betaStill : p.betaMove, dt);
    float r[3];
    upRow(q_, r);
    const float accLin = r[0] * acc[0] + r[1] * acc[1] + r[2] * acc[2] - gMag_;

    if (n_ >= BUF) {                      // no anchor for 15 s: tracking is lost, restart
      overflows++;
      n_ = 0;
    }
    for (int i = 0; i < 3; i++) theta_[i] += g[i] * dt;
    bt_[n_] = t; ba_[n_] = accLin;
    for (int i = 0; i < 3; i++) bth_[n_][i] = theta_[i];
    n_++; absN_++;
    bool repDone = false;

    // --- stops ---
    if (quiet) {
      if (quietLen_ == 0) { quietStart_ = absN_ - 1; quietT0_ = t; }
      quietLen_++;
      if (dead) { if (deadLen_ == 0) deadT0_ = t; deadLen_++; } else { deadLen_ = 0; }
      if (!deadAnchored_ && deadLen_ > 0 && t - deadT0_ >= p.deadMinS) {
        // The sensor feels nothing - but a smooth, steady lowering with no rotation
        // feels like nothing too. Only call it a stop if the tracked speed agrees, or if
        // it has stayed dead still far longer than any steady movement could last.
        const uint32_t s = absN_ - deadLen_;
        if (fabsf(velocityAt(s)) < p.zuptVGate || t - deadT0_ >= p.longStillS) {
          repDone |= anchorAt(s, out);
          deadAnchored_ = true;
        }
      }
    } else if (quietLen_ > 0) {
      const uint32_t end = absN_ - 1;     // first non-quiet sample
      if (deadAnchored_) {
        repDone |= anchorAt(end - 1, out);  // ...and where the stop ended
      } else if (t - quietT0_ >= p.quietMinS) {
        const uint32_t mid = quietStart_ + quietLen_ / 2;
        if (fabsf(velocityAt(mid)) < p.zuptVGate) repDone |= anchorAt(mid, out);
      }
      quietLen_ = 0; deadLen_ = 0; deadAnchored_ = false;
    }

    // --- rotation turnarounds ---
    if (gn > p.rotMovingRadS) {
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) cov_[3 * i + j] += g[i] * g[j];
      movingN_++;
      float v[3] = {0, 0, 0};                 // one power-iteration step per moving sample
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) v[i] += cov_[3 * i + j] * axis_[j];
      const float vn = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
      if (vn > 1e-9f) for (int i = 0; i < 3; i++) axis_[i] = v[i] / vn;
    }
    const float tr = cov_[0] + cov_[4] + cov_[8];
    float lam = 0;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) lam += axis_[i] * cov_[3 * i + j] * axis_[j];
    if (movingN_ * dt >= 0.4f && tr > 0 && lam / tr >= p.rotAxisMinFrac) {
      // zigzag: once the swing angle has come back rotMinDeg from its latest extreme,
      // that extreme was a turnaround (detected ~0.3 s late; the buffer covers that)
      const float ang = (theta_[0] * axis_[0] + theta_[1] * axis_[1] + theta_[2] * axis_[2]) * 57.29578f;
      const uint32_t now = absN_ - 1;
      if (!zzInit_) {
        // the swing axis only just became clear: look back over the swing so far (the
        // buffer reaches back to the last anchor, e.g. the end of the tare) so the top
        // of the very first rep isn't missed
        zzInit_ = true; dir_ = 0;
        const uint32_t start = absN_ - n_;
        hi_ = lo_ = ang; hiIdx_ = loIdx_ = now;
        for (int k = 0; k < n_; k++) {
          const float a = (bth_[k][0] * axis_[0] + bth_[k][1] * axis_[1] + bth_[k][2] * axis_[2]) * 57.29578f;
          if (a > hi_) { hi_ = a; hiIdx_ = start + k; }
          if (a < lo_) { lo_ = a; loIdx_ = start + k; }
        }
      }
      if (ang > hi_) { hi_ = ang; hiIdx_ = now; }
      if (ang < lo_) { lo_ = ang; loIdx_ = now; }
      if (dir_ >= 0 && ang < hi_ - p.rotMinDeg) {           // peak passed
        turnarounds++; repDone |= anchorAt(hiIdx_, out);
        dir_ = -1; lo_ = ang; loIdx_ = now;
      } else if (dir_ <= 0 && ang > lo_ + p.rotMinDeg) {    // trough passed
        turnarounds++; repDone |= anchorAt(loIdx_, out);
        dir_ = 1; hi_ = ang; hiIdx_ = now;
      }
    }
    return repDone;
  }

 private:
  static constexpr int BUF = 3000;        // 15 s at 200 Hz (fits ESP32 static RAM)
  static constexpr int SM = 10;

  // integrated (uncorrected) velocity from the last anchor to absolute sample idx
  float velocityAt(uint32_t idx) const {
    const uint32_t start = absN_ - n_;
    if (idx < start) return 0;
    const uint32_t k = idx - start;
    float v = 0;
    for (uint32_t i = 1; i <= k && i < (uint32_t)n_; i++) v += 0.5f * (ba_[i] + ba_[i - 1]) * (bt_[i] - bt_[i - 1]);
    return v;
  }

  // Velocity is 0 at absolute sample idx: close the segment since the last anchor.
  bool anchorAt(uint32_t idx, Rep& out) {
    const uint32_t start = absN_ - n_;
    if (idx <= start || idx >= absN_) return false;     // stale or out of order
    const int k = (int)(idx - start);
    anchors++;
    // integrate velocity 0..k, remove its linear drift so v(k) = 0, then displacement
    float v = 0, vEnd;
    static float vel[BUF];
    vel[0] = 0;
    for (int i = 1; i <= k; i++) { v += 0.5f * (ba_[i] + ba_[i - 1]) * (bt_[i] - bt_[i - 1]); vel[i] = v; }
    vEnd = v;
    // drift-corrected velocity and position over the segment
    static float pos[BUF];
    pos[0] = 0;
    for (int i = 1; i <= k; i++) {
      vel[i] -= vEnd * (float)i / (float)k;
      pos[i] = pos[i - 1] + 0.5f * (vel[i] + vel[i - 1]) * (bt_[i] - bt_[i - 1]);
    }
    // Split at significant highs/lows: a stop can be missed (e.g. shaking at the top),
    // leaving a whole rep inside one segment - its top is where the position peaks.
    int cuts[16], nc = 0;
    cuts[nc++] = 0;
    int dir = 0, hiI = 0, loI = 0;
    for (int i = 1; i <= k; i++) {
      if (pos[i] > pos[hiI]) hiI = i;
      if (pos[i] < pos[loI]) loI = i;
      if (dir >= 0 && pos[hiI] - pos[i] > p.minSegM && hiI > cuts[nc - 1]) {
        if (nc < 15) cuts[nc++] = hiI;
        dir = -1; loI = i;
      } else if (dir <= 0 && pos[i] - pos[loI] > p.minSegM && loI > cuts[nc - 1]) {
        if (nc < 15) cuts[nc++] = loI;
        dir = 1; hiI = i;
      }
    }
    if (cuts[nc - 1] != k) cuts[nc++] = k;
    bool repDone = false;
    for (int c = 1; c < nc; c++) {
      const int a = cuts[c - 1], b = cuts[c];
      int firstMove = -1, lastMove = -1;
      for (int i = a + 1; i <= b; i++)
        if (fabsf(vel[i]) > p.negVThr) { if (firstMove < 0) firstMove = i; lastMove = i; }
      const float moveS = firstMove >= 0 ? bt_[lastMove] - bt_[firstMove] : 0.0f;
      repDone |= onSegment(pos[b] - pos[a], moveS, bt_[b], out);
    }
    // drop the closed segment; the anchor sample starts the next one
    memmove(bt_, bt_ + k, sizeof(float) * (n_ - k));
    memmove(ba_, ba_ + k, sizeof(float) * (n_ - k));
    memmove(bth_, bth_ + k, sizeof(bth_[0]) * (n_ - k));
    n_ -= k;
    return repDone;
  }

  bool onSegment(float disp, float moveS, float tEnd, Rep& out) {
#ifdef REPTRACK_DEBUG
    printf("    seg end %6.2f s  disp %+6.1f in  moving %.2f s\n", tEnd, disp / 0.0254f, moveS);
#endif
    if (fabsf(disp) <= p.minSegM) return false;          // not a real movement
    const int dir = disp > 0 ? 1 : -1;
    if (startDir_ == 0) startDir_ = dir;                 // first movement: reps start this way
    if (dir == startDir_) {
      // outbound half; consecutive pieces of it (a stop mid-way) add up
      if (haveOut_) { outDisp_ += disp; outMove_ += moveS; }
      else { haveOut_ = true; outDisp_ = disp; outMove_ = moveS; }
      return false;
    }
    if (haveOut_) {
      // coming back: the rep is complete. Grade the LOWERING half: for reps that start
      // at the bottom that's this half, for reps that start at the top it's the first.
      haveOut_ = false;
      const bool backIsLowering = dir < 0;
      out.travelM = backIsLowering ? -disp : -outDisp_;
      out.negS = backIsLowering ? moveS : outMove_;
      out.tEnd = tEnd;
      return true;
    }
    return false;
  }

  Quat q_;
  float gMag_ = 9.80665f, bias_[3] = {0, 0, 0};
  float bt_[BUF], ba_[BUF];
  float bth_[BUF][3];   // integrated rotation per sample (for looking back over the swing)
  int n_ = 0;
  uint32_t absN_ = 0;
  float tLast_ = -1;
  float smA_[SM], smG_[SM];
  int smI_ = 0, smN_ = 0;
  uint32_t quietStart_ = 0, quietLen_ = 0, deadLen_ = 0;
  float quietT0_ = 0, deadT0_ = 0;
  bool deadAnchored_ = false;
  float theta_[3] = {0, 0, 0}, axis_[3] = {1, 0, 0}, cov_[9] = {0};
  uint32_t movingN_ = 0;
  bool zzInit_ = false;
  int dir_ = 0;         // swing direction: 0 unknown, 1 rising, -1 falling
  float hi_ = 0, lo_ = 0;
  uint32_t hiIdx_ = 0, loIdx_ = 0;
  int startDir_ = 0;            // +1 reps start going up (curl), -1 going down (press)
  bool haveOut_ = false;
  float outDisp_ = 0, outMove_ = 0;
};

}  // namespace reptrack
