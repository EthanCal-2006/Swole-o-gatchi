// ImuCal — accelerometer offset + scale calibration (pure C++, no Arduino).
//
// Why not a simple "zero-g offset at startup"?  Lying still in ONE pose, the sensor
// sees gravity plus its error, and those can't be separated: reading 8.0 m/s^2 on Z
// could be a -1.8 offset or a 0.82 scale factor, and both are possible on cheap
// MPU-6050 boards. Holding the sensor still on all 6 faces gives the same 1 g from
// six directions, which pins down an offset AND a scale per axis.
//
// The fit is a least-squares "ellipsoid" fit: find b, s so that |s * (a - b)| = g in
// every pose. It does not need the faces to be perfectly level (a few degrees of
// tilt from header pins or a lumpy table is fine).
//
// Corrected reading:  a_cal[i] = s[i] * (a_raw[i] - b[i])
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace imucal {

constexpr float G = 9.80665f;

struct AccelCal {
  float b[3] = {0, 0, 0};   // offset, m/s^2 (in raw units)
  float s[3] = {1, 1, 1};   // scale, dimensionless
  void apply(const float in[3], float out[3]) const {
    for (int i = 0; i < 3; i++) out[i] = s[i] * (in[i] - b[i]);
  }
  bool isIdentity() const {
    for (int i = 0; i < 3; i++)
      if (b[i] != 0.0f || s[i] != 1.0f) return false;
    return true;
  }
};

// ---------------------------------------------------------------------------------
// Stillness over a fixed window of samples. Feed every sample; when the window is
// full, update() returns true and still()/meanAcc() describe that window.
// Tuning:
//   accStdMax  per-axis accel std-dev limit. Sensor noise is ~0.02 m/s^2; a hand
//              or a bumped table is 0.1+.
//   gyrStdMax  per-axis gyro std-dev limit (rad/s). Uses std-dev, not magnitude,
//              so the (uncalibrated) gyro bias doesn't matter. Noise is ~0.001.
class StillWindow {
 public:
  StillWindow(int n, float accStdMax = 0.05f, float gyrStdMax = 0.02f)
      : n_(n), accStdMax_(accStdMax), gyrStdMax_(gyrStdMax) { reset(); }

  void reset() {
    count_ = 0;
    memset(sa_, 0, sizeof(sa_)); memset(qa_, 0, sizeof(qa_));
    memset(sg_, 0, sizeof(sg_)); memset(qg_, 0, sizeof(qg_));
  }

  bool update(const float a[3], const float g[3]) {
    for (int i = 0; i < 3; i++) {
      sa_[i] += a[i]; qa_[i] += (double)a[i] * a[i];
      sg_[i] += g[i]; qg_[i] += (double)g[i] * g[i];
    }
    if (++count_ < n_) return false;
    still_ = true;
    for (int i = 0; i < 3; i++) {
      mean_[i] = (float)(sa_[i] / n_);
      if (stdOf(sa_[i], qa_[i]) > accStdMax_ || stdOf(sg_[i], qg_[i]) > gyrStdMax_) still_ = false;
    }
    reset();
    return true;
  }

  bool still() const { return still_; }
  const float* meanAcc() const { return mean_; }

 private:
  float stdOf(double s, double q) const {
    double v = q / n_ - (s / n_) * (s / n_);
    return v > 0 ? (float)sqrt(v) : 0.0f;
  }
  int n_, count_ = 0;
  float accStdMax_, gyrStdMax_;
  double sa_[3], qa_[3], sg_[3], qg_[3];
  float mean_[3] = {0, 0, 0};
  bool still_ = false;
};

// ---------------------------------------------------------------------------------
// Collects one averaged still reading per face: +X, -X, +Y, -Y, +Z, -Z (axis pointing up).
enum Face : uint8_t { PX, NX, PY, NY, PZ, NZ, NUM_FACES };
inline const char* faceName(int f) {
  static const char* names[] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
  return (f >= 0 && f < NUM_FACES) ? names[f] : "?";
}

class FaceSet {
 public:
  // minAlign: the dominant axis must carry this fraction of |a| (0.9 ~ within 25 deg).
  explicit FaceSet(float minAlign = 0.9f) : minAlign_(minAlign) { clear(); }
  void clear() { memset(have_, 0, sizeof(have_)); }

  // Returns the face this pose was stored as, or -1 if it isn't close to any face.
  int add(const float a[3]) {
    int ax = 0;
    for (int i = 1; i < 3; i++)
      if (fabsf(a[i]) > fabsf(a[ax])) ax = i;
    float norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (norm < 1e-3f || fabsf(a[ax]) < minAlign_ * norm) return -1;
    int f = ax * 2 + (a[ax] < 0 ? 1 : 0);
    memcpy(pose_[f], a, sizeof(pose_[f]));
    have_[f] = true;
    return f;
  }
  bool has(int f) const { return have_[f]; }
  int count() const { int c = 0; for (bool h : have_) c += h; return c; }
  bool complete() const { return count() == NUM_FACES; }
  const float* pose(int f) const { return pose_[f]; }

 private:
  float minAlign_;
  bool have_[NUM_FACES];
  float pose_[NUM_FACES][3];
};

// ---------------------------------------------------------------------------------
// Gauss-Newton fit of b, s to n still poses so that |s*(a-b)| = g for all of them.
// Returns the RMS residual in m/s^2 (or -1 if the system was singular).
inline float fitAccelCal(const float (*poses)[3], int n, AccelCal& out, float g = G) {
  double p[6] = {0, 0, 0, 1, 1, 1};   // b0 b1 b2 s0 s1 s2
  double meanNorm = 0;
  for (int k = 0; k < n; k++)
    meanNorm += sqrt((double)poses[k][0] * poses[k][0] + (double)poses[k][1] * poses[k][1] +
                     (double)poses[k][2] * poses[k][2]);
  meanNorm /= n;
  for (int i = 0; i < 3; i++) p[3 + i] = g / meanNorm;

  double rms = 0;
  for (int it = 0; it < 50; it++) {
    double JtJ[6][7] = {};            // augmented with -J^T r in column 6
    double sse = 0;
    for (int k = 0; k < n; k++) {
      double d[3], u[3], nu = 0;
      for (int i = 0; i < 3; i++) {
        d[i] = poses[k][i] - p[i];
        u[i] = p[3 + i] * d[i];
        nu += u[i] * u[i];
      }
      nu = sqrt(nu);
      if (nu < 1e-9) return -1;
      double r = nu - g, J[6];
      for (int i = 0; i < 3; i++) {
        J[i] = -p[3 + i] * u[i] / nu;     // dr/db_i
        J[3 + i] = d[i] * u[i] / nu;      // dr/ds_i
      }
      for (int a = 0; a < 6; a++) {
        for (int c = 0; c < 6; c++) JtJ[a][c] += J[a] * J[c];
        JtJ[a][6] -= J[a] * r;
      }
      sse += r * r;
    }
    rms = sqrt(sse / n);
    for (int a = 0; a < 6; a++) JtJ[a][a] *= 1.0 + 1e-9;   // tiny damping
    // Gaussian elimination with partial pivoting
    for (int c = 0; c < 6; c++) {
      int piv = c;
      for (int r = c + 1; r < 6; r++)
        if (fabs(JtJ[r][c]) > fabs(JtJ[piv][c])) piv = r;
      if (fabs(JtJ[piv][c]) < 1e-12) return -1;
      if (piv != c)
        for (int k = 0; k < 7; k++) { double t = JtJ[c][k]; JtJ[c][k] = JtJ[piv][k]; JtJ[piv][k] = t; }
      for (int r = c + 1; r < 6; r++) {
        double f = JtJ[r][c] / JtJ[c][c];
        for (int k = c; k < 7; k++) JtJ[r][k] -= f * JtJ[c][k];
      }
    }
    double dp[6];
    for (int r = 5; r >= 0; r--) {
      double v = JtJ[r][6];
      for (int k = r + 1; k < 6; k++) v -= JtJ[r][k] * dp[k];
      dp[r] = v / JtJ[r][r];
    }
    double step = 0;
    for (int a = 0; a < 6; a++) { p[a] += dp[a]; step += dp[a] * dp[a]; }
    if (step < 1e-14) break;
  }
  // final residual at the converged parameters
  double sse = 0;
  for (int k = 0; k < n; k++) {
    double nu = 0;
    for (int i = 0; i < 3; i++) { double u = p[3 + i] * (poses[k][i] - p[i]); nu += u * u; }
    sse += (sqrt(nu) - g) * (sqrt(nu) - g);
  }
  rms = sqrt(sse / n);
  for (int i = 0; i < 3; i++) { out.b[i] = (float)p[i]; out.s[i] = (float)p[3 + i]; }
  return (float)rms;
}

// Plausibility limits for a fitted calibration (reject a fit from bad poses).
inline bool plausible(const AccelCal& c, float rms) {
  if (rms < 0 || rms > 0.1f) return false;               // poses disagree: someone moved
  for (int i = 0; i < 3; i++) {
    if (fabsf(c.b[i]) > 3.0f) return false;              // > ~0.3 g offset
    if (c.s[i] < 0.7f || c.s[i] > 1.4f) return false;    // > 30-40% scale error
  }
  return true;
}

}  // namespace imucal
