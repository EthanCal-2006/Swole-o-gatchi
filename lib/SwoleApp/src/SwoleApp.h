// SwoleApp — every decision the firmware makes, with no hardware in sight.
//
// main.cpp feeds it button presses, serial command characters and IMU samples, and
// carries out what it asks through a Sink (serial lines, save/erase calibration) and
// ledOn(). That keeps the whole device flow testable on the PC (test/test_swole_app).
//
// States:
//   Idle         nothing running (LED heartbeat)
//   Recording    serial 'r': streams D,... lines for tools/logger.py
//   Tare         app: hold still 3 s
//   Reference    app: 5 solid reference reps
//   Waiting      app: reference set, set button for the next working set
//   Set          app: every rep graded live; set button finishes it -> Waiting
//   CalWaiting   calibration armed, waiting for the start press
//   Calibrating  6-face accelerometer calibration in progress
#pragma once

#include <stdint.h>
#include <string.h>

#include <AnomalyMonitor.h>
#include <ImuCal.h>
#include <RepScorer.h>
#include <RepTracker.h>

namespace swoleapp {

enum class State { Idle, Recording, Tare, Reference, Waiting, Set, CalWaiting, Calibrating };

struct Sink {
  virtual void line(const char* text) = 0;               // one serial line, no trailing newline
  virtual void saveCal(const imucal::AccelCal& c) = 0;   // persist to flash
  virtual void eraseCal() = 0;
  // Data lines ("D,t_us,ax,ay,az,gx,gy,gz") of an app session, for a PC that records it
  // (tools/wifi_logger.py). Only produced while wantsData(), so idle boards skip the work.
  virtual void data(const char* text) { (void)text; }
  virtual bool wantsData() const { return false; }
  virtual ~Sink() = default;
};

// What the 128x64 OLED shows: only what's needed right now. A short title (text size 2,
// <= 10 chars), one big value (size 4, <= 5 chars, may be empty) and a hint line
// (size 1, <= 21 chars). Unused bytes stay zero, so two Screens compare with ==.
struct Screen {
  char title[11] = "";
  char big[6] = "";
  char hint[22] = "";
  bool operator==(const Screen& o) const {
    return !strcmp(title, o.title) && !strcmp(big, o.big) && !strcmp(hint, o.hint);
  }
  bool operator!=(const Screen& o) const { return !(*this == o); }
};

class App {
 public:
  void begin(Sink& sink, const imucal::AccelCal& saved);
  void setButton(uint32_t ms);                           // a press of the set button
  void startButton(bool down, uint32_t ms);              // debounced level of the start button
  void tick(uint32_t ms);                                // call every loop
  void command(char c, uint32_t ms);                     // r s i c x z
  void sample(uint32_t us, const float rawAcc[3], const float gyr[3]);
  bool sampling() const { return state_ != State::Idle && state_ != State::CalWaiting; }
  bool ledOn(uint32_t ms) const;
  void screen(Screen& out) const;
  State state() const { return state_; }
  const imucal::AccelCal& calibration() const { return accelCal_; }

 private:
  void say(const char* fmt, ...);
  void setState(State s);
  void printCal();
  void startRecording();
  void stopRecording();
  void startCalibration();
  void calibrationStep(const float a[3], const float g[3]);
  void finishCalibration();
  void endCalibration(const char* msg);
  void enterApp(State s);
  void startPress();
  void printSummary();
  void endApp(const char* why, const char* note = nullptr);
  void autoStop();
  void appStep(uint32_t us, const float raw[3], const float g[3]);
  void onRep(const reptrack::Rep& r);
  void calibrated(const float a[3], float out[3]) const;
  void showGrade(swole::Grade g);

  Sink* sink_ = nullptr;
  State state_ = State::Idle;
  imucal::AccelCal accelCal_;
  char buf_[160];
  uint32_t ms_ = 0;                // time of the latest input, for grade blinks

  // recording
  uint32_t sampleCount_ = 0;

  // start button: a short press (released within START_PRESS_MS) or a CAL_HOLD_MS hold
  static constexpr uint32_t START_PRESS_MS = 1000;
  static constexpr uint32_t CAL_HOLD_MS = 5000;
  bool calDown_ = false, calHoldFired_ = false;
  uint32_t calPressMs_ = 0;

  // calibration
  imucal::StillWindow calWindow_{200, 0.05f, 0.02f};   // 1 s still at 200 Hz
  imucal::FaceSet calFaces_{0.9f};                     // pose within ~25 deg of a face
  bool calArmed_ = true;                               // must see movement between captures

  // app
  reptrack::TareCheck tare_;
  reptrack::Tracker tracker_;
  swole::Calibration reference_ = {};
  swole::RepMetrics refReps_[swole::DEFAULT_REF_REPS];
  int refCount_ = 0, setReps_ = 0, setCounts_[3] = {0, 0, 0};
  int setNum_ = 0;                    // sets finished or running this session
  bool hasGrade_ = false;             // a rep has been graded in the current set
  swole::Grade lastGrade_ = swole::Grade::Bad;
  bool needStart_ = false;
  uint32_t appStartUs_ = 0;
  anomaly::AnomalyMonitor monitor_;   // auto-stop on absurd movement (after tare)
  bool autoStopLed_ = false;
  uint32_t autoStopMs_ = 0;

  // grade blinks
  uint32_t blinkStartMs_ = 0;
  uint8_t blinkCount_ = 0;
  uint16_t blinkOnMs_ = 0, blinkOffMs_ = 0;
};

}  // namespace swoleapp
