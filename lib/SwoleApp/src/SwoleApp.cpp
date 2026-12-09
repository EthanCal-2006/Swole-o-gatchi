#include "SwoleApp.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace swoleapp {

namespace {
// the 6-face calibration from tools/calibrate_imu.py, used while none is saved on the board
const float FALLBACK_B[3] = {0.45304f, -0.16570f, -1.96843f};
const float FALLBACK_S[3] = {0.99813f, 1.00480f, 0.98694f};
}  // namespace

void App::begin(Sink& sink, const imucal::AccelCal& saved) {
  sink_ = &sink;
  accelCal_ = saved;
  state_ = State::Idle;
  sampleCount_ = 0;
  blinkCount_ = 0;
  needStart_ = false;
  calDown_ = calHoldFired_ = false;
  autoStopLed_ = false;
  setNum_ = 0;
}

void App::say(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf_, sizeof buf_, fmt, ap);
  va_end(ap);
  sink_->line(buf_);
}

void App::setState(State s) {
  state_ = s;
  autoStopLed_ = false;
  if (s != State::Set) blinkCount_ = 0;    // a pending grade blink never masks a state pattern
}

// key=value form so tools/logger.py stores it in the CSV header as metadata
void App::printCal() {
  if (accelCal_.isIdentity()) {
    say("# acc_cal=none (send 'c' to calibrate)");
    return;
  }
  say("# acc_cal_offset=%.4f,%.4f,%.4f", accelCal_.b[0], accelCal_.b[1], accelCal_.b[2]);
  say("# acc_cal_scale=%.5f,%.5f,%.5f", accelCal_.s[0], accelCal_.s[1], accelCal_.s[2]);
}

// ---- inputs ---------------------------------------------------------------------------

void App::command(char c, uint32_t ms) {
  ms_ = ms;
  switch (c) {
    case 'r': startRecording(); break;
    case 's': stopRecording(); break;
    case 'i':
      printCal();
      say("# commands: r=record s=stop i=info c=calibrate x=abort-cal z=erase-cal");
      break;
    case 'c': startCalibration(); break;
    case 'x':
      if (state_ == State::Calibrating || state_ == State::CalWaiting) endCalibration("# CAL ABORTED");
      break;
    case 'z':
      sink_->eraseCal();
      accelCal_ = imucal::AccelCal();
      say("# calibration erased");
      printCal();
      break;
    default: break;
  }
}

// The set button starts a set and finishes it (summary, then ready for the next set with
// the same reference). It also cancels calibration. Anywhere else it only explains.
void App::setButton(uint32_t ms) {
  ms_ = ms;
  switch (state_) {
    case State::Recording:
      say("# button ignored while recording/calibrating");
      break;
    case State::CalWaiting:
    case State::Calibrating:
      endCalibration("# CAL ABORTED");
      break;
    case State::Idle: say("# press the start button to begin (tare + reference reps)"); break;
    case State::Tare:
    case State::Reference: say("# finish the reference reps first (the start button cancels)"); break;
    case State::Waiting: enterApp(State::Set); break;
    case State::Set:
      printSummary();
      say("# APP SET DONE");
      enterApp(State::Waiting);
      break;
  }
}

// The start button. A short press (released within 1 s) starts the session, cancels it
// during tare/reference, or ends it while waiting; mid-set it is ignored so a bump can't
// lose the set. A 5 s hold enters calibration mode from any state (see tick()); a press
// while calibration is waiting starts the capture.
void App::startButton(bool down, uint32_t ms) {
  ms_ = ms;
  calDown_ = down;
  if (!down) {
    if (!calHoldFired_ && ms - calPressMs_ < START_PRESS_MS) startPress();
    calHoldFired_ = true;          // one press, one action
    return;
  }
  calPressMs_ = ms;
  calHoldFired_ = false;
  if (state_ == State::CalWaiting) {
    calHoldFired_ = true;          // this press starts the capture; holding it on does nothing more
    startCalibration();
  }
}

void App::startPress() {
  switch (state_) {
    case State::Idle:
      say("# APP START");
      printCal();                      // header for a recording PC: which calibration the data has
      needStart_ = true;
      enterApp(State::Tare);
      break;
    case State::Tare:
    case State::Reference: endApp("cancelled"); break;
    case State::Waiting: endApp("session ended"); break;
    case State::Set: say("# finish the set with the set button first"); break;
    case State::Recording: say("# button ignored while recording/calibrating"); break;
    case State::CalWaiting:
    case State::Calibrating: break;
  }
}

void App::tick(uint32_t ms) {
  if (!calDown_ || calHoldFired_ || ms - calPressMs_ < CAL_HOLD_MS) return;
  calHoldFired_ = true;
  ms_ = ms;
  switch (state_) {
    case State::CalWaiting:
    case State::Calibrating: return;                 // already calibrating
    case State::Tare:
    case State::Reference:
    case State::Waiting:
    case State::Set: endApp("calibration"); break;   // a set prints its summary first
    case State::Recording: stopRecording(); break;
    case State::Idle: break;
  }
  setState(State::CalWaiting);
  say("# CAL READY: press the start button to begin, set button to cancel");
}

void App::sample(uint32_t us, const float rawAcc[3], const float gyr[3]) {
  ms_ = us / 1000;
  switch (state_) {
    case State::Calibrating: calibrationStep(rawAcc, gyr); break;
    case State::Tare:
    case State::Reference:
    case State::Waiting:
    case State::Set: appStep(us, rawAcc, gyr); break;
    case State::Recording: {
      float ac[3];
      accelCal_.apply(rawAcc, ac);
      say("D,%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f", (unsigned long)us, ac[0], ac[1], ac[2], gyr[0], gyr[1],
          gyr[2]);
      sampleCount_++;
      break;
    }
    default: break;
  }
}

// ---- recording ------------------------------------------------------------------------

void App::startRecording() {
  if (state_ != State::Idle && state_ != State::Recording) {
    say("# busy - finish calibration ('x') or end the session (start button) first");
    return;
  }
  setState(State::Recording);
  sampleCount_ = 0;
  say("# REC START");
  printCal();
  say("# columns: t_us,ax,ay,az,gx,gy,gz");
}

void App::stopRecording() {
  if (state_ != State::Recording) return;
  setState(State::Idle);
  say("# REC STOP samples=%lu", (unsigned long)sampleCount_);
}

// ---- 6-face calibration ---------------------------------------------------------------

void App::startCalibration() {
  if (state_ != State::Idle && state_ != State::Recording && state_ != State::Calibrating &&
      state_ != State::CalWaiting) {
    say("# busy with a session - end it with the start button first");
    return;
  }
  if (state_ == State::Recording) stopRecording();
  setState(State::Calibrating);
  calWindow_.reset();
  calFaces_.clear();
  calArmed_ = true;
  say("# CAL START: rest the sensor still on each of its 6 sides, ~2 s each.");
  say("#   Faces are captured automatically. Send 'x' to abort.");
}

void App::endCalibration(const char* msg) {
  setState(State::Idle);
  say("%s", msg);
}

void App::finishCalibration() {
  float poses[imucal::NUM_FACES][3];
  for (int f = 0; f < imucal::NUM_FACES; f++) memcpy(poses[f], calFaces_.pose(f), sizeof(poses[f]));
  imucal::AccelCal fitted;
  const float rms = imucal::fitAccelCal(poses, imucal::NUM_FACES, fitted);
  say("# CAL fit rms=%.4f m/s^2", rms);
  if (!imucal::plausible(fitted, rms)) {
    say("# CAL REJECTED (offset %.2f,%.2f,%.2f scale %.3f,%.3f,%.3f) - "
        "keep the sensor dead still on each face and try 'c' again",
        fitted.b[0], fitted.b[1], fitted.b[2], fitted.s[0], fitted.s[1], fitted.s[2]);
    endCalibration("# CAL FAILED");
    return;
  }
  accelCal_ = fitted;
  sink_->saveCal(accelCal_);
  printCal();
  endCalibration("# CAL DONE (saved to flash)");
}

// One calibration sample: raw (uncalibrated) accel + gyro.
void App::calibrationStep(const float a[3], const float g[3]) {
  if (!calWindow_.update(a, g)) return;          // window not full yet
  if (!calWindow_.still()) { calArmed_ = true; return; }
  if (!calArmed_) return;                        // same pose as the last capture
  const int f = calFaces_.add(calWindow_.meanAcc());
  if (f < 0) {
    say("# CAL pose is not flat on a face - lay it on a side");
    return;
  }
  calArmed_ = false;
  const float* m = calWindow_.meanAcc();
  int n = snprintf(buf_, sizeof buf_, "# CAL got %s (%.3f, %.3f, %.3f)  %d/6  missing:", imucal::faceName(f),
                   m[0], m[1], m[2], calFaces_.count());
  for (int k = 0; k < imucal::NUM_FACES && n < (int)sizeof buf_; k++)
    if (!calFaces_.has(k)) n += snprintf(buf_ + n, sizeof buf_ - n, " %s", imucal::faceName(k));
  sink_->line(buf_);
  if (calFaces_.complete()) finishCalibration();
}

// ---- app stages -----------------------------------------------------------------------

void App::calibrated(const float a[3], float out[3]) const {
  if (!accelCal_.isIdentity()) { accelCal_.apply(a, out); return; }
  for (int i = 0; i < 3; i++) out[i] = FALLBACK_S[i] * (a[i] - FALLBACK_B[i]);
}

void App::enterApp(State s) {
  setState(s);
  if (s == State::Tare) {
    tare_.reset();
    setNum_ = 0;
    say("# APP TARE: hold the weight still for 3 s...");
  } else if (s == State::Reference) {
    refCount_ = 0;
    say("# APP REFERENCE: give 5 solid, controlled reps (full range, controlled negative)");
  } else if (s == State::Waiting) {
    say("# APP READY: reference %.1f in, negative %.2f s - press the set button to start a set",
        reference_.romM / swole::M_PER_IN, reference_.negS);
  } else {
    setReps_ = 0;
    setCounts_[0] = setCounts_[1] = setCounts_[2] = 0;
    setNum_++;
    hasGrade_ = false;
    say("# APP SET: go! (press the set button when done)");
  }
}

void App::printSummary() {
  if (state_ == State::Set && setReps_ > 0)
    say("# APP SUMMARY: %d reps - %d good, %d decent, %d bad", setReps_,
        setCounts_[(int)swole::Grade::Good], setCounts_[(int)swole::Grade::Decent],
        setCounts_[(int)swole::Grade::Bad]);
}

void App::endApp(const char* why, const char* note) {
  printSummary();
  if (note) say("%s", note);
  say("# APP END (%s)", why);
  setState(State::Idle);
}

void App::appStep(uint32_t us, const float raw[3], const float g[3]) {
  if (needStart_) { appStartUs_ = us; needStart_ = false; }
  float a[3];
  calibrated(raw, a);
  const float t = (us - appStartUs_) * 1e-6f;
  if (sink_->wantsData()) {           // same columns as the 'r' recording mode
    float ac[3];
    accelCal_.apply(raw, ac);
    snprintf(buf_, sizeof buf_, "D,%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f", (unsigned long)us, ac[0], ac[1], ac[2],
             g[0], g[1], g[2]);
    sink_->data(buf_);
  }
  if (state_ == State::Tare) {
    if (tare_.update(t, a, g)) say("# APP moved - hold still, restarting the count...");
    if (tare_.done()) {
      say("# tare_start_s=%.3f", t - tare_.elapsed(t));   // where the analyzer finds the still hold
      float grav[3], bias[3];
      tare_.gravity(grav);
      tare_.gyroBias(bias);
      tracker_.begin(grav, bias);
      monitor_.reset();
      enterApp(State::Reference);
    }
    return;
  }
  if (monitor_.update(t, a, g)) { autoStop(); return; }
  reptrack::Rep rep;
  if (tracker_.update(t, a, g, rep)) onRep(rep);
}

// Absurd movement (drop, tumble, rolled over): end the set; reps graded so far stand.
void App::autoStop() {
  char note[160];
  snprintf(note, sizeof note, "# APP AUTO-STOP: %s", monitor_.reason());
  say("# auto_stop_s=%.3f", monitor_.onsetT());           // the analyzer ignores everything after
  say("# auto_stop_reason=%s", monitor_.reason());
  endApp("auto-stop", note);
  autoStopLed_ = true;
  autoStopMs_ = ms_;
}

void App::onRep(const reptrack::Rep& r) {
  const swole::RepMetrics m{r.travelM, 0.0f, 0.0f, r.negS};
  if (state_ == State::Reference) {
    refReps_[refCount_++] = m;
    say("# REF %d/5  travel %.1f in  negative %.2f s", refCount_, r.travelM / swole::M_PER_IN, r.negS);
    if (refCount_ == swole::DEFAULT_REF_REPS) {
      uint16_t used = 0;
      reference_ = swole::referenceCalibration(refReps_, refCount_, swole::Rules(), &used);
      if (__builtin_popcount(used) < 3) {
        say("# REF the reference reps didn't agree with each other - give 5 more");
        refCount_ = 0;
        return;
      }
      enterApp(State::Waiting);
    }
  } else if (state_ == State::Set) {
    const swole::RepScore s = swole::scoreRep(m, reference_);
    setReps_++;
    setCounts_[(int)s.grade]++;
    lastGrade_ = s.grade;
    hasGrade_ = true;
    showGrade(s.grade);
    say("# REP %d  %-6s travel %.1f in (ref %.1f)  negative %.2f s (ref %.2f)", setReps_,
        swole::gradeName(s.grade), r.travelM / swole::M_PER_IN, reference_.romM / swole::M_PER_IN, r.negS,
        reference_.negS);
  }
  // reps while Waiting (between reference and set) are tracked but not graded
}

// ---- screen ---------------------------------------------------------------------------

void App::screen(Screen& sc) const {
  sc = Screen();
#define PUT(field, ...) snprintf(sc.field, sizeof sc.field, __VA_ARGS__)
  switch (state_) {
    case State::Idle:
      if (autoStopLed_) {                                   // until the next action
        PUT(title, "STOPPED");
        PUT(hint, "%.21s", monitor_.reason());              // cut to the 21-char line
      } else {
        PUT(title, "IDLE");
        PUT(hint, "press START");
      }
      break;
    case State::Recording:
      PUT(title, "RECORDING");
      PUT(hint, "PC logging");
      break;
    case State::Tare:
      PUT(title, "HOLD STILL");
      PUT(hint, "3 s, then ref reps");
      break;
    case State::Reference:
      PUT(title, "REF REPS");
      PUT(big, "%d/%d", refCount_, swole::DEFAULT_REF_REPS);
      PUT(hint, "solid, controlled");
      break;
    case State::Waiting:
      if (setNum_ == 0) {
        PUT(title, "READY");
        PUT(hint, "press SET");
      } else {                                              // the finished set stays up
        PUT(title, "SET DONE");
        PUT(big, "%d", setReps_);
        PUT(hint, "G%d D%d B%d  SET=next", setCounts_[(int)swole::Grade::Good],
            setCounts_[(int)swole::Grade::Decent], setCounts_[(int)swole::Grade::Bad]);
      }
      break;
    case State::Set:
      PUT(title, "%s", hasGrade_ ? swole::gradeName(lastGrade_) : "GO!");
      PUT(big, "%d", setReps_);
      PUT(hint, "SET to finish");
      break;
    case State::CalWaiting:
      PUT(title, "CALIBRATE");
      PUT(hint, "press START");
      break;
    case State::Calibrating:
      PUT(title, "CALIBRATE");
      PUT(big, "%d/%d", calFaces_.count(), imucal::NUM_FACES);
      PUT(hint, "rest on each side");
      break;
  }
#undef PUT
}

// ---- LED ------------------------------------------------------------------------------

void App::showGrade(swole::Grade g) {
  blinkStartMs_ = ms_;
  if (g == swole::Grade::Good)        { blinkCount_ = 1; blinkOnMs_ = 800; blinkOffMs_ = 300; }
  else if (g == swole::Grade::Decent) { blinkCount_ = 2; blinkOnMs_ = 200; blinkOffMs_ = 200; }
  else                                { blinkCount_ = 3; blinkOnMs_ = 90;  blinkOffMs_ = 110; }
}

bool App::ledOn(uint32_t ms) const {
  if (blinkCount_) {
    const uint32_t period = blinkOnMs_ + blinkOffMs_, el = ms - blinkStartMs_;
    if (el < period * blinkCount_) return (el % period) < blinkOnMs_;
  }
  switch (state_) {
    case State::Idle:
      if (autoStopLed_ && ms - autoStopMs_ < 1000) return (ms % 100) < 50;   // just auto-stopped
      return (ms % 2000) < 150;                                    // slow heartbeat: press to start
    case State::Recording: return true;
    case State::Tare: return (ms % 200) < 100;                     // fast blink: hold still
    case State::Reference: return true;                            // solid: reference reps
    case State::Waiting: {                                         // double blink: press for the set
      const uint32_t ph = ms % 1500;
      return ph < 100 || (ph >= 250 && ph < 350);
    }
    case State::Set: return false;                                 // dark between grades
    case State::CalWaiting: {                                      // triple blink: press to calibrate
      const uint32_t ph = ms % 1500;
      return ph < 100 || (ph >= 250 && ph < 350) || (ph >= 500 && ph < 600);
    }
    case State::Calibrating: return (ms / 250) % 2 == 0;
  }
  return false;
}

}  // namespace swoleapp
