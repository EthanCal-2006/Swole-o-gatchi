// Swole-o-gatchi — rep logger firmware (ESP32 DevKit + GY-521 / MPU-6050)
//
// Streams IMU samples at 200 Hz over USB serial while recording.
// Serial commands (send a single character):
//   r  start recording   (LED on)
//   s  stop recording    (LED off)
//   i  print sensor info + calibration
//   c  start 6-face accelerometer calibration (see below)
//   x  abort calibration
//   z  erase saved calibration (back to raw readings)
//
// Output lines:
//   # ...                                   comments / status
//   D,t_us,ax,ay,az,gx,gy,gz                data (m/s^2, rad/s); accel is calibrated
//
// 6-face calibration ('c'): rest the sensor still on each of its 6 sides (any order,
// ~2 s each, flat-ish table is fine). Each face is captured automatically once it has
// been still for 1 s; the LED blinks while calibrating. After all 6, offset and scale
// per axis are fitted and saved to flash (NVS), so this only has to be done once.
//
// Talks to the MPU-6050 registers directly (no library), so clone chips
// such as the MPU-6500 that report a different WHO_AM_I still work.
//
// ON-DEVICE APP (PROTOTYPE): button between GPIO5 and GND.
//   press -> TARE: hold still 3 s (fast blink; restarts if you move)
//         -> REFERENCE: 5 solid reps (LED on)
//         -> WAITING (double blink)
//   press -> WORKING SET: every rep graded live against the reference
//            LED: 1 long blink = GOOD, 2 = DECENT, 3 fast = BAD; also printed as "# REP ..."
//   press -> set summary, back to idle (slow blink)
// Pressing during tare/reference cancels back to idle.

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include <ImuCal.h>
#include <RepScorer.h>
#include <RepTracker.h>

namespace {

constexpr uint8_t PIN_SDA = 21;
constexpr uint8_t PIN_SCL = 22;
constexpr uint8_t PIN_LED = 2;          // on-board blue LED on most DevKits
constexpr uint8_t PIN_BTN = 5;          // app button to GND (internal pull-up)
constexpr uint8_t MPU_ADDR = 0x68;      // AD0 unconnected / low

// MPU-6050 registers
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

// Sensor configuration — chosen for tracking a hand-moved weight:
//   +/-4 g     : curls/presses peak well under 2 g, but a bump or a dropped weight
//                would clip at +/-2 g; 1 LSB = 1.2 mg is still below the ~2 mg noise.
//   +/-500 dps : wrist rotation during a rep stays well inside this.
//   DLPF 44 Hz : removes vibration/aliasing above the 100 Hz Nyquist limit of a
//                200 Hz stream while keeping all rep motion (< 5 Hz). Don't go lower:
//                the DLPF adds ~5 ms lag here, and more lag smears stop detection.
//   200 Hz     : plenty for integration; higher rates only add serial load.
constexpr float G = 9.80665f;
constexpr float ACCEL_LSB_PER_G   = 8192.0f;  // +/-4 g
constexpr float GYRO_LSB_PER_DPS  = 65.5f;    // +/-500 dps
constexpr float DEG2RAD = 0.01745329252f;

constexpr uint32_t SAMPLE_PERIOD_US = 5000;   // 200 Hz
constexpr int SAMPLE_HZ = 1000000 / SAMPLE_PERIOD_US;

// Calibration tuning
constexpr int   CAL_WINDOW_SAMPLES = SAMPLE_HZ;   // 1 s of stillness per capture
constexpr float CAL_ACC_STD_MAX = 0.05f;          // m/s^2 per axis (noise ~0.02)
constexpr float CAL_GYR_STD_MAX = 0.02f;          // rad/s per axis (noise ~0.001)
constexpr float CAL_MIN_ALIGN   = 0.9f;           // pose within ~25 deg of a face
constexpr uint32_t CAL_BLINK_MS = 250;

enum class Mode { IDLE, RECORDING, CALIBRATING, APP };

Mode mode = Mode::IDLE;
uint32_t nextSampleUs = 0;
uint32_t sampleCount = 0;
uint8_t whoAmI = 0;
float lastTempC = NAN;

imucal::AccelCal accelCal;                         // identity until loaded/fitted
imucal::StillWindow calWindow(CAL_WINDOW_SAMPLES, CAL_ACC_STD_MAX, CAL_GYR_STD_MAX);
imucal::FaceSet calFaces(CAL_MIN_ALIGN);
bool calArmed = true;          // must see movement between two captures
uint32_t lastBlinkMs = 0;
Preferences prefs;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, size_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)len) != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

const char* chipName(uint8_t id) {
  switch (id) {
    case 0x68: return "MPU-6050";
    case 0x70: return "MPU-6500 (clone/substitute)";
    case 0x71: return "MPU-9250";
    case 0x72: return "MPU-6050 clone (0x72)";
    case 0x73: return "MPU-9255";
    case 0x98: return "MPU-6050 clone (0x98)";
    default:   return "unknown";
  }
}

bool initImu() {
  if (!readRegs(REG_WHO_AM_I, &whoAmI, 1)) return false;
  if (whoAmI == 0x00 || whoAmI == 0xFF) return false;
  bool ok = true;
  ok &= writeReg(REG_PWR_MGMT_1, 0x80);  // reset
  delay(100);                            // setup() only: chip needs 100 ms after reset
  ok &= writeReg(REG_PWR_MGMT_1, 0x01);  // wake, clock = gyro X PLL (more stable than internal RC)
  delay(10);
  ok &= writeReg(REG_CONFIG, 0x03);      // DLPF ~44 Hz accel / 42 Hz gyro, 1 kHz internal
  ok &= writeReg(REG_SMPLRT_DIV, 4);     // 1 kHz / (1+4) = 200 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 0x08); // +/-500 dps
  ok &= writeReg(REG_ACCEL_CONFIG, 0x08);// +/-4 g
  return ok;
}

// ---- calibration storage (NVS) ------------------------------------------------------

constexpr uint32_t CAL_MAGIC = 0x53574331;  // "SWC1"; bump if AccelCal layout changes

void loadCal() {
  prefs.begin("imucal", true);
  if (prefs.getUInt("magic", 0) == CAL_MAGIC &&
      prefs.getBytesLength("acc") == sizeof(accelCal)) {
    prefs.getBytes("acc", &accelCal, sizeof(accelCal));
  }
  prefs.end();
}

void saveCal() {
  prefs.begin("imucal", false);
  prefs.putBytes("acc", &accelCal, sizeof(accelCal));
  prefs.putUInt("magic", CAL_MAGIC);
  prefs.end();
}

void eraseCal() {
  prefs.begin("imucal", false);
  prefs.clear();
  prefs.end();
  accelCal = imucal::AccelCal();
}

// key=value form so tools/logger.py stores it in the CSV header as metadata
void printCal() {
  if (accelCal.isIdentity()) {
    Serial.println("# acc_cal=none (send 'c' to calibrate)");
    return;
  }
  Serial.printf("# acc_cal_offset=%.4f,%.4f,%.4f\n", accelCal.b[0], accelCal.b[1], accelCal.b[2]);
  Serial.printf("# acc_cal_scale=%.5f,%.5f,%.5f\n", accelCal.s[0], accelCal.s[1], accelCal.s[2]);
}

void printInfo() {
  Serial.printf("# chip WHO_AM_I=0x%02X (%s)\n", whoAmI, chipName(whoAmI));
  Serial.println("# config: 200 Hz, accel +/-4 g, gyro +/-500 dps, DLPF 44 Hz");
  Serial.println("# format: D,t_us,ax,ay,az,gx,gy,gz  (m/s^2, rad/s)");
  printCal();
  if (!isnan(lastTempC)) Serial.printf("# temp_c=%.1f\n", lastTempC);
  Serial.println("# commands: r=record s=stop i=info c=calibrate x=abort-cal z=erase-cal");
}

// ---- modes ----------------------------------------------------------------------------

void startSampling() { nextSampleUs = micros(); }

void startRecording() {
  if (mode == Mode::CALIBRATING || mode == Mode::APP) {
    Serial.println("# busy - finish calibration ('x') or the app set (button) first");
    return;
  }
  mode = Mode::RECORDING;
  sampleCount = 0;
  startSampling();
  digitalWrite(PIN_LED, HIGH);
  Serial.println("# REC START");
  printCal();
  Serial.println("# columns: t_us,ax,ay,az,gx,gy,gz");
}

void stopRecording() {
  if (mode != Mode::RECORDING) return;
  mode = Mode::IDLE;
  digitalWrite(PIN_LED, LOW);
  Serial.printf("# REC STOP samples=%lu\n", (unsigned long)sampleCount);
}

void startCalibration() {
  if (mode == Mode::APP) {
    Serial.println("# busy with the app set - press the button to end it first");
    return;
  }
  if (mode == Mode::RECORDING) stopRecording();
  mode = Mode::CALIBRATING;
  calWindow.reset();
  calFaces.clear();
  calArmed = true;
  startSampling();
  Serial.println("# CAL START: rest the sensor still on each of its 6 sides, ~2 s each.");
  Serial.println("#   Faces are captured automatically. Send 'x' to abort.");
}

void endCalibration(const char* msg) {
  mode = Mode::IDLE;
  digitalWrite(PIN_LED, LOW);
  Serial.println(msg);
}

void finishCalibration() {
  float poses[imucal::NUM_FACES][3];
  for (int f = 0; f < imucal::NUM_FACES; f++) memcpy(poses[f], calFaces.pose(f), sizeof(poses[f]));
  imucal::AccelCal fitted;
  float rms = imucal::fitAccelCal(poses, imucal::NUM_FACES, fitted);
  Serial.printf("# CAL fit rms=%.4f m/s^2\n", rms);
  if (!imucal::plausible(fitted, rms)) {
    Serial.printf("# CAL REJECTED (offset %.2f,%.2f,%.2f scale %.3f,%.3f,%.3f) - "
                  "keep the sensor dead still on each face and try 'c' again\n",
                  fitted.b[0], fitted.b[1], fitted.b[2], fitted.s[0], fitted.s[1], fitted.s[2]);
    endCalibration("# CAL FAILED");
    return;
  }
  accelCal = fitted;
  saveCal();
  printCal();
  endCalibration("# CAL DONE (saved to flash)");
}

// One calibration sample: raw (uncalibrated) accel + gyro.
void calibrationStep(const float a[3], const float g[3]) {
  uint32_t now = millis();
  if (now - lastBlinkMs >= CAL_BLINK_MS) {
    lastBlinkMs = now;
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  }
  if (!calWindow.update(a, g)) return;           // window not full yet
  if (!calWindow.still()) { calArmed = true; return; }
  if (!calArmed) return;                         // same pose as the last capture
  int f = calFaces.add(calWindow.meanAcc());
  if (f < 0) {
    Serial.println("# CAL pose is not flat on a face - lay it on a side");
    return;
  }
  calArmed = false;
  const float* m = calWindow.meanAcc();
  Serial.printf("# CAL got %s (%.3f, %.3f, %.3f)  %d/6  missing:", imucal::faceName(f),
                m[0], m[1], m[2], calFaces.count());
  for (int k = 0; k < imucal::NUM_FACES; k++)
    if (!calFaces.has(k)) Serial.printf(" %s", imucal::faceName(k));
  Serial.println();
  if (calFaces.complete()) finishCalibration();
}

void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    switch (c) {
      case 'r': startRecording(); break;
      case 's': stopRecording(); break;
      case 'i': printInfo(); break;
      case 'c': startCalibration(); break;
      case 'x': if (mode == Mode::CALIBRATING) endCalibration("# CAL ABORTED"); break;
      case 'z': eraseCal(); Serial.println("# calibration erased"); printCal(); break;
      default: break;
    }
  }
}

// ---- on-device app (PROTOTYPE) ----------------------------------------------------------

enum class AppState { TARE, REFERENCE, WAITING, SET };
AppState app = AppState::TARE;
reptrack::TareCheck tare;
reptrack::Tracker tracker;      // large buffers: keep it global (static memory)
swole::Calibration reference = {};
swole::RepMetrics refReps[swole::DEFAULT_REF_REPS];
int refCount = 0, setReps = 0, setCounts[3] = {0, 0, 0};
uint32_t appStartUs = 0;

// the 6-face calibration from tools/calibrate_imu.py, used if none is saved on the board
const float FALLBACK_B[3] = {0.45304f, -0.16570f, -1.96843f};
const float FALLBACK_S[3] = {0.99813f, 1.00480f, 0.98694f};

void calibrated(const float a[3], float out[3]) {
  if (!accelCal.isIdentity()) { accelCal.apply(a, out); return; }
  for (int i = 0; i < 3; i++) out[i] = FALLBACK_S[i] * (a[i] - FALLBACK_B[i]);
}

// --- LED: a background pattern per state, interrupted by grade blinks ---
uint32_t blinkStartMs = 0;
uint8_t blinkCount = 0;          // grade blinks pending
uint16_t blinkOnMs = 0, blinkOffMs = 0;

void showGrade(swole::Grade g) {
  blinkStartMs = millis();
  if (g == swole::Grade::Good)        { blinkCount = 1; blinkOnMs = 800; blinkOffMs = 300; }
  else if (g == swole::Grade::Decent) { blinkCount = 2; blinkOnMs = 200; blinkOffMs = 200; }
  else                                { blinkCount = 3; blinkOnMs = 90;  blinkOffMs = 110; }
}

void ledUpdate() {
  if (mode == Mode::RECORDING || mode == Mode::CALIBRATING) return;   // those drive the LED
  const uint32_t now = millis();
  bool on;
  if (blinkCount) {
    const uint32_t period = blinkOnMs + blinkOffMs, el = now - blinkStartMs;
    if (el >= period * blinkCount) { blinkCount = 0; on = false; }
    else on = (el % period) < blinkOnMs;
  } else if (mode == Mode::IDLE) {
    on = (now % 2000) < 150;                              // slow heartbeat: press to start
  } else if (app == AppState::TARE) {
    on = (now % 200) < 100;                               // fast blink: hold still
  } else if (app == AppState::REFERENCE) {
    on = true;                                            // solid: reference reps
  } else if (app == AppState::WAITING) {
    const uint32_t ph = now % 1500;                       // double blink: press for the set
    on = ph < 100 || (ph >= 250 && ph < 350);
  } else {
    on = false;                                           // working set: dark between grades
  }
  digitalWrite(PIN_LED, on);
}

void enterApp(AppState s) {
  app = s;
  if (s == AppState::TARE) {
    tare.reset();
    Serial.println("# APP TARE: hold the weight still for 3 s...");
  } else if (s == AppState::REFERENCE) {
    refCount = 0;
    Serial.println("# APP REFERENCE: give 5 solid, controlled reps (full range, controlled negative)");
  } else if (s == AppState::WAITING) {
    Serial.printf("# APP READY: reference %.1f in, negative %.2f s - press the button to start the set\n",
                  reference.romM / swole::M_PER_IN, reference.negS);
  } else {
    setReps = 0;
    setCounts[0] = setCounts[1] = setCounts[2] = 0;
    Serial.println("# APP SET: go! (press the button when done)");
  }
}

void endApp(const char* why) {
  if (app == AppState::SET && setReps > 0)
    Serial.printf("# APP SUMMARY: %d reps - %d good, %d decent, %d bad\n", setReps,
                  setCounts[(int)swole::Grade::Good], setCounts[(int)swole::Grade::Decent],
                  setCounts[(int)swole::Grade::Bad]);
  Serial.printf("# APP END (%s)\n", why);
  mode = Mode::IDLE;
}

void onButton() {
  if (mode == Mode::RECORDING || mode == Mode::CALIBRATING) {
    Serial.println("# button ignored while recording/calibrating");
    return;
  }
  if (mode == Mode::IDLE) {
    Serial.println("# APP START");
    mode = Mode::APP;
    appStartUs = micros();
    startSampling();
    enterApp(AppState::TARE);
    return;
  }
  switch (app) {
    case AppState::TARE:
    case AppState::REFERENCE: endApp("cancelled"); break;
    case AppState::WAITING: enterApp(AppState::SET); break;
    case AppState::SET: endApp("set finished"); break;
  }
}

// debounced press detection (button to GND, pull-up)
bool btnStable = HIGH, btnLastRaw = HIGH;
uint32_t btnChangeMs = 0;

void buttonPoll() {
  const bool raw = digitalRead(PIN_BTN);
  const uint32_t now = millis();
  if (raw != btnLastRaw) { btnLastRaw = raw; btnChangeMs = now; }
  if (raw != btnStable && now - btnChangeMs >= 25) {
    btnStable = raw;
    if (btnStable == LOW) onButton();
  }
}

void onRep(const reptrack::Rep& r) {
  const swole::RepMetrics m{r.travelM, 0.0f, 0.0f, r.negS};
  if (app == AppState::REFERENCE) {
    refReps[refCount++] = m;
    Serial.printf("# REF %d/5  travel %.1f in  negative %.2f s\n", refCount, r.travelM / swole::M_PER_IN, r.negS);
    if (refCount == swole::DEFAULT_REF_REPS) {
      uint16_t used = 0;
      reference = swole::referenceCalibration(refReps, refCount, swole::Rules(), &used);
      if (__builtin_popcount(used) < 3) {
        Serial.println("# REF the reference reps didn't agree with each other - give 5 more");
        refCount = 0;
        return;
      }
      enterApp(AppState::WAITING);
    }
  } else if (app == AppState::SET) {
    const swole::RepScore s = swole::scoreRep(m, reference);
    setReps++;
    setCounts[(int)s.grade]++;
    showGrade(s.grade);
    Serial.printf("# REP %d  %-6s travel %.1f in (ref %.1f)  negative %.2f s (ref %.2f)\n", setReps,
                  swole::gradeName(s.grade), r.travelM / swole::M_PER_IN, reference.romM / swole::M_PER_IN,
                  r.negS, reference.negS);
  }
  // reps while WAITING (between reference and set) are tracked but not graded
}

void appStep(const float raw[3], const float g[3]) {
  float a[3];
  calibrated(raw, a);
  const float t = (micros() - appStartUs) * 1e-6f;
  if (app == AppState::TARE) {
    if (tare.update(t, a, g)) Serial.println("# APP moved - hold still, restarting the count...");
    if (tare.done()) {
      float grav[3], bias[3];
      tare.gravity(grav);
      tare.gyroBias(bias);
      tracker.begin(grav, bias);
      enterApp(AppState::REFERENCE);
    }
    return;
  }
  reptrack::Rep rep;
  if (tracker.update(t, a, g, rep)) onRep(rep);
}

// Reads one sample. Accel in m/s^2 (raw, uncalibrated), gyro in rad/s.
bool readImu(float a[3], float g[3]) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  const float ka = G / ACCEL_LSB_PER_G;
  const float kg = DEG2RAD / GYRO_LSB_PER_DPS;
  for (int i = 0; i < 3; i++) {
    a[i] = s16(2 * i) * ka;
    g[i] = s16(8 + 2 * i) * kg;
  }
  lastTempC = s16(6) / 340.0f + 36.53f;   // datasheet formula
  return true;
}

void sampleTick() {
  float a[3], g[3];
  if (!readImu(a, g)) {
    Serial.println("# WARN i2c read failed");
    return;
  }
  if (mode == Mode::CALIBRATING) {
    calibrationStep(a, g);
    return;
  }
  if (mode == Mode::APP) {
    appStep(a, g);
    return;
  }
  float ac[3];
  accelCal.apply(a, ac);
  Serial.printf("D,%lu,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n", (unsigned long)micros(),
                ac[0], ac[1], ac[2], g[0], g[1], g[2]);
  sampleCount++;
}

}  // namespace

void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  Serial.begin(921600);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  Serial.println("# Swole-o-gatchi rep logger");
  while (!initImu()) {
    Serial.println("# ERROR: no IMU found at 0x68. Check VCC->3V3, GND, SDA->D21, SCL->D22 and solder joints. Retrying...");
    for (int i = 0; i < 6; i++) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(250); }
  }
  loadCal();
  printInfo();
  Serial.println("# READY (press the button to start a set)");
}

void loop() {
  handleSerial();
  buttonPoll();
  ledUpdate();
  if (mode == Mode::IDLE) return;
  if ((int32_t)(micros() - nextSampleUs) < 0) return;
  nextSampleUs += SAMPLE_PERIOD_US;
  // If we fell far behind (e.g. USB stall), resync instead of bursting.
  if ((int32_t)(micros() - nextSampleUs) > (int32_t)(10 * SAMPLE_PERIOD_US)) nextSampleUs = micros();
  sampleTick();
}
