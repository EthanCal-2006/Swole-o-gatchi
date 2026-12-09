// Swole-o-gatchi firmware (ESP32 DevKit + GY-521 / MPU-6050)
//
// This file is only the hardware: the sensor over I2C, two buttons, the LED, flash
// storage and USB serial. Every decision lives in lib/SwoleApp (tested on the PC).
//
// Buttons (each between its pin and GND, internal pull-ups):
//   start (GPIO23, white)  press -> TARE: hold still 3 s (fast blink; restarts if you move)
//                                -> REFERENCE: 5 solid reps (LED on)
//                                -> WAITING (double blink)
//                          press during tare/reference cancels; while waiting, ends the
//                          session (back to idle, slow blink). Ignored mid-set.
//                          Only a press released within 1 s counts.
//                          hold 5 s, any time -> CALIBRATION WAITING (triple blink)
//                          press -> rest the sensor on each of its 6 sides, ~2 s each
//                                   (250 ms blink); saved to flash, back to idle.
//   set (GPIO5, red; or the on-board BOOT button)
//                          press while waiting -> WORKING SET: every rep graded live
//                                   LED: 1 long blink = GOOD, 2 = DECENT, 3 fast = BAD;
//                                   also printed as "# REP ..."
//                          press -> set summary, back to WAITING for the next set
//                          Also cancels calibration without changing anything.
// Screen: 128x64 OLED, SDA = GPIO4, SCL = GPIO15 (own I2C bus; see oled.h). Optional:
// without it everything works the same.
// The set stops by itself on absurd movement (dropped, tumbling, rolled over).
//
// Serial commands (single characters, for tools/logger.py and tools/calibrate_imu.py):
//   r record   s stop   i info   c calibrate   x abort calibration   z erase calibration
// Output: "# ..." comments/status, "D,t_us,ax,ay,az,gx,gy,gz" data (m/s^2, rad/s; accel
// calibrated).
//
// Talks to the MPU-6050 registers directly (no library), so clone chips such as the
// MPU-6500 that report a different WHO_AM_I still work.

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <new>

#include <SwoleApp.h>

#include "netstream.h"
#include "oled.h"

// Wi-Fi uploads (OTA) are compiled in only when include/secrets.h exists
// (copy include/secrets.example.h). Without it the firmware is USB-only.
#if __has_include("secrets.h")
#include "secrets.h"
#include <ArduinoOTA.h>
#include <WiFi.h>
#define SWOLE_OTA 1
#else
#define SWOLE_OTA 0
#endif

namespace {

constexpr uint8_t PIN_SDA = 21;
constexpr uint8_t PIN_SCL = 22;
constexpr uint8_t PIN_LED = 2;          // on-board blue LED on most DevKits
constexpr uint8_t PIN_SET = 5;          // set button (red) to GND
constexpr uint8_t PIN_BOOT = 0;         // on-board BOOT button: same as the set button
constexpr uint8_t PIN_START = 23;       // start/calibration button (white) to GND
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
constexpr uint32_t DEBOUNCE_MS = 25;

uint8_t whoAmI = 0;
float lastTempC = NAN;
uint32_t nextSampleUs = 0;
bool wasSampling = false;
uint32_t lastScreenMs = 0;
Preferences prefs;
// Holds the tracker's large buffers (~68 KB). On the heap, not in static RAM: with Wi-Fi
// compiled in, static RAM (dram0_0_seg) overflows by ~20 KB otherwise. Allocated once in
// setup() and never freed. NOT as a global initializer: global constructors run before
// the ESP32 hands its biggest RAM region to the heap, so `new` fails there and the
// board crash-loops (seen Dec 2026).
swoleapp::App* app = nullptr;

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

// ---- calibration storage (NVS) --------------------------------------------------------

constexpr uint32_t CAL_MAGIC = 0x53574331;  // "SWC1"; bump if AccelCal layout changes

imucal::AccelCal loadCal() {
  imucal::AccelCal c;
  prefs.begin("imucal", true);
  if (prefs.getUInt("magic", 0) == CAL_MAGIC && prefs.getBytesLength("acc") == sizeof(c))
    prefs.getBytes("acc", &c, sizeof(c));
  prefs.end();
  return c;
}

// Serial, plus a PC recording over Wi-Fi (netstream) when one is connected.
struct SerialSink : swoleapp::Sink {
  void line(const char* text) override {
    Serial.println(text);
    netstream::line(text);
  }
  void data(const char* text) override { netstream::line(text); }   // Wi-Fi only: serial stays readable
  bool wantsData() const override { return netstream::connected(); }
  void saveCal(const imucal::AccelCal& c) override {
    prefs.begin("imucal", false);
    prefs.putBytes("acc", &c, sizeof(c));
    prefs.putUInt("magic", CAL_MAGIC);
    prefs.end();
  }
  void eraseCal() override {
    prefs.begin("imucal", false);
    prefs.clear();
    prefs.end();
  }
};
SerialSink sink;

// ---- Wi-Fi uploads (OTA) --------------------------------------------------------------
// Connecting never blocks: WiFi.begin() returns at once, and the OTA listener starts the
// first time loop() sees a connection. The core reconnects by itself after a dropout.

#if SWOLE_OTA
constexpr const char* OTA_HOSTNAME = "swole-o-gatchi";  // -> swole-o-gatchi.local
bool otaStarted = false;

void printWifi() {
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("# WIFI connected, ip=%s (OTA upload: pio run -e ota -t upload)\n",
                  WiFi.localIP().toString().c_str());
  else
    Serial.printf("# WIFI not connected yet (ssid \"%s\")\n", WIFI_SSID);
}

void beginWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([] {
    digitalWrite(PIN_LED, HIGH);
    Serial.println("# OTA upload starting - set stopped, device restarts when done");
  });
  ArduinoOTA.onEnd([] { Serial.println("# OTA upload done, restarting"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("# OTA upload failed (error %u)\n", e); });
}

void handleWifi() {
  if (!otaStarted) {
    if (WiFi.status() != WL_CONNECTED) return;
    ArduinoOTA.begin();
    netstream::begin();
    otaStarted = true;
    printWifi();
  }
  ArduinoOTA.handle();
}
#else
void printWifi() { Serial.println("# WIFI off (no include/secrets.h; USB uploads only)"); }
void beginWifi() {}
void handleWifi() {}
#endif

void printInfo() {
  Serial.printf("# chip WHO_AM_I=0x%02X (%s)\n", whoAmI, chipName(whoAmI));
  printWifi();
  Serial.println("# config: 200 Hz, accel +/-4 g, gyro +/-500 dps, DLPF 44 Hz");
  Serial.println("# format: D,t_us,ax,ay,az,gx,gy,gz  (m/s^2, rad/s)");
  if (!isnan(lastTempC)) Serial.printf("# temp_c=%.1f\n", lastTempC);
  Serial.printf("# heap free=%u largest_block=%u\n", (unsigned)ESP.getFreeHeap(),
                (unsigned)ESP.getMaxAllocHeap());
  app->command('i', millis());               // calibration + command list
}

void handleSerial() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == 'i') printInfo();
    else app->command(c, millis());
  }
}

// ---- buttons --------------------------------------------------------------------------

struct Button {
  uint8_t pin;
  bool stable = HIGH, lastRaw = HIGH;
  uint32_t changeMs = 0;
  void begin() {
    pinMode(pin, INPUT_PULLUP);
    stable = lastRaw = digitalRead(pin);
  }
  // true when the debounced level changed; down() is the new level
  bool poll(uint32_t now) {
    const bool raw = digitalRead(pin);
    if (raw != lastRaw) { lastRaw = raw; changeMs = now; }
    if (raw == stable || now - changeMs < DEBOUNCE_MS) return false;
    stable = raw;
    return true;
  }
  bool down() const { return stable == LOW; }
};
Button setBtn{PIN_SET}, bootBtn{PIN_BOOT}, startBtn{PIN_START};

void pollButtons() {
  const uint32_t now = millis();
  if (setBtn.poll(now) && setBtn.down()) app->setButton(now);
  if (bootBtn.poll(now) && bootBtn.down()) app->setButton(now);
  if (startBtn.poll(now)) app->startButton(startBtn.down(), now);
  app->tick(now);
}

void sampleTick() {
  float a[3], g[3];
  if (!readImu(a, g)) {
    Serial.println("# WARN i2c read failed");
    return;
  }
  app->sample(micros(), a, g);
}

}  // namespace

void setup() {
  pinMode(PIN_LED, OUTPUT);
  setBtn.begin();
  bootBtn.begin();
  startBtn.begin();
  Serial.begin(921600);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  Serial.println("# Swole-o-gatchi rep logger");
  // Before Wi-Fi starts, while the heap still has its largest free block.
  app = new (std::nothrow) swoleapp::App();
  while (!app) {
    Serial.printf("# ERROR: not enough RAM for the rep tracker (heap free=%u largest_block=%u)\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
    for (int i = 0; i < 20; i++) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(50); }
  }
  if (!oled::begin()) Serial.println("# no OLED found (SDA->D4, SCL->D15); continuing without it");
  beginWifi();                // before the IMU loop, so OTA works even with no sensor wired
  while (!initImu()) {
    handleWifi();
    swoleapp::Screen sc;
    snprintf(sc.title, sizeof sc.title, "NO SENSOR");
    snprintf(sc.hint, sizeof sc.hint, "check IMU wiring");
    oled::show(sc);
    Serial.println("# ERROR: no IMU found at 0x68. Check VCC->3V3, GND, SDA->D21, SCL->D22 and solder joints. Retrying...");
    for (int i = 0; i < 6; i++) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(250); }
  }
  app->begin(sink, loadCal());
  printInfo();
  Serial.println("# READY (press the start button to begin; hold it 5 s to calibrate)");
}

void loop() {
  handleWifi();
  handleSerial();
  pollButtons();
  digitalWrite(PIN_LED, app->ledOn(millis()));
  if (millis() - lastScreenMs >= 100) {          // 10 Hz check; oled only redraws on change
    lastScreenMs = millis();
    swoleapp::Screen sc;
    app->screen(sc);
    oled::show(sc);
  }
  const bool sampling = app->sampling();
  if (!sampling) { wasSampling = false; return; }
  if (!wasSampling) { wasSampling = true; nextSampleUs = micros(); }   // start on time, no burst
  if ((int32_t)(micros() - nextSampleUs) < 0) return;
  nextSampleUs += SAMPLE_PERIOD_US;
  // If we fell far behind (e.g. USB stall), resync instead of bursting.
  if ((int32_t)(micros() - nextSampleUs) > (int32_t)(10 * SAMPLE_PERIOD_US)) nextSampleUs = micros();
  sampleTick();
}
