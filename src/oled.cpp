#include "oled.h"

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <Wire.h>

namespace oled {
namespace {

constexpr uint8_t PIN_SDA = 4;
constexpr uint8_t PIN_SCL = 15;
constexpr int W = 128, H = 64;

Adafruit_SSD1306 display(W, H, &Wire1, -1);   // no reset pin
TaskHandle_t task = nullptr;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
swoleapp::Screen pending, last;                // pending: guarded by mux; last: caller's core only

void centered(const char* text, uint8_t size, int16_t y) {
  if (!*text) return;
  display.setTextSize(size);
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(text, 0, y, &x1, &y1, &w, &h);
  display.setCursor((W - (int)w) / 2, y);
  display.print(text);
}

// title: size 2 (16 px) at the top; big: size 4 (32 px) in the middle; hint: size 1 at the bottom
void draw(const swoleapp::Screen& s) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  centered(s.title, 2, 0);
  centered(s.big, 4, 20);
  centered(s.hint, 1, 56);
  display.display();
}

void run(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // several shows while drawing -> one redraw
    swoleapp::Screen s;
    portENTER_CRITICAL(&mux);
    s = pending;
    portEXIT_CRITICAL(&mux);
    draw(s);
  }
}

bool answers(uint8_t addr) {
  Wire1.beginTransmission(addr);
  return Wire1.endTransmission() == 0;
}

}  // namespace

bool begin() {
  Wire1.begin(PIN_SDA, PIN_SCL, 400000);
  uint8_t addr = 0;
  if (answers(0x3C)) addr = 0x3C;
  else if (answers(0x3D)) addr = 0x3D;
  // periphBegin = false: Wire1 is already started on our pins; begin() would restart it on defaults
  if (!addr || !display.begin(SSD1306_SWITCHCAPVCC, addr, true, false)) return false;
  display.clearDisplay();                      // drop the library's splash logo
  display.display();
  xTaskCreatePinnedToCore(run, "oled", 4096, nullptr, 1, &task, 0);
  return true;
}

void show(const swoleapp::Screen& s) {
  if (!task || s == last) return;
  last = s;
  portENTER_CRITICAL(&mux);
  pending = s;
  portEXIT_CRITICAL(&mux);
  xTaskNotifyGive(task);
}

}  // namespace oled
