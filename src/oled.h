// 0.96" 128x64 OLED (GME12864-11, SSD1306) on its own I2C bus: SDA = GPIO4, SCL = GPIO15.
//
// What to show is decided by SwoleApp::screen() (tested on the PC); this only draws it.
// Drawing a frame takes ~25 ms of I2C, so it runs in a task on core 0, on a separate
// bus (Wire1) from the IMU: the 200 Hz sampling loop on core 1 never waits for it.
#pragma once

#include <SwoleApp.h>

namespace oled {

// Finds the display (0x3C or 0x3D). Returns false if none answers; show() then does nothing.
bool begin();

// Queues a frame; returns at once. Identical frames are skipped.
void show(const swoleapp::Screen& s);

}  // namespace oled
