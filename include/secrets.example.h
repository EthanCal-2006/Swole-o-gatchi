// Wi-Fi + over-the-air (OTA) upload settings.
//
// Copy this file to include/secrets.h and fill it in. secrets.h is gitignored, so your
// Wi-Fi password never lands in the repo. Without secrets.h the firmware builds with
// Wi-Fi off (USB only), exactly as before.
//
// After one USB upload with these set, upload over Wi-Fi with:  pio run -e ota -t upload
// (see README, "Wireless uploads").
#pragma once

#define WIFI_SSID     "your-network-name"   // 2.4 GHz only: the ESP32 can't see 5 GHz networks
#define WIFI_PASSWORD "your-wifi-password"
#define OTA_PASSWORD  "pick-an-upload-password"  // also set SWOLE_OTA_PASSWORD on the PC
