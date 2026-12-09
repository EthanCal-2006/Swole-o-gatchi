// Streams every serial line (status and, during an app session, sensor data) to one PC
// over Wi-Fi: a TCP server on port 3333 that tools/wifi_logger.py connects to.
//
// Sending never blocks the caller: lines go into a 32 KB ring buffer (~2.5 s of data at
// 200 Hz) that a task on core 0 drains to the socket. If Wi-Fi stalls longer than that,
// lines are dropped and a "# WARN stream dropped ..." line says how many bytes.
//
// Only compiled in with Wi-Fi (include/secrets.h); otherwise every call does nothing.
#pragma once

#include <stdint.h>

namespace netstream {

constexpr uint16_t PORT = 3333;

void begin();               // call once Wi-Fi is connected
bool connected();           // a PC is listening
void line(const char* text);  // queue one line (newline added); dropped if nobody listens

}  // namespace netstream
