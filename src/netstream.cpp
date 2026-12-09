#include "netstream.h"

#if __has_include("secrets.h")

#include <Arduino.h>
#include <WiFi.h>
#include <freertos/ringbuf.h>
#include <string.h>

namespace netstream {
namespace {

constexpr size_t BUF_BYTES = 32 * 1024;
constexpr size_t MAX_LINE = 192;

WiFiServer server(PORT);
RingbufHandle_t rb = nullptr;
volatile bool listening = false;
volatile uint32_t dropped = 0;   // bytes; written by the producer, read+cleared by the task

void discardQueued() {
  size_t n;
  while (void* p = xRingbufferReceiveUpTo(rb, &n, 0, BUF_BYTES)) vRingbufferReturnItem(rb, p);
}

void run(void*) {
  server.begin();
  server.setNoDelay(true);
  WiFiClient client;
  for (;;) {
    if (!client.connected()) {
      if (listening) {
        listening = false;
        Serial.println("# STREAM PC disconnected");
      }
      WiFiClient c = server.accept();
      if (!c) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
      client = c;
      client.setNoDelay(true);
      discardQueued();             // nothing stale from before this PC connected
      dropped = 0;
      client.print("# STREAM hello from swole-o-gatchi\n");
      listening = true;
      Serial.printf("# STREAM PC connected from %s\n", client.remoteIP().toString().c_str());
    }
    if (dropped) {
      char w[64];
      const int n = snprintf(w, sizeof w, "# WARN stream dropped %lu bytes (Wi-Fi too slow)\n",
                             (unsigned long)dropped);
      dropped = 0;
      client.write((const uint8_t*)w, n);
    }
    size_t n;
    void* p = xRingbufferReceiveUpTo(rb, &n, pdMS_TO_TICKS(50), 1436);
    if (!p) continue;
    const size_t sent = client.write((const uint8_t*)p, n);
    vRingbufferReturnItem(rb, p);
    if (sent != n) client.stop();  // socket broken: next loop waits for a reconnect
  }
}

}  // namespace

void begin() {
  if (rb) return;
  rb = xRingbufferCreate(BUF_BYTES, RINGBUF_TYPE_BYTEBUF);
  if (!rb) rb = xRingbufferCreate(BUF_BYTES / 2, RINGBUF_TYPE_BYTEBUF);   // tight on RAM: ~1.2 s
  if (!rb) {
    Serial.println("# WARN no RAM for the Wi-Fi stream; recording over Wi-Fi disabled");
    return;
  }
  xTaskCreatePinnedToCore(run, "netstream", 4096, nullptr, 1, nullptr, 0);
  Serial.printf("# STREAM listening on port %u (tools/wifi_logger.py)\n", (unsigned)PORT);
}

bool connected() { return listening; }

void line(const char* text) {
  if (!listening) return;
  char buf[MAX_LINE];
  size_t n = strnlen(text, MAX_LINE - 2);
  memcpy(buf, text, n);
  buf[n++] = '\n';
  // whole line or nothing, never wait: the caller is the 200 Hz sampling loop
  if (xRingbufferSend(rb, buf, n, 0) != pdTRUE) dropped = dropped + n;
}

}  // namespace netstream

#else  // no Wi-Fi

namespace netstream {
void begin() {}
bool connected() { return false; }
void line(const char*) {}
}  // namespace netstream

#endif
