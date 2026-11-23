/*
  ugv_espnow_rx.ino  -  ESP32 on the UGV (any ESP32 / S3 / C3).

  Receives the 24-byte UGV pose packets from the drone's ESP32 over ESP-NOW
  and passes them to the UGV computer (Orange Pi) over USB serial.

  Output, one line per packet (OUTPUT_BINARY 0, default):
    POSE,<seq>,<age_ms>,<x>,<y>,<yaw_rad>,<sigma>,<flags>,<rssi>
  age_ms already includes the radio hop and the time spent in this ESP32,
  so on the Orange Pi:   capture_time = time_line_received - age_ms
  (plus ~1 ms for the USB serial line itself).
  flags: bit0 world frame valid, bit1 yaw valid, bit2 ENU.

  With OUTPUT_BINARY 1 it writes the 24-byte packet unchanged instead
  (same format as ugv_localizer.py --serial), with age_ms updated.

  WIFI_CHANNEL must match drone_espnow_tx.ino.
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ---------------------------------------------------------------- settings
static const uint8_t WIFI_CHANNEL = 1;
static const uint32_t BAUD = 921600;
#define OUTPUT_BINARY 0
// -------------------------------------------------------------------------

static const size_t PKT_LEN = 24;
static const uint8_t QN = 8;           // small queue between radio and serial

struct Item {
  uint8_t pkt[PKT_LEN];
  uint32_t t_us;
  int8_t rssi;
};
static Item q[QN];
static volatile uint8_t q_head = 0, q_tail = 0;
static volatile uint32_t n_rx = 0, n_bad = 0, n_drop = 0;

static uint8_t xor_check(const uint8_t *p) {
  uint8_t c = 0;
  for (size_t i = 2; i < 23; i++) c ^= p[i];
  return c;
}

static void push(const uint8_t *data, int len, int8_t rssi) {
  if (len != (int)PKT_LEN || data[0] != 0xAA || data[1] != 0x55 ||
      xor_check(data) != data[23]) {
    n_bad++;
    return;
  }
  uint8_t next = (q_head + 1) % QN;
  if (next == q_tail) { n_drop++; return; }        // queue full: drop newest
  memcpy(q[q_head].pkt, data, PKT_LEN);
  q[q_head].t_us = micros();
  q[q_head].rssi = rssi;
  q_head = next;
  n_rx++;
}

// the receive callback signature changed in Arduino-ESP32 3.x (ESP-IDF 5)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  int8_t rssi = (info && info->rx_ctrl) ? info->rx_ctrl->rssi : 0;
  push(data, len, rssi);
}
#else
static void on_recv(const uint8_t *mac, const uint8_t *data, int len) {
  push(data, len, 0);
}
#endif

static void led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, r, g, b);
#endif
}

void setup() {
  Serial.begin(BAUD);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("# ESP-NOW init FAILED");
    led(40, 0, 0);
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(on_recv);

  Serial.printf("# ugv_espnow_rx ready  MAC %s  channel %u\n",
                WiFi.macAddress().c_str(), WIFI_CHANNEL);
  led(0, 0, 20);
}

void loop() {
  static uint32_t t_led = 0, t_stats = 0, t_last_rx = 0;

  while (q_tail != q_head) {
    Item &it = q[q_tail];
    uint8_t *pkt = it.pkt;

    // add the time the packet waited in this ESP32 to its age
    uint16_t age;
    memcpy(&age, pkt + 4, 2);
    uint32_t a = (uint32_t)age + (micros() - it.t_us + 500) / 1000;
    age = a > 65535 ? 65535 : (uint16_t)a;
    memcpy(pkt + 4, &age, 2);
    pkt[23] = xor_check(pkt);

#if OUTPUT_BINARY
    Serial.write(pkt, PKT_LEN);
#else
    uint16_t seq;
    float x, y, yaw, sigma;
    memcpy(&seq, pkt + 2, 2);
    memcpy(&x, pkt + 6, 4);
    memcpy(&y, pkt + 10, 4);
    memcpy(&yaw, pkt + 14, 4);
    memcpy(&sigma, pkt + 18, 4);
    Serial.printf("POSE,%u,%u,%.3f,%.3f,%.4f,%.3f,%u,%d\n",
                  seq, age, x, y, yaw, sigma, pkt[22], it.rssi);
#endif
    q_tail = (q_tail + 1) % QN;
    t_last_rx = millis();
    led(0, 20, 0);
    t_led = millis();
  }

  uint32_t now = millis();
  if (t_led && now - t_led > 30) { led(0, 0, 4); t_led = 0; }
#if !OUTPUT_BINARY
  if (now - t_stats > 5000) {
    t_stats = now;
    Serial.printf("# rx %lu  bad %lu  dropped %lu  last packet %lu ms ago\n",
                  (unsigned long)n_rx, (unsigned long)n_bad, (unsigned long)n_drop,
                  (unsigned long)(t_last_rx ? now - t_last_rx : 0));
  }
#endif
}
