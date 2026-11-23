/*
  espnow_rx_test.ino  -  radio-link test for an ESP8266 (NodeMCU / Wemos D1 mini).

  TEST TOOL ONLY: prints one line per received packet so the drone -> UGV radio
  link can be checked with the Arduino Serial Monitor. It has no motor control and
  does not answer STATUS, so it cannot replace the car firmware
  (ugv/pose_receiver/ugv_test/firmware/straight_test). Re-flash that afterwards.

  Receives the 24-byte UGV pose packets broadcast by the drone's ESP32
  (S3 or C3, running drone_espnow_tx.ino) over ESP-NOW and passes them to
  the UGV computer (Orange Pi) over USB serial.

  Output, one line per packet (OUTPUT_BINARY 0, default):
    POSE,<seq>,<age_ms>,<x>,<y>,<yaw_rad>,<sigma>,<flags>
  age_ms already includes the radio hop and the time spent in this ESP8266,
  so on the Orange Pi:   capture_time = time_line_received - age_ms
  flags: bit0 world frame valid, bit1 yaw valid, bit2 ENU.
  Lines starting with '#' are status messages.

  With OUTPUT_BINARY 1 it writes the 24-byte packet instead (same format as
  ugv_localizer.py --serial), with age_ms updated.

  Board: "NodeMCU 1.0 (ESP-12E Module)" (or your ESP8266 board).
  WIFI_CHANNEL must match drone_espnow_tx.ino.
*/

#include <ESP8266WiFi.h>
extern "C" {
#include <espnow.h>
#include <user_interface.h>
}

// ---------------------------------------------------------------- settings
static const uint8_t WIFI_CHANNEL = 1;
static const uint32_t BAUD = 921600;     // set the Serial Monitor to this
#define OUTPUT_BINARY 0
// -------------------------------------------------------------------------

static const uint8_t PKT_LEN = 24;
static const uint8_t QN = 8;             // small queue between radio and serial

struct Item {
  uint8_t pkt[PKT_LEN];
  uint32_t t_us;
};
static Item q[QN];
static volatile uint8_t q_head = 0, q_tail = 0;
static volatile uint32_t n_rx = 0, n_bad = 0, n_drop = 0;

static uint8_t xor_check(const uint8_t *p) {
  uint8_t c = 0;
  for (uint8_t i = 2; i < 23; i++) c ^= p[i];
  return c;
}

// runs in the Wi-Fi task: keep it short, no Serial here
static void on_recv(uint8_t *mac, uint8_t *data, uint8_t len) {
  (void)mac;
  if (len != PKT_LEN || data[0] != 0xAA || data[1] != 0x55 ||
      xor_check(data) != data[23]) {
    n_bad++;
    return;
  }
  uint8_t next = (q_head + 1) % QN;
  if (next == q_tail) { n_drop++; return; }      // queue full: drop newest
  memcpy(q[q_head].pkt, data, PKT_LEN);
  q[q_head].t_us = micros();
  q_head = next;
  n_rx++;
}

static void led(bool on) {
  digitalWrite(LED_BUILTIN, on ? LOW : HIGH);    // NodeMCU LED is active-low
}

void setup() {
  Serial.begin(BAUD);
  pinMode(LED_BUILTIN, OUTPUT);
  led(false);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_sleep_type(NONE_SLEEP_T);             // no power saving: lowest latency
  wifi_set_channel(WIFI_CHANNEL);

  if (esp_now_init() != 0) {
    Serial.println("# ESP-NOW init FAILED");
    while (true) { led(true); delay(100); led(false); delay(100); yield(); }
  }
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
  esp_now_register_recv_cb(on_recv);

  Serial.printf("# espnow_rx_test ready  MAC %s  channel %u\n",
                WiFi.macAddress().c_str(), WIFI_CHANNEL);
}

void loop() {
  static uint32_t t_led = 0, t_stats = 0, t_last_rx = 0;

  while (q_tail != q_head) {
    Item &it = q[q_tail];
    uint8_t *pkt = it.pkt;

    // add the time the packet waited in this ESP8266 to its age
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
    Serial.printf("POSE,%u,%u,%.3f,%.3f,%.4f,%.3f,%u\n",
                  seq, age, x, y, yaw, sigma, pkt[22]);
#endif
    q_tail = (q_tail + 1) % QN;
    t_last_rx = millis();
    led(true);
    t_led = millis();
  }

  uint32_t now = millis();
  if (t_led && now - t_led > 20) { led(false); t_led = 0; }
#if !OUTPUT_BINARY
  if (now - t_stats > 5000) {
    t_stats = now;
    Serial.printf("# rx %lu  bad %lu  dropped %lu  last packet %lu ms ago\n",
                  (unsigned long)n_rx, (unsigned long)n_bad, (unsigned long)n_drop,
                  (unsigned long)(t_last_rx ? now - t_last_rx : 0));
  }
#endif
}
