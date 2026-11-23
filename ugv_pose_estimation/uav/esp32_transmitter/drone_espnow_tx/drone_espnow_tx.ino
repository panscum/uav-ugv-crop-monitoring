/*
  drone_espnow_tx.ino  -  ESP32-S3 on the DRONE.

  Reads 24-byte UGV pose packets that ugv_localizer.py sends with
  --serial, checks them, and broadcasts each one over ESP-NOW to the UGV.

  Works on either USB-C port of an ESP32-S3 DevKit:
    - "USB" port  (native USB):   set Tools > USB CDC On Boot: Enabled
    - "UART" port (USB-serial chip): any setting; runs at 921600 baud
  Both are read at the same time, so it does not matter which one the XU4 uses.

  Packet (little-endian), from ugv_localizer.py:
    0  2  magic   0xAA 0x55
    2  2  uint16  seq
    4  2  uint16  age_ms   time since the camera frame was captured
    6  4  float   x  (m, takeoff frame)
    10 4  float   y  (m, takeoff frame)
    14 4  float   yaw (rad, 180-deg ambiguous)
    18 4  float   sigma (m)
    22 1  uint8   flags  bit0 world valid, bit1 yaw valid, bit2 ENU
    23 1  uint8   XOR of bytes 2..22
  Before sending, age_ms is increased by the time the packet spent in this
  ESP32, so the UGV still gets the true age of the measurement.

  The car's receiver (ugv/pose_receiver/.../EspNowPose.h) must use the same WIFI_CHANNEL.
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ---------------------------------------------------------------- settings
static const uint8_t WIFI_CHANNEL = 1;          // must match the UGV receiver
static const uint32_t UART_BAUD = 921600;       // must match --serial-baud
// Broadcast reaches any receiver on the channel. To send to one board only,
// put the UGV ESP32's MAC address here (the receiver prints it at boot).
static uint8_t PEER_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
// -------------------------------------------------------------------------

static const size_t PKT_LEN = 24;

struct Parser {
  uint8_t buf[PKT_LEN];
  size_t n = 0;
  uint32_t t_first_us = 0;     // when the first byte of this packet arrived
};

#if ARDUINO_USB_CDC_ON_BOOT
  #define HAVE_USB_CDC 1
  #define UART_PORT Serial0    // "UART" USB-C port
  #define USB_PORT  Serial     // "USB" USB-C port (native)
#else
  #define HAVE_USB_CDC 0
  #define UART_PORT Serial
#endif

static Parser p_uart;
#if HAVE_USB_CDC
static Parser p_usb;
#endif

static uint32_t n_ok = 0, n_bad = 0, n_send_fail = 0, last_seq = 0;
static uint32_t t_stats = 0, t_led = 0;

static uint8_t xor_check(const uint8_t *p) {
  uint8_t c = 0;
  for (size_t i = 2; i < 23; i++) c ^= p[i];
  return c;
}

static void led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, r, g, b);
#endif
}

static void forward(Parser &p) {
  uint8_t *pkt = p.buf;
  if (xor_check(pkt) != pkt[23]) { n_bad++; return; }

  // add the time this packet spent inside the ESP32 to its age
  uint16_t age;
  memcpy(&age, pkt + 4, 2);
  uint32_t extra_ms = (micros() - p.t_first_us + 500) / 1000;
  uint32_t a = (uint32_t)age + extra_ms;
  age = a > 65535 ? 65535 : (uint16_t)a;
  memcpy(pkt + 4, &age, 2);
  pkt[23] = xor_check(pkt);

  if (esp_now_send(PEER_MAC, pkt, PKT_LEN) == ESP_OK) {
    n_ok++;
    uint16_t seq;
    memcpy(&seq, pkt + 2, 2);
    last_seq = seq;
    led(0, 20, 0);                    // green flash = packet sent
    t_led = millis();
  } else {
    n_send_fail++;
    led(20, 0, 0);                    // red flash = send failed
    t_led = millis();
  }
}

// byte-by-byte parser that re-synchronises on the 0xAA 0x55 header
static void feed(Parser &p, uint8_t b) {
  if (p.n == 0) {
    if (b != 0xAA) return;
    p.t_first_us = micros();
  } else if (p.n == 1 && b != 0x55) {
    p.n = (b == 0xAA) ? 1 : 0;
    if (p.n) p.t_first_us = micros();
    return;
  }
  p.buf[p.n++] = b;
  if (p.n == PKT_LEN) {
    forward(p);
    p.n = 0;
  }
}

// Stream& works for both the UART (HardwareSerial) and native USB (USBCDC) ports.
// (Not a template: the Arduino IDE's auto-generated prototypes break templates.)
static void pump(Stream &port, Parser &p) {
  int avail = port.available();
  while (avail-- > 0) feed(p, (uint8_t)port.read());
}

static void say(Stream &port, const char *text) {
  // only print if it fits: never block waiting for the XU4 to read
  if (port.availableForWrite() > (int)strlen(text) + 2) port.println(text);
}

static void say_all(const char *text) {
  say(UART_PORT, text);
#if HAVE_USB_CDC
  say(USB_PORT, text);
#endif
}

void setup() {
  UART_PORT.begin(UART_BAUD);
#if HAVE_USB_CDC
  USB_PORT.begin(UART_BAUD);          // baud is ignored on native USB
  USB_PORT.setTxTimeoutMs(0);         // never stall if nobody is reading
#endif
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);      // no power saving: lowest latency
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    say_all("ESP-NOW init FAILED");
    led(40, 0, 0);
    while (true) delay(1000);
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, PEER_MAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    say_all("ESP-NOW add peer FAILED");
  }

  char msg[96];
  snprintf(msg, sizeof(msg), "drone_espnow_tx ready  MAC %s  channel %u",
           WiFi.macAddress().c_str(), WIFI_CHANNEL);
  say_all(msg);
  led(0, 0, 20);                      // blue = ready, waiting for packets
}

void loop() {
  pump(UART_PORT, p_uart);
#if HAVE_USB_CDC
  pump(USB_PORT, p_usb);
#endif

  uint32_t now = millis();
  if (t_led && now - t_led > 30) {    // end the flash
    led(0, 0, 4);
    t_led = 0;
  }
  if (now - t_stats > 5000) {         // short status line every 5 s
    t_stats = now;
    char msg[96];
    snprintf(msg, sizeof(msg), "tx ok %lu  bad %lu  fail %lu  last seq %lu",
             (unsigned long)n_ok, (unsigned long)n_bad,
             (unsigned long)n_send_fail, (unsigned long)last_seq);
    say_all(msg);
  }
}
