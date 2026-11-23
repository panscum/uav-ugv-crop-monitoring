/*
  c3_selftest.ino  -  quick health check for an ESP32-C3 (C3 Mini / SuperMini).

  Arduino IDE settings:
    Board: "ESP32C3 Dev Module" (or "LOLIN C3 Mini")
    USB CDC On Boot: "Enabled"      <- needed to see Serial on the C3's USB port
  Open the Serial Monitor at 115200 after uploading.

  Tests:
    1. Chip info: model, revision, cores, CPU MHz, flash size, free RAM, MAC
    2. Wi-Fi radio: scans and lists nearby networks
    3. ESP-NOW: starts and stops ESP-NOW
    4. Pins: every exposed GPIO is checked for
         - stuck high/low (shorted to 3V3 or GND), using the internal pull-up/down
         - solder bridges to any other tested GPIO
       Leave all pins UNCONNECTED (nothing wired) while it runs.
    5. LED blink on the on-board LED (if it has one)
  It then repeats the pin test every 10 s, so you can re-run it after touching up joints.
*/

#include <WiFi.h>
#include <esp_now.h>

// GPIOs that are on the C3 Mini headers. 18/19 are USB D-/D+ (not tested: they
// carry this Serial connection). 11-17 are used by the flash chip.
static const int PINS[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 20, 21};
static const int NPINS = sizeof(PINS) / sizeof(PINS[0]);

// Boot/strapping pins that usually have a pull-up resistor (or the LED) on the
// board, so they normally read HIGH even with the internal pull-down: GPIO2,
// GPIO8 (LED / strapping) and GPIO9 (BOOT button). Skip the stuck-HIGH check on them.
static bool has_board_pullup(int p) { return p == 2 || p == 8 || p == 9; }

#ifndef LED_BUILTIN
#define LED_BUILTIN 8      // blue LED on most C3 SuperMini boards (active-low)
#endif

static int fails = 0;

static void line() { Serial.println("------------------------------------------------"); }

static void chip_info() {
  line();
  Serial.println("1. CHIP");
  Serial.printf("   Model %s  rev %d  cores %d  CPU %lu MHz\n", ESP.getChipModel(),
                ESP.getChipRevision(), ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  Serial.printf("   Flash %lu KB  (speed %lu MHz)\n", (unsigned long)(ESP.getFlashChipSize() / 1024),
                (unsigned long)(ESP.getFlashChipSpeed() / 1000000));
  Serial.printf("   Free heap %lu bytes\n", (unsigned long)ESP.getFreeHeap());
  WiFi.mode(WIFI_STA);
  Serial.printf("   MAC %s\n", WiFi.macAddress().c_str());
  Serial.println("   -> OK (if this prints, the chip, flash and USB all work)");
}

static void wifi_test() {
  line();
  Serial.println("2. WI-FI RADIO (scanning...)");
  int n = WiFi.scanNetworks();
  if (n <= 0) {
    Serial.println("   No networks found. FAIL if there is Wi-Fi nearby (check the antenna area).");
    fails++;
  } else {
    for (int i = 0; i < n && i < 8; i++)
      Serial.printf("   %-28s %4d dBm  ch %d\n", WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i));
    Serial.printf("   -> OK (%d networks)\n", n);
  }
  WiFi.scanDelete();
}

static void espnow_test() {
  line();
  Serial.println("3. ESP-NOW");
  if (esp_now_init() == ESP_OK) {
    Serial.println("   -> OK (started)");
    esp_now_deinit();
  } else {
    Serial.println("   -> FAIL (esp_now_init error)");
    fails++;
  }
}

static int read_with(int pin, int mode) {
  pinMode(pin, mode);
  delayMicroseconds(200);
  return digitalRead(pin);
}

static void pin_test() {
  line();
  Serial.println("4. PINS (leave all pins unconnected)");
  int bad = 0;
  for (int i = 0; i < NPINS; i++) {
    int p = PINS[i];
    int up = read_with(p, INPUT_PULLUP);
    int down = read_with(p, INPUT_PULLDOWN);
    if (up == 0) { Serial.printf("   GPIO%-2d stuck LOW  (short to GND?)\n", p); bad++; }
    if (down == 1 && !has_board_pullup(p)) { Serial.printf("   GPIO%-2d stuck HIGH (short to 3V3?)\n", p); bad++; }
  }
  // bridges: drive one pin LOW, every other pin pulled up should stay HIGH
  for (int i = 0; i < NPINS; i++) {
    for (int j = 0; j < NPINS; j++) pinMode(PINS[j], INPUT_PULLUP);
    pinMode(PINS[i], OUTPUT);
    digitalWrite(PINS[i], LOW);
    delayMicroseconds(200);
    for (int j = i + 1; j < NPINS; j++) {
      if (digitalRead(PINS[j]) == LOW) {
        Serial.printf("   GPIO%-2d is BRIDGED to GPIO%d\n", PINS[i], PINS[j]);
        bad++;
      }
    }
    pinMode(PINS[i], INPUT);
  }
  for (int j = 0; j < NPINS; j++) pinMode(PINS[j], INPUT);
  if (bad == 0) Serial.printf("   -> OK (%d pins, no shorts or bridges)\n", NPINS);
  else { Serial.printf("   -> FAIL: %d problem(s) above\n", bad); fails++; }
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 4000) delay(10);   // wait for the USB serial to open
  delay(500);
  Serial.println();
  Serial.println("ESP32-C3 SELF-TEST");
  chip_info();
  wifi_test();
  espnow_test();
  pin_test();
  line();
  Serial.printf("5. LED: GPIO%d should now blink once per second\n", LED_BUILTIN);
  line();
  Serial.println(fails == 0 ? "RESULT: ALL TESTS PASSED" : "RESULT: SOME TESTS FAILED (see above)");
  line();
}

void loop() {
  static uint32_t t_led = 0, t_pins = 0;
  static bool on = false;
  uint32_t now = millis();
  if (now - t_led >= 500) {
    t_led = now;
    on = !on;
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, on ? LOW : HIGH);
  }
  if (now - t_pins >= 10000) {        // re-check pins every 10 s
    t_pins = now;
    fails = 0;
    pin_test();
  }
}
