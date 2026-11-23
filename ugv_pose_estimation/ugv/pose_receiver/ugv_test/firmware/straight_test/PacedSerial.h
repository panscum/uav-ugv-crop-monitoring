#pragma once
#include <Arduino.h>
void expire();
// Keep 921600 baud but separate 32-byte bursts for the USB serial adapter.
// Service actuator deadlines during pacing; never refresh the watchdog here.
class PacedOutput : public Print {
  uint8_t used=0;
 public:
  using Print::write;
  size_t write(uint8_t value) override {
    size_t result=Serial.write(value);
    if(++used>=32 || value=='\n'){
      Serial.flush();used=0;delay(1);expire();
    }
    return result;
  }
};
static PacedOutput serialOutput;
