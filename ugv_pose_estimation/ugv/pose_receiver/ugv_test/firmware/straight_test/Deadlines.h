#pragma once
#include <stdint.h>

// V5: forward throttle may be set between 1550 and FORWARD_CAP_US (the heavier car
// needs ~1560 to move); 1500 is stop. Nothing between 1500 and 1550, nothing above the cap.
const uint32_t FORWARD_MIN_US = 1550;
const uint32_t FORWARD_CAP_US = 1560;
// V5: a driving session may last up to 5 minutes (row following). The 250 ms command
// watchdog below is unchanged and is what stops the car if commands stop arriving.
const uint32_t MAX_RUN_MS = 300000;
inline bool validThrottlePulse(uint32_t pulse) {
  return pulse == 1500 || (pulse >= FORWARD_MIN_US && pulse <= FORWARD_CAP_US);
}
// Shared by the actual firmware and native fault tests; wrap-safe millis math.
inline const char *expiredReason(uint32_t now, bool active, uint32_t commandAt,
    uint32_t beganAt, uint32_t duration) {
  if (!active) return nullptr;
  if (uint32_t(now-beganAt) >= duration) return "DURATION_LIMIT";
  if (uint32_t(now-commandAt)>250) return "COMMAND_WATCHDOG";
  return nullptr;
}
