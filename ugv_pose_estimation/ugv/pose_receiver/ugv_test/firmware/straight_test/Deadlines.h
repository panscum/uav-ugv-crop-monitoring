#pragma once
#include <stdint.h>

inline bool validThrottlePulse(uint32_t pulse) {
  return pulse == 1500 || pulse == 1550;
}
// Shared by the actual firmware and native fault tests; wrap-safe millis math.
inline const char *expiredReason(uint32_t now, bool active, uint32_t commandAt,
    uint32_t beganAt, uint32_t duration) {
  if (!active) return nullptr;
  if (uint32_t(now-beganAt) >= duration) return "DURATION_LIMIT";
  if (uint32_t(now-commandAt)>250) return "COMMAND_WATCHDOG";
  return nullptr;
}
