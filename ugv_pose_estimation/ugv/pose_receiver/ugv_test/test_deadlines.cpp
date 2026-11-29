// Native check of the firmware's motion limits (Deadlines.h), no ESP needed:
//   g++ -std=c++11 -I firmware/straight_test test_deadlines.cpp -o /tmp/test_deadlines && /tmp/test_deadlines
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "Deadlines.h"

int main() {
  // throttle: stop (1500) or forward 1550..1560 only
  assert(validThrottlePulse(1500));
  for (unsigned p = 1550; p <= 1600; p++) assert(validThrottlePulse(p));
  for (unsigned p : {1000u, 1499u, 1501u, 1520u, 1549u, 1601u, 1700u, 2000u}) assert(!validThrottlePulse(p));
  // steering while driving
  for (unsigned p : {1400u, 1750u, 1900u, 2000u}) assert(validDriveSteering(p));
  for (unsigned p : {0u, 1399u, 2001u, 2400u}) assert(!validDriveSteering(p));
  // the 250 ms command watchdog is unchanged
  assert(!expiredReason(1000, true, 900, 0, MAX_RUN_MS));
  assert(!strcmp(expiredReason(1000, true, 749, 0, MAX_RUN_MS), "COMMAND_WATCHDOG"));
  // sessions end at the requested duration (up to MAX_RUN_MS = 5 min)
  assert(!strcmp(expiredReason(60000, true, 59990, 0, 60000), "DURATION_LIMIT"));
  assert(!expiredReason(299000, true, 298900, 0, MAX_RUN_MS));
  assert(!strcmp(expiredReason(300000, true, 299900, 0, MAX_RUN_MS), "DURATION_LIMIT"));
  // millis() wrap-around
  assert(!expiredReason(100, true, 0xFFFFFFC0u, 0xFFFFFFC0u, 60000));
  assert(!strcmp(expiredReason(200, true, 0xFFFFFFC0u, 0xFFFFFFC0u, 60000), "COMMAND_WATCHDOG"));
  assert(!expiredReason(5000, false, 0, 0, 100));
  std::puts("OK: throttle 1500 or 1550-1600 only; 250 ms watchdog and session limit hold");
  return 0;
}
