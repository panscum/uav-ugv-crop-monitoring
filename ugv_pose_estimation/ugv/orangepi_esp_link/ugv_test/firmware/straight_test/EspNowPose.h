#pragma once
// ESP-NOW pose reception for the UGV (ESP8266). Receive-side only: nothing here
// touches the motors, the watchdog or the command protocol. The .ino uses just
// setupPose(), servicePose() and printPose(), with the same behaviour as before.
//
// Changes from the previous version:
//  - servicePose() drains the whole (8-slot, bounded) queue each pass and keeps
//    the NEWEST packet, so the pose reported in STATUS is never stale behind a
//    backlog. Older queued packets it skips are counted as "superseded".
//  - Duplicate / out-of-order packets are ignored (sequence check), with a
//    restart rule so a rebooted drone script is accepted straight away.
//  - Age is tracked with millis(): no micros() wrap after ~71 min, so the old
//    ">60 s silence => 65535" special case is no longer needed.
//  - Extra diagnostics in the "radio" object (all new keys; existing keys and
//    the "pose" object are unchanged): receive rate, ms since last packet,
//    sender MAC, duplicates, sequence gaps, superseded, foreign senders.
//  - Optional sender filter (DRONE_MAC) and optional streaming of every new pose
//    as its own line (POSE_STREAM), both OFF by default.

#include <ESP8266WiFi.h>
#include <math.h>
extern "C" {
#include <espnow.h>
#include <user_interface.h>
}

// ---------------------------------------------------------------- settings
// Must match the drone transmitter. Retains its 24-byte little-endian format.
static const uint8_t WIFI_CHANNEL = 1;
// Accept packets only from this sender (the drone ESP's MAC, shown as "sender"
// in STATUS). All zeros = accept any sender (default).
static const uint8_t DRONE_MAC[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
// 1 = also print each new pose immediately as its own line:
//       {"pose_stream":{...same fields as "pose"...}}
//     (more poses reach the host; the host's command reader already skips lines
//     without a matching "id"). 0 = poses only inside STATUS replies (default,
//     identical serial behaviour to before).
#define POSE_STREAM 0
// --------------------------------------------------------------------------

static const uint8_t POSE_LEN = 24;
static const uint8_t POSE_QN = 8;

struct PoseItem {
  uint8_t pkt[POSE_LEN];
  uint32_t receivedMs;      // millis() when the radio callback got it
  uint8_t mac[6];           // sender
};

static PoseItem poseQueue[POSE_QN];
static volatile uint8_t poseHead = 0, poseTail = 0;
// written in the radio callback
static volatile uint32_t poseRx = 0, poseBad = 0, poseDrop = 0, poseForeign = 0;
// written in the main loop only
static PoseItem latestPose;
static bool havePose = false, radioReady = false;
static uint32_t poseDup = 0, poseSeqGaps = 0, poseSuperseded = 0;
static uint16_t lastSeq = 0;
static float poseRateHz = 0;
static uint32_t lastArrivalMs = 0;

static bool droneFilterOn() {
  for (uint8_t i = 0; i < 6; i++) if (DRONE_MAC[i]) return true;
  return false;
}

// Runs in the Wi-Fi task: short, no Serial, no heap.
static void receivePose(uint8_t *mac, uint8_t *data, uint8_t len) {
  if (droneFilterOn() && memcmp(mac, DRONE_MAC, 6) != 0) { poseForeign++; return; }
  if (len != POSE_LEN) { poseBad++; return; }
  uint8_t checksum = 0;
  for (uint8_t i = 2; i < 23; i++) checksum ^= data[i];
  if (data[0] != 0xAA || data[1] != 0x55 || checksum != data[23]) { poseBad++; return; }
  float v;
  for (uint8_t i = 6; i <= 18; i += 4) {          // x, y, yaw, sigma
    memcpy(&v, data + i, 4);
    if (!isfinite(v) || (i == 18 && v < 0)) { poseBad++; return; }
  }
  uint8_t next = (poseHead + 1) % POSE_QN;
  if (next == poseTail) { poseDrop++; return; }    // queue full: drop newest
  memcpy(poseQueue[poseHead].pkt, data, POSE_LEN);
  memcpy(poseQueue[poseHead].mac, mac, 6);
  poseQueue[poseHead].receivedMs = millis();
  poseHead = next;
  poseRx++;
}

static void setupPose() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_sleep_type(NONE_SLEEP_T);
  wifi_set_channel(WIFI_CHANNEL);
  radioReady = esp_now_init() == 0;
  if (radioReady) {
    esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
    esp_now_register_recv_cb(receivePose);
  }
}

static uint32_t poseAgeNow(const PoseItem &p) {
  uint16_t age;
  memcpy(&age, p.pkt + 4, 2);
  uint32_t total = (uint32_t)age + (millis() - p.receivedMs);   // wrap-safe
  return total > 65535 ? 65535 : total;
}

static void printPoseObject(const PoseItem &p) {
  uint16_t seq;
  float x, y, yaw, sigma;
  memcpy(&seq, p.pkt + 2, 2);
  memcpy(&x, p.pkt + 6, 4);
  memcpy(&y, p.pkt + 10, 4);
  memcpy(&yaw, p.pkt + 14, 4);
  memcpy(&sigma, p.pkt + 18, 4);
  Serial.printf("{\"seq\":%u,\"age_ms\":%lu,\"x\":%.6g,\"y\":%.6g,\"yaw_rad\":%.6g,\"sigma\":%.6g,\"flags\":%u}",
                seq, (unsigned long)poseAgeNow(p), x, y, yaw, sigma, p.pkt[22]);
}

static void servicePose() {
  // Bounded work: at most POSE_QN (8) items, each a 24-byte copy. Keeps the newest.
  bool got = false;
  while (poseTail != poseHead) {
    PoseItem &it = poseQueue[poseTail];
    uint16_t seq;
    memcpy(&seq, it.pkt + 2, 2);
    // After >1 s of silence, accept whatever arrives (drone script restarted).
    bool fresh = !(havePose || got) || (it.receivedMs - lastArrivalMs) > 1000;
    if (!fresh) {
      int16_t d = (int16_t)(uint16_t)(seq - lastSeq);
      // d == 0: duplicate. -200 <= d < 0: late / out of order. Anything further
      // back is treated as the drone script restarting (its seq starts over).
      if (d == 0 || (d < 0 && d >= -200)) {
        poseDup++;
        poseTail = (poseTail + 1) % POSE_QN;
        continue;
      }
      // seq counts every camera frame, so gaps include frames where the drone
      // did not see the car, not only packets lost on the air.
      if (d > 1 && d < 1000) poseSeqGaps += (uint32_t)(d - 1);
    }
    if (got) poseSuperseded++;
    uint32_t dt = it.receivedMs - lastArrivalMs;
    if (lastArrivalMs && dt > 0 && dt < 2000) {
      float inst = 1000.0f / (float)dt;
      poseRateHz = poseRateHz > 0 ? 0.8f * poseRateHz + 0.2f * inst : inst;
    }
    lastArrivalMs = it.receivedMs;
    latestPose = it;
    lastSeq = seq;
    got = true;
    poseTail = (poseTail + 1) % POSE_QN;
  }
  if (got) {
    havePose = true;
#if POSE_STREAM
    Serial.print("{\"pose_stream\":");
    printPoseObject(latestPose);
    Serial.println("}");
#endif
  }
}

static void printPose() {
  uint32_t sinceLast = havePose ? millis() - lastArrivalMs : 0;
  bool recent = havePose && sinceLast < 2000;
  Serial.printf(",\"radio\":{\"ready\":%s,\"channel\":%u,\"rx\":%lu,\"bad\":%lu,\"dropped\":%lu,"
                "\"duplicates\":%lu,\"seq_gaps\":%lu,\"superseded\":%lu,\"foreign\":%lu,"
                "\"rate_hz\":%.1f,",
                radioReady ? "true" : "false", WIFI_CHANNEL, (unsigned long)poseRx,
                (unsigned long)poseBad, (unsigned long)poseDrop, (unsigned long)poseDup,
                (unsigned long)poseSeqGaps, (unsigned long)poseSuperseded,
                (unsigned long)poseForeign, recent ? poseRateHz : 0.0f);
  if (havePose) {
    Serial.printf("\"last_rx_ms\":%lu,\"sender\":\"%02X:%02X:%02X:%02X:%02X:%02X\",",
                  (unsigned long)sinceLast, latestPose.mac[0], latestPose.mac[1],
                  latestPose.mac[2], latestPose.mac[3], latestPose.mac[4], latestPose.mac[5]);
  } else {
    Serial.print("\"last_rx_ms\":null,\"sender\":null,");
  }
  Serial.printf("\"mac\":\"%s\"},\"pose\":", WiFi.macAddress().c_str());
  if (!havePose) { Serial.print("null"); return; }
  printPoseObject(latestPose);
}
