#pragma once
#include <ESP8266WiFi.h>
#include <math.h>
extern "C" {
#include <espnow.h>
#include <user_interface.h>
}
// Must match the drone transmitter. Retains its 24-byte little-endian format.
static const uint8_t WIFI_CHANNEL = 1;
struct PoseItem { uint8_t pkt[24]; uint32_t receivedUs; };
static PoseItem poseQueue[8];
static volatile uint8_t poseHead=0, poseTail=0;
static volatile uint32_t poseRx=0, poseBad=0, poseDrop=0;
static PoseItem latestPose;
static bool havePose=false, radioReady=false;
static uint32_t poseAt=0;
static void receivePose(uint8_t *mac,uint8_t *data,uint8_t len){
  (void)mac;
  if(len!=24){poseBad++;return;}
  uint8_t checksum=0;
  for(unsigned i=2;i<23;i++)checksum^=data[i];
  if(data[0]!=0xAA||data[1]!=0x55||checksum!=data[23]){poseBad++;return;}
  float v;
  for(unsigned i=6;i<=18;i+=4){memcpy(&v,data+i,4);if(!isfinite(v)||(i==18&&v<0)){poseBad++;return;}}
  uint8_t next=(poseHead+1)%8;
  if(next==poseTail){poseDrop++;return;}
  memcpy(poseQueue[poseHead].pkt,data,24);
  poseQueue[poseHead].receivedUs=micros();
  poseHead=next;poseRx++;
}
static void setupPose(){
  WiFi.persistent(false);WiFi.mode(WIFI_STA);WiFi.disconnect();
  wifi_set_sleep_type(NONE_SLEEP_T);wifi_set_channel(WIFI_CHANNEL);
  radioReady=esp_now_init()==0;
  if(radioReady){esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);esp_now_register_recv_cb(receivePose);}
}
static void servicePose(){
  // Bounded work: consume at most one packet per motor loop; never print in callback.
  if(poseTail==poseHead)return;
  latestPose=poseQueue[poseTail];poseTail=(poseTail+1)%8;
  havePose=true;poseAt=millis();
}
static void printPose(){
  serialOutput.printf(",\"radio\":{\"ready\":%s,\"channel\":%u,\"rx\":%lu,\"bad\":%lu,\"dropped\":%lu,\"mac\":\"%s\"},\"pose\":",
    radioReady?"true":"false",WIFI_CHANNEL,(unsigned long)poseRx,(unsigned long)poseBad,(unsigned long)poseDrop,WiFi.macAddress().c_str());
  if(!havePose){serialOutput.print("null");return;}
  uint16_t seq,age;float x,y,yaw,sigma;
  memcpy(&seq,latestPose.pkt+2,2);memcpy(&age,latestPose.pkt+4,2);
  memcpy(&x,latestPose.pkt+6,4);memcpy(&y,latestPose.pkt+10,4);
  memcpy(&yaw,latestPose.pkt+14,4);memcpy(&sigma,latestPose.pkt+18,4);
  // After a long outage avoid micros() wrap making an ancient sample look fresh.
  uint32_t silence=millis()-poseAt;
  uint32_t queuedMs=(micros()-latestPose.receivedUs)/1000;
  uint32_t total= silence>60000 ? 65535 : min(uint32_t(65535),uint32_t(age)+queuedMs);
  serialOutput.printf("{\"seq\":%u,\"age_ms\":%lu,\"x\":%.6g,\"y\":%.6g,\"yaw_rad\":%.6g,\"sigma\":%.6g,\"flags\":%u}",seq,(unsigned long)total,x,y,yaw,sigma,latestPose.pkt[22]);
}
