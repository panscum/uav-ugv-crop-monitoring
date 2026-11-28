// USB motor control with ESP-NOW pose telemetry. Boots neutral; no Wi-Fi AP/server.
#include <ESP8266WiFi.h>
#include <Servo.h>
#include "Deadlines.h"
#include "PacedSerial.h"
#include "EspNowPose.h"
extern "C" {
#include <user_interface.h>
}
Servo throttle, steering;
bool active=false,steeringOnly=false;
uint32_t commandAt=0,beganAt=0,durationMs=0,sequence=0;
char session[33]={0};
const char *reason="BOOT_DISARMED";
char input[192];unsigned used=0;bool dropping=false;uint32_t inputAt=0;
void neutral(){throttle.writeMicroseconds(1500);steering.writeMicroseconds(1700);}
void stopTest(const char *why){neutral();active=false;steeringOnly=false;session[0]=0;reason=why;}
void expire(){
  if(steeringOnly){if(active && uint32_t(millis()-commandAt)>250)stopTest("COMMAND_WATCHDOG");return;}
  const char *why=expiredReason(millis(),active,commandAt,beganAt,durationMs);if(why)stopTest(why);
}
bool number(const char *s,uint32_t maximum,uint32_t &value){
  if(!s||!*s||strlen(s)>10)return false;
  uint32_t n=0;
  for(;*s;s++){if(*s<'0'||*s>'9')return false;uint32_t digit=*s-'0';if(digit>maximum||n>(maximum-digit)/10)return false;n=n*10+digit;}
  value=n;return true;
}
void error(uint32_t id,const char *message){
  serialOutput.printf("{\"id\":%lu,\"ok\":false,\"error\":\"%s\"}\n",(unsigned long)id,message);
}
void status(uint32_t id){
  serialOutput.printf("{\"id\":%lu,\"ok\":true,\"firmware\":\"UGV_SERIAL_V6\",\"transport\":\"usb_serial\",\"active\":%s,\"stop_us\":1500,\"centre_us\":1700,\"forward_cap_us\":%lu,\"watchdog_ms\":250,\"max_run_ms\":%lu,\"steering_min_us\":1300,\"steering_max_us\":2000,\"drive_steering_min_us\":%lu,\"drive_steering_max_us\":%lu,\"steering_hold\":true,\"reason\":\"%s\"",(unsigned long)id,active?"true":"false",(unsigned long)FORWARD_CAP_US,(unsigned long)MAX_RUN_MS,(unsigned long)DRIVE_STEER_MIN_US,(unsigned long)DRIVE_STEER_MAX_US,reason);
  printPose();serialOutput.println("}");
}
void command(char *line){
  expire();
  char *words[8],*save=nullptr;unsigned count=0;
  for(char *p=strtok_r(line," ", &save);p;p=strtok_r(nullptr," ",&save)){
    if(count==8){stopTest("INVALID_PACKET");error(0,"too_many_fields");return;}words[count++]=p;
  }
  uint32_t id=0;
  if(count<2||!number(words[1],0x7fffffff,id)||!id){stopTest("INVALID_PACKET");error(0,"bad_id");return;}
  if(!strcmp(words[0],"STOP")&&count==2){stopTest("OPERATOR_STOP");serialOutput.printf("{\"id\":%lu,\"ok\":true}\n",(unsigned long)id);return;}
  if(!strcmp(words[0],"STATUS")&&count==2){status(id);return;}
  bool hold=!strcmp(words[0],"STEER_ARM") && count==2;
  if(hold || (!strcmp(words[0],"ARM")&&count==3)){
    uint32_t requested=0;
    if(active||(!hold&&(!number(words[2],MAX_RUN_MS,requested)||requested<100))){error(id,"arm_refused");return;}
    neutral();
    snprintf(session,sizeof(session),"%08lx%08lx%08lx%08lx",(unsigned long)os_random(),(unsigned long)os_random(),(unsigned long)os_random(),(unsigned long)os_random());
    sequence=0;steeringOnly=hold;durationMs=requested;beganAt=commandAt=millis();active=true;reason="ACTIVE";
    serialOutput.printf("{\"id\":%lu,\"ok\":true,\"session\":\"%s\"}\n",(unsigned long)id,session);return;
  }
  if(!strcmp(words[0],"CMD")&&count==6){
    uint32_t seq,pulse,steer;
    if(!active||strcmp(words[2],session)){error(id,"disarmed_or_wrong_session");return;}
    if(!number(words[3],0xffffffff,seq)||seq<=sequence||!number(words[4],FORWARD_CAP_US,pulse)||!validThrottlePulse(pulse)||(steeringOnly&&pulse!=1500)||!number(words[5],2000,steer)||steer<1300||(!steeringOnly&&!validDriveSteering(steer))){stopTest("INVALID_PACKET");error(id,"invalid_command");return;}
    sequence=seq;commandAt=millis();throttle.writeMicroseconds(pulse);steering.writeMicroseconds(steer);
    serialOutput.printf("{\"id\":%lu,\"ok\":true}\n",(unsigned long)id);return;
  }
  stopTest("INVALID_PACKET");error(id,"unsupported_command");
}
void setup(){
  throttle.attach(D1,1000,2000);steering.attach(D2,1000,2400);neutral();
  setupPose();
  Serial.begin(921600);Serial.println("UGV_SERIAL_V6 BOOT_DISARMED");
}
void loop(){
  expire();
  if(used&&uint32_t(millis()-inputAt)>100){used=0;dropping=true;stopTest("PARTIAL_PACKET_TIMEOUT");}
  for(unsigned budget=0;budget<64&&Serial.available();budget++){
    expire();char c=Serial.read();
    if(c=='\n'){
      if(!dropping){input[used]=0;command(input);}
      used=0;dropping=false;continue;
    }
    if(!used&&!dropping)inputAt=millis();
    if(dropping)continue;
    if(c<' '||c>'~'||used>=sizeof(input)-1){dropping=true;used=0;stopTest("INVALID_SERIAL_FRAME");continue;}
    input[used++]=c;
  }
  expire();servicePose();expire();yield();
}
