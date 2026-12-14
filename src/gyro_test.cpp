// gyro_test.cpp - automatic MPU6050 check. Robot ON THE FLOOR in an open cell (it turns in place).
// 1 I2C scan  2 WHO_AM_I  3 init + bias  4 still 3 s (read errors, drift)
// 5 motor stress: turn +90 then -90 with gyro (counts read errors while motors run).
// Same address/registers/scaling/pins as full_run.cpp. 500000 baud. Env "gyro_test".
#include <Arduino.h>
#include <Wire.h>
const uint8_t MPU_ADDR=0x68;
const float YAW_SIGN=-1.0f, GYRO_LSB=131.0f;
const uint8_t LEFT_RPWM=2, LEFT_LPWM=3, RIGHT_RPWM=4, RIGHT_LPWM=5;
const uint8_t LEFT_REN=22, LEFT_LEN=23, RIGHT_REN=24, RIGHT_LEN=25;
const bool LEFT_REVERSED=false, RIGHT_REVERSED=true;
const int TURN_PWM=72;
float bias=0,yaw=0;uint32_t lastUs=0;
uint32_t reads=0,fails=0;
void setMotor(uint8_t rpwm,uint8_t lpwm,int pwm,bool reverse){
  if(reverse)pwm=-pwm;
  if(pwm>0){analogWrite(lpwm,0);analogWrite(rpwm,pwm);}
  else if(pwm<0){analogWrite(rpwm,0);analogWrite(lpwm,-pwm);}
  else{analogWrite(rpwm,0);analogWrite(lpwm,0);}
}
void drive(int l,int r){setMotor(LEFT_RPWM,LEFT_LPWM,l,LEFT_REVERSED);setMotor(RIGHT_RPWM,RIGHT_LPWM,r,RIGHT_REVERSED);}
bool wr(uint8_t reg,uint8_t v){Wire.beginTransmission(MPU_ADDR);Wire.write(reg);Wire.write(v);return Wire.endTransmission()==0;}
int rd8(uint8_t reg){
  Wire.beginTransmission(MPU_ADDR);Wire.write(reg);
  if(Wire.endTransmission(false)!=0)return -1;
  if(Wire.requestFrom((int)MPU_ADDR,1)!=1)return -1;
  return Wire.read();
}
bool readZ(int16_t &z){
  ++reads;
  Wire.beginTransmission(MPU_ADDR);Wire.write((uint8_t)0x47);
  if(Wire.endTransmission(false)!=0){++fails;return false;}
  if(Wire.requestFrom((int)MPU_ADDR,2)!=2){++fails;return false;}
  uint8_t hi=Wire.read(),lo=Wire.read();z=(int16_t)((uint16_t(hi)<<8)|lo);return true;
}
bool update(float &rate){
  int16_t z;if(!readZ(z))return false;
  uint32_t t=micros();float dt=(t-lastUs)*1e-6f;lastUs=t;
  rate=YAW_SIGN*(z-bias)/GYRO_LSB;if(dt>0&&dt<0.1f)yaw+=rate*dt;return true;
}
void verdict(const __FlashStringHelper *m){Serial.print(F("VERDICT: "));Serial.println(m);}
void turnTest(float target){
  Serial.print(F("=== TURN to "));Serial.print(target,0);Serial.println(F(" deg (motors on)"));
  uint32_t f0=fails,r0=reads;unsigned long t0=millis(),tp=0;float rate=0;
  while(millis()-t0<4000){
    update(rate);
    float e=target-yaw;
    if(fabs(e)<3.0f)break;
    int p=fabs(e)>25?TURN_PWM:45;
    if(e>0)drive(p,-p);else drive(-p,p);
    if(millis()-tp>=250){tp=millis();Serial.print(F("  t="));Serial.print((millis()-t0)/1000.0f,2);
      Serial.print(F(" yaw="));Serial.print(yaw,1);Serial.print(F(" rate="));Serial.print(rate,1);
      Serial.print(F(" fails="));Serial.println(fails-f0);}
    delay(2);
  }
  drive(0,0);delay(300);for(int i=0;i<50;i++){update(rate);delay(2);}
  Serial.print(F("RESULT turn: yaw="));Serial.print(yaw,1);Serial.print(F(" time s="));Serial.print((millis()-t0)/1000.0f,2);
  Serial.print(F(" read fails="));Serial.print(fails-f0);Serial.print('/');Serial.println(reads-r0);
}
void setup(){
  pinMode(LEFT_RPWM,OUTPUT);pinMode(LEFT_LPWM,OUTPUT);pinMode(RIGHT_RPWM,OUTPUT);pinMode(RIGHT_LPWM,OUTPUT);
  pinMode(LEFT_REN,OUTPUT);pinMode(LEFT_LEN,OUTPUT);pinMode(RIGHT_REN,OUTPUT);pinMode(RIGHT_LEN,OUTPUT);
  drive(0,0);
  digitalWrite(LEFT_REN,HIGH);digitalWrite(LEFT_LEN,HIGH);digitalWrite(RIGHT_REN,HIGH);digitalWrite(RIGHT_LEN,HIGH);
  Serial.begin(500000);
  Serial.println(F("GYRO TEST. Robot on the floor, open space: it will turn in place."));
  Wire.begin();Wire.setClock(400000UL);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000,true);
  Serial.println(F("(I2C timeout 3 ms on)"));
#endif
  delay(100);
  // 1. scan
  Serial.print(F("1 I2C SCAN: found"));uint8_t n=0;bool mpu=false;
  for(uint8_t a=1;a<127;a++){Wire.beginTransmission(a);if(Wire.endTransmission()==0){Serial.print(F(" 0x"));Serial.print(a,HEX);++n;if(a==MPU_ADDR)mpu=true;}}
  if(!n)Serial.print(F(" NOTHING"));Serial.println();
  if(!mpu){verdict(F("MPU6050 NOT FOUND at 0x68: check SDA->20, SCL->21, VCC, GND (AD0 must be LOW)"));return;}
  // 2. who am i
  int who=rd8(0x75);
  Serial.print(F("2 WHO_AM_I = 0x"));Serial.print(who,HEX);
  Serial.println(who==0x68?F(" (MPU6050 OK)"):F(" (unexpected: clone/other chip, may still work)"));
  // 3. init
  if(!wr(0x6B,0x00)||!wr(0x1B,0x00)){verdict(F("MPU6050 does not accept writes (wake/config failed)"));return;}
  delay(100);
  int32_t sum=0;int ok=0;
  for(int i=0;i<400;i++){int16_t z;if(readZ(z)){sum+=z;++ok;}delay(3);}
  if(ok<350){Serial.print(F("3 INIT: only "));Serial.print(ok);Serial.println(F("/400 reads OK"));verdict(F("I2C link unreliable even with motors off"));return;}
  bias=sum/(float)ok;
  Serial.print(F("3 INIT: bias raw="));Serial.print(bias,1);Serial.print(F(" ("));Serial.print(bias/GYRO_LSB,2);
  Serial.print(F(" deg/s) reads OK "));Serial.print(ok);Serial.println(F("/400"));
  // 4. still
  Serial.println(F("4 STILL 3 s (motors off)"));
  yaw=0;lastUs=micros();uint32_t f0=fails,r0=reads;float rate=0;unsigned long t0=millis();
  while(millis()-t0<3000){update(rate);delay(2);}
  Serial.print(F("RESULT still: drift deg="));Serial.print(yaw,2);Serial.print(F(" read fails="));
  Serial.print(fails-f0);Serial.print('/');Serial.println(reads-r0);
  bool stillBad=(fails-f0)>0;
  // 5. motor stress
  Serial.println(F("5 MOTOR STRESS: turning in 2 s"));delay(2000);
  yaw=0;lastUs=micros();
  uint32_t fm=fails;
  turnTest(90);turnTest(0);
  uint32_t motorFails=fails-fm;
  Serial.print(F("TOTAL read fails: "));Serial.print(fails);Serial.print('/');Serial.println(reads);
  if(stillBad)verdict(F("read errors with motors OFF: loose I2C wire / power to the MPU6050"));
  else if(motorFails>0)verdict(F("read errors only while motors run: motor noise / loose wire shaken loose"));
  else verdict(F("gyro OK: no read errors, turns measured"));
}
void loop(){}
