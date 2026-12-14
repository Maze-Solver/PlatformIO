// ir_cal_battery.cpp - IR calibration WITHOUT the USB cable (2026-12-12).
// Every press of RESET records one surface into EEPROM; plug the USB in afterwards to read all.
// Boot: prints every stored reading, then the LED blinks 6 s (take your hand away), then the
// IR is read for 3 s (LED on), min/avg/max + supply voltage go into the next slot, LED off = done.
// Motors are held OFF. Send 'c' over serial (within the 6 s) to clear all slots.
// Slots: EEPROM 3000.. (the full_run maps are at 0 and 512 and are not touched).
// PlatformIO env "ir_cal_battery". 500000 baud.
#include <Arduino.h>
#include <EEPROM.h>
const uint8_t IR_PINS[8]={A0,A1,A2,A3,A4,A5,A6,A7};
const uint8_t MOTOR_PINS[8]={2,3,4,5,22,23,24,25};
const uint8_t LED_PIN=13;
const int EE_SLOTS=3000, EE_COUNT=3990, MAX_SLOTS=12;
const uint16_t SLOT_MAGIC=0xCA1B;
struct Slot { uint16_t magic,vcc,mn[8],avg[8],mx[8]; };
const char *const NAMES[MAX_SLOTS]={
  "1 A exit WHITE band (4x4 end cell, centre sensors on the band)",
  "2 A BLACK floor (4x4)",
  "3 Bridge WHITE (array on white, no line under it)",
  "4 Bridge LINE (black line under the centre sensors)",
  "5 B start NEAR white band",
  "6 B start FAR white band",
  "7 B finish tile CENTRE",
  "8 B BLACK floor (9x9)",
  "9 extra","10 extra","11 extra","12 extra"};
uint16_t readVccMv(){
  ADCSRB&=~_BV(MUX5);ADMUX=_BV(REFS0)|_BV(MUX4)|_BV(MUX3)|_BV(MUX2)|_BV(MUX1);
  uint16_t r=0;
  for(uint8_t k=0;k<12;k++){ADCSRA|=_BV(ADSC);while(bit_is_set(ADCSRA,ADSC)){}r=ADC;}
  return r?(uint16_t)(1125300UL/r):0;
}
void printRow(const __FlashStringHelper *n,const uint16_t *v){
  Serial.print(n);for(uint8_t i=0;i<8;i++){Serial.print(' ');Serial.print(v[i]);}Serial.println();
}
void setup(){
  for(uint8_t i=0;i<8;i++){pinMode(MOTOR_PINS[i],OUTPUT);digitalWrite(MOTOR_PINS[i],LOW);}
  pinMode(LED_PIN,OUTPUT);
  Serial.begin(500000);
  uint8_t count=EEPROM.read(EE_COUNT);if(count>MAX_SLOTS)count=0;
  Serial.println(F("IR CAL (battery): stored readings A0..A7"));
  for(uint8_t k=0;k<count;k++){
    Slot s;EEPROM.get(EE_SLOTS+k*sizeof(Slot),s);
    if(s.magic!=SLOT_MAGIC)continue;
    Serial.print(F("SLOT "));Serial.print(NAMES[k]);Serial.print(F("  supply mV="));Serial.println(s.vcc);
    printRow(F("  min:"),s.mn);printRow(F("  avg:"),s.avg);printRow(F("  max:"),s.mx);
  }
  Serial.print(F("STORED "));Serial.println(count);
  // 6 s: blink, take the hand away. 'c' clears.
  for(uint16_t t=0;t<60;t++){
    digitalWrite(LED_PIN,(t/2)%2);delay(100);
    if(Serial.available() && Serial.read()=='c'){EEPROM.update(EE_COUNT,0);Serial.println(F("CLEARED (nothing recorded this time)"));digitalWrite(LED_PIN,LOW);return;}
  }
  if(count>=MAX_SLOTS){Serial.println(F("FULL"));return;}
  digitalWrite(LED_PIN,HIGH);
  uint32_t sum[8]={0};Slot s;s.magic=SLOT_MAGIC;
  for(uint8_t i=0;i<8;i++){s.mn[i]=1023;s.mx[i]=0;}
  uint16_t n=0;const unsigned long t0=millis();
  while(millis()-t0<3000UL){
    for(uint8_t i=0;i<8;i++){const uint16_t v=analogRead(IR_PINS[i]);sum[i]+=v;
      if(v<s.mn[i])s.mn[i]=v;
      if(v>s.mx[i])s.mx[i]=v;}
    ++n;delay(20);
  }
  for(uint8_t i=0;i<8;i++)s.avg[i]=sum[i]/n;
  s.vcc=readVccMv();
  EEPROM.put(EE_SLOTS+count*sizeof(Slot),s);EEPROM.update(EE_COUNT,count+1);
  digitalWrite(LED_PIN,LOW);
  Serial.print(F("RECORDED "));Serial.print(NAMES[count]);Serial.print(F("  supply mV="));Serial.println(s.vcc);
}
void loop(){}
