// =====================================================================================
// ir_trace.cpp - hand-pushed IR recording (env "ir_trace", 2026-12-13).
// Purpose: the line follower loses the line at the same point of the bridge every run.
// Push the robot by hand (motors OFF) along ~50 cm of line around that point, on BATTERY
// (USB unplugged: the IR readings change with USB). All 8 IR sensors are recorded every
// 0.5 cm of right-wheel travel (left encoder is dead) into RAM, saved to EEPROM when the
// robot stops moving, and printed at the next boot (plug in USB, press RESET).
//
// Steps: 1. Place the robot ~10 cm before the problem point, centred on the line.
//        2. Battery on, USB unplugged. LED blinks fast 3 s = keep still.
//        3. LED steady ON = recording: push slowly (about 5 cm/s) along the line.
//        4. Stop and hold still 2 s: LED blinks slowly = saved. Max 60 cm.
//        5. Plug in USB: the recording is printed at boot.
// EEPROM: header at 990, samples at 1000..2919 (overwrites full_run's event log area:
// wipe the memory after re-uploading full_run).
// =====================================================================================
#include <Arduino.h>
#include <EEPROM.h>

const uint8_t LEFT_REN=22, LEFT_LEN=23, RIGHT_REN=24, RIGHT_LEN=25;
const uint8_t LEFT_RPWM=2, LEFT_LPWM=3, RIGHT_RPWM=4, RIGHT_LPWM=5;
const uint8_t RIGHT_ENC_A=19;
const float RIGHT_TICKS_PER_CM=23.36f;
const uint8_t IR_PINS[8]={A0,A1,A2,A3,A4,A5,A6,A7};
const uint8_t LED_PIN=LED_BUILTIN;
// Line-follower thresholds in full_run.cpp (value above = black), shown in the printout.
const int LT_THRESHOLD[8]={835,807,830,843,848,810,848,920};

const float STEP_CM=0.5f;
const uint8_t MAX_SAMPLES=120;                 // 60 cm
const int EE_HDR=990, EE_DATA=1000;
const uint16_t TRACE_MAGIC=0x7A3C;
struct Hdr { uint16_t magic; uint8_t n; uint8_t pad; uint16_t vcc; };

volatile uint32_t rightTicks=0;
void onRightTick(){++rightTicks;}
float cmNow(){noInterrupts();uint32_t t=rightTicks;interrupts();return t/RIGHT_TICKS_PER_CM;}

uint16_t readVccMv(){
  ADCSRB&=~_BV(MUX5);ADMUX=_BV(REFS0)|_BV(MUX4)|_BV(MUX3)|_BV(MUX2)|_BV(MUX1);
  uint16_t r=0;
  for(uint8_t k=0;k<12;k++){ADCSRA|=_BV(ADSC);while(bit_is_set(ADCSRA,ADSC)){}r=ADC;}
  return r?(uint16_t)(1125300UL/r):0;
}
int readIr(uint8_t i){long s=0;for(uint8_t k=0;k<4;k++)s+=analogRead(IR_PINS[i]);return (int)(s/4);}

uint16_t buf[MAX_SAMPLES][8];

void printSaved(){
  Hdr h;EEPROM.get(EE_HDR,h);
  if(h.magic!=TRACE_MAGIC||h.n==0||h.n>MAX_SAMPLES){Serial.println(F("IR TRACE: nothing saved"));return;}
  Serial.print(F("IR TRACE (hand push, battery): samples="));Serial.print(h.n);
  Serial.print(F(" length cm="));Serial.print(h.n*STEP_CM,1);
  Serial.print(F(" supply mV="));Serial.println(h.vcc);
  Serial.print(F("line threshold (above = black):"));
  for(uint8_t i=0;i<8;i++){Serial.print(' ');Serial.print(LT_THRESHOLD[i]);}Serial.println();
  Serial.println(F("cm     A0   A1   A2   A3   A4   A5   A6   A7   (B = above threshold)"));
  for(uint8_t k=0;k<h.n;k++){
    Serial.print(k*STEP_CM,1);Serial.print('\t');
    for(uint8_t i=0;i<8;i++){
      uint16_t v;EEPROM.get(EE_DATA+(k*8+i)*2,v);
      Serial.print(v);Serial.print(v>LT_THRESHOLD[i]?'B':' ');Serial.print(' ');
    }
    Serial.println();
  }
  Serial.println(F("IR TRACE END"));
}

void setup(){
  Serial.begin(500000);
  pinMode(LED_PIN,OUTPUT);
  // Motors OFF: drivers disabled, PWM low.
  const uint8_t outs[8]={LEFT_RPWM,LEFT_LPWM,RIGHT_RPWM,RIGHT_LPWM,LEFT_REN,LEFT_LEN,RIGHT_REN,RIGHT_LEN};
  for(uint8_t i=0;i<8;i++){pinMode(outs[i],OUTPUT);digitalWrite(outs[i],LOW);}
  for(uint8_t i=0;i<8;i++)pinMode(IR_PINS[i],INPUT);
  pinMode(RIGHT_ENC_A,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A),onRightTick,CHANGE);
  Serial.println(F("IR TRACE TEST (ir_trace.cpp): motors OFF, push by hand"));
  Serial.print(F("SUPPLY NOW mV="));Serial.println(readVccMv());
  printSaved();
  // 3 s fast blink: keep still.
  for(uint8_t i=0;i<30;i++){digitalWrite(LED_PIN,i%2);delay(100);}
  digitalWrite(LED_PIN,HIGH);
  Serial.println(F("RECORDING: push slowly along the line, stop and hold 2 s to save"));
}

void loop(){
  static uint8_t n=0;
  static float next=0;
  static float lastCm=0;
  static unsigned long lastMove=millis();
  static bool saved=false;
  if(saved){digitalWrite(LED_PIN,(millis()/500)%2);return;}   // slow blink = saved
  const float cm=cmNow();
  if(cm-lastCm>0.1f){lastCm=cm;lastMove=millis();}
  while(cm>=next && n<MAX_SAMPLES){
    for(uint8_t i=0;i<8;i++)buf[n][i]=(uint16_t)readIr(i);
    ++n;next+=STEP_CM;
  }
  const bool stopped=millis()-lastMove>2000UL;
  if((n>=10 && stopped) || n>=MAX_SAMPLES){
    // Save only a real push (>= 5 cm): a boot on USB without moving keeps the old recording.
    Hdr h;h.magic=0;h.n=n;h.pad=0;h.vcc=readVccMv();
    EEPROM.put(EE_HDR,h);
    for(uint8_t k=0;k<n;k++)for(uint8_t i=0;i<8;i++)EEPROM.put(EE_DATA+(k*8+i)*2,buf[k][i]);
    h.magic=TRACE_MAGIC;EEPROM.put(EE_HDR,h);
    saved=true;
    Serial.print(F("SAVED samples="));Serial.println(n);
  }
}
