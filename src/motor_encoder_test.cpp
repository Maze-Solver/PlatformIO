// motor_encoder_test.cpp - runs each motor alone, then both, and counts its encoder.
// LIFT THE ROBOT (wheels off the ground) before it starts. 5 s countdown after reset.
// Steps (TEST_PWM, STEP_MS each, 1 s pause between): L fwd, L rev, R fwd, R rev, both fwd.
// Same pins / reversal / enables as full_run.cpp. 500000 baud. Env "motor_encoder_test".
#include <Arduino.h>
const uint8_t LEFT_RPWM=2, LEFT_LPWM=3, RIGHT_RPWM=4, RIGHT_LPWM=5;
const uint8_t LEFT_REN=22, LEFT_LEN=23, RIGHT_REN=24, RIGHT_LEN=25;
const bool LEFT_REVERSED=false, RIGHT_REVERSED=true;
const uint8_t LEFT_ENC_A=18, RIGHT_ENC_A=19;
const float LEFT_TICKS_PER_CM=23.50f, RIGHT_TICKS_PER_CM=23.36f;
const int TEST_PWM=90;
const unsigned long STEP_MS=2000;
volatile uint32_t leftTicks=0,rightTicks=0;
void onLeftTick(){++leftTicks;}
void onRightTick(){++rightTicks;}
void setMotor(uint8_t rpwm,uint8_t lpwm,int pwm,bool reverse){
  if(reverse)pwm=-pwm;
  if(pwm>0){analogWrite(lpwm,0);analogWrite(rpwm,pwm);}
  else if(pwm<0){analogWrite(rpwm,0);analogWrite(lpwm,-pwm);}
  else{analogWrite(rpwm,0);analogWrite(lpwm,0);}
}
void drive(int l,int r){setMotor(LEFT_RPWM,LEFT_LPWM,l,LEFT_REVERSED);setMotor(RIGHT_RPWM,RIGHT_LPWM,r,RIGHT_REVERSED);}
void ticks(uint32_t &l,uint32_t &r){noInterrupts();l=leftTicks;r=rightTicks;interrupts();}
void step(const __FlashStringHelper *name,int l,int r){
  Serial.print(F("=== STEP: "));Serial.print(name);Serial.print(F("  (L pwm="));Serial.print(l);
  Serial.print(F(" R pwm="));Serial.print(r);Serial.println(')');
  uint32_t l0,r0,a,b;ticks(l0,r0);
  drive(l,r);unsigned long t0=millis();
  while(millis()-t0<STEP_MS){
    delay(250);ticks(a,b);
    Serial.print(F("  t="));Serial.print((millis()-t0)/1000.0f,2);
    Serial.print(F(" L ticks="));Serial.print(a-l0);Serial.print(F(" R ticks="));Serial.println(b-r0);
  }
  drive(0,0);delay(300);ticks(a,b);
  Serial.print(F("RESULT "));Serial.print(name);
  Serial.print(F(": L ticks="));Serial.print(a-l0);Serial.print(F(" ("));Serial.print((a-l0)/LEFT_TICKS_PER_CM,1);
  Serial.print(F(" cm)  R ticks="));Serial.print(b-r0);Serial.print(F(" ("));Serial.print((b-r0)/RIGHT_TICKS_PER_CM,1);
  Serial.println(F(" cm)"));
  delay(700);
}
void setup(){
  pinMode(LEFT_RPWM,OUTPUT);pinMode(LEFT_LPWM,OUTPUT);pinMode(RIGHT_RPWM,OUTPUT);pinMode(RIGHT_LPWM,OUTPUT);
  pinMode(LEFT_REN,OUTPUT);pinMode(LEFT_LEN,OUTPUT);pinMode(RIGHT_REN,OUTPUT);pinMode(RIGHT_LEN,OUTPUT);
  drive(0,0);
  digitalWrite(LEFT_REN,HIGH);digitalWrite(LEFT_LEN,HIGH);digitalWrite(RIGHT_REN,HIGH);digitalWrite(RIGHT_LEN,HIGH);
  pinMode(LEFT_ENC_A,INPUT_PULLUP);pinMode(RIGHT_ENC_A,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),onLeftTick,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A),onRightTick,CHANGE);
  Serial.begin(500000);
  Serial.println(F("MOTOR + ENCODER TEST. LIFT THE ROBOT: wheels must be off the ground."));
  for(int s=5;s>0;s--){Serial.print(F("starting in "));Serial.println(s);delay(1000);}
  step(F("LEFT forward"),TEST_PWM,0);
  step(F("LEFT reverse"),-TEST_PWM,0);
  step(F("RIGHT forward"),0,TEST_PWM);
  step(F("RIGHT reverse"),0,-TEST_PWM);
  step(F("BOTH forward"),TEST_PWM,TEST_PWM);
  Serial.println(F("TEST DONE. Press RESET to run it again."));
}
void loop(){}
