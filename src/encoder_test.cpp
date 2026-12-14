// encoder_test.cpp - wheel encoder check. Motors held OFF. Push the robot by hand.
// Prints left/right ticks, cm (same scaling as full_run.cpp) and the raw pin levels
// every 200 ms at 500000 baud. PlatformIO env "encoder_test".
#include <Arduino.h>
const uint8_t LEFT_ENC_A=18, RIGHT_ENC_A=19;
const float LEFT_TICKS_PER_CM=23.50f, RIGHT_TICKS_PER_CM=23.36f;
const uint8_t MOTOR_PINS[8]={2,3,4,5,22,23,24,25};
volatile uint32_t leftTicks=0,rightTicks=0;
void onLeftTick(){++leftTicks;}
void onRightTick(){++rightTicks;}
void setup(){
  for(uint8_t i=0;i<8;i++){pinMode(MOTOR_PINS[i],OUTPUT);digitalWrite(MOTOR_PINS[i],LOW);}
  pinMode(LEFT_ENC_A,INPUT_PULLUP);pinMode(RIGHT_ENC_A,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),onLeftTick,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A),onRightTick,CHANGE);
  Serial.begin(500000);
  Serial.println(F("ENCODER TEST: motors OFF. Push the robot forward 25 cm by hand."));
}
void loop(){
  noInterrupts();uint32_t l=leftTicks,r=rightTicks;interrupts();
  Serial.print(F("L ticks="));Serial.print(l);Serial.print(F(" cm="));Serial.print(l/LEFT_TICKS_PER_CM,1);
  Serial.print(F(" pin18="));Serial.print(digitalRead(LEFT_ENC_A));
  Serial.print(F(" | R ticks="));Serial.print(r);Serial.print(F(" cm="));Serial.print(r/RIGHT_TICKS_PER_CM,1);
  Serial.print(F(" pin19="));Serial.println(digitalRead(RIGHT_ENC_A));
  delay(200);
}
