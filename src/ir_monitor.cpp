// ir_monitor.cpp - IR calibration helper. Motors held OFF. Prints the 8 raw IR values
// (A0..A7) every 100 ms at 500000 baud. PlatformIO env "ir_monitor".
#include <Arduino.h>
const uint8_t IR_PINS[8]={A0,A1,A2,A3,A4,A5,A6,A7};
const uint8_t MOTOR_PINS[8]={2,3,4,5,22,23,24,25};   // BTS7960 PWM + enables
void setup(){
  for(uint8_t i=0;i<8;i++){pinMode(MOTOR_PINS[i],OUTPUT);digitalWrite(MOTOR_PINS[i],LOW);}
  Serial.begin(500000);
  Serial.println(F("IR MONITOR: A0 A1 A2 A3 A4 A5 A6 A7"));
}
void loop(){
  for(uint8_t i=0;i<8;i++){Serial.print(analogRead(IR_PINS[i]));Serial.print(i<7?' ':'\n');}
  delay(100);
}
