#include <Arduino.h>

const uint8_t FRONT_TRIG = 30;
const uint8_t FRONT_ECHO = 31;
const uint8_t LEFT_TRIG = 32;
const uint8_t LEFT_ECHO = 33;
const uint8_t RIGHT_TRIG = 34;
const uint8_t RIGHT_ECHO = 35;

const unsigned long ECHO_TIMEOUT_US = 30000;

float readDistanceCm(uint8_t trigPin, uint8_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  const unsigned long duration =
      pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);

  if (duration == 0) {
    return -1.0;
  }

  return duration * 0.0343 / 2.0;
}

void printDistance(const char *label, uint8_t trigPin, uint8_t echoPin) {
  const float distanceCm = readDistanceCm(trigPin, echoPin);

  Serial.print(label);
  Serial.print(": ");
  if (distanceCm < 0) {
    Serial.println("no echo");
  } else {
    Serial.print(distanceCm, 1);
    Serial.println(" cm");
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);
  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  digitalWrite(FRONT_TRIG, LOW);
  digitalWrite(LEFT_TRIG, LOW);
  digitalWrite(RIGHT_TRIG, LOW);

  Serial.println("Ultrasonic sensor calibration test");
  Serial.println("Measure a known distance and compare each reading.");
}

void loop() {
  printDistance("Front", FRONT_TRIG, FRONT_ECHO);
  delay(60);
  printDistance("Left ", LEFT_TRIG, LEFT_ECHO);
  delay(60);
  printDistance("Right", RIGHT_TRIG, RIGHT_ECHO);
  Serial.println("---");
  delay(500);
}
