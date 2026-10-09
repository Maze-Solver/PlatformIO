#include <Arduino.h>

/*
  MAZE ROBOT - OBSTACLE AVOIDANCE

  Chassis: 18 cm width, 17 cm length
  Arduino Mega 2560
  3 x HC-SR04
  2 x BTS7960
  2 x DC motors

  Logic:
  - Front clear: move forward
  - Front near obstacle: slow down
  - Front blocked: stop
  - Check left and right
  - Turn toward clear path
  - Both blocked: stop
*/

// ========== ULTRASONIC PINS ==========

const int FRONT_TRIG = 30;
const int FRONT_ECHO = 31;

const int LEFT_TRIG = 32;
const int LEFT_ECHO = 33;

const int RIGHT_TRIG = 34;
const int RIGHT_ECHO = 35;

// ========== MOTOR DRIVER PINS ==========

const int LEFT_RPWM = 2;
const int LEFT_LPWM = 3;
const int LEFT_REN = 22;
const int LEFT_LEN = 23;

const int RIGHT_RPWM = 4;
const int RIGHT_LPWM = 5;
const int RIGHT_REN = 24;
const int RIGHT_LEN = 25;

// ========== MOTOR DIRECTION ==========

// Change after checking wheel rotation
const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = true;

// ========== ROBOT SETTINGS ==========

const float FRONT_LIMIT = 7.0;
const float SIDE_OPEN = 12.0;
const float SLOW_LIMIT = 18.0;

// PWM
const int FORWARD_SPEED = 115;
const int SLOW_SPEED = 80;
const int TURN_SPEED = 70;

// Motor acceleration settings
const int RAMP_STEP = 5;
const int RAMP_DELAY = 8;

// Approximate 90 degree rotation
const unsigned long TURN_90_MS = 500;

// Ultrasonic timeout
const unsigned long ECHO_TIMEOUT = 12000;

// ========== VARIABLES ==========

float frontDistance = -1;
float leftDistance = -1;
float rightDistance = -1;

int currentLeft = 0;
int currentRight = 0;

// ========== MOTOR FUNCTIONS ==========

void setMotor(int rpwm, int lpwm,
              int speed, bool reversed) {

  speed = constrain(speed, -255, 255);

  if (reversed) speed = -speed;

  if (speed > 0) {
    analogWrite(lpwm, 0);
    analogWrite(rpwm, speed);
  }
  else if (speed < 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  }
  else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}

void driveRaw(int left, int right) {

  setMotor(LEFT_RPWM, LEFT_LPWM,
           left, LEFT_REVERSED);

  setMotor(RIGHT_RPWM, RIGHT_LPWM,
           right, RIGHT_REVERSED);
}

// ========== SMOOTH MOVEMENT ==========

void smoothDrive(int targetLeft, int targetRight) {

  targetLeft = constrain(targetLeft, -255, 255);
  targetRight = constrain(targetRight, -255, 255);

  while (currentLeft != targetLeft ||
         currentRight != targetRight) {

    if (currentLeft < targetLeft)
      currentLeft = min(currentLeft + RAMP_STEP,
                        targetLeft);

    else if (currentLeft > targetLeft)
      currentLeft = max(currentLeft - RAMP_STEP,
                        targetLeft);

    if (currentRight < targetRight)
      currentRight = min(currentRight + RAMP_STEP,
                         targetRight);

    else if (currentRight > targetRight)
      currentRight = max(currentRight - RAMP_STEP,
                         targetRight);

    driveRaw(currentLeft, currentRight);

    delay(RAMP_DELAY);
  }
}

// Immediate stop
void stopMotors() {

  currentLeft = 0;
  currentRight = 0;

  driveRaw(0, 0);
}

void moveForward() {
  smoothDrive(FORWARD_SPEED, FORWARD_SPEED);
}

void moveSlow() {
  smoothDrive(SLOW_SPEED, SLOW_SPEED);
}

void turnLeft() {
  smoothDrive(-TURN_SPEED, TURN_SPEED);
}

void turnRight() {
  smoothDrive(TURN_SPEED, -TURN_SPEED);
}

// ========== SENSOR FUNCTIONS ==========

float readDistance(int trig, int echo) {

  digitalWrite(trig, LOW);
  delayMicroseconds(3);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long duration =
      pulseIn(echo, HIGH, ECHO_TIMEOUT);

  if (duration == 0) return -1;

  float distance = duration * 0.0343 / 2.0;

  if (distance < 2 || distance > 200)
    return -1;

  return distance;
}

void readAllSensors() {

  frontDistance =
    readDistance(FRONT_TRIG, FRONT_ECHO);

  delay(35);

  leftDistance =
    readDistance(LEFT_TRIG, LEFT_ECHO);

  delay(35);

  rightDistance =
    readDistance(RIGHT_TRIG, RIGHT_ECHO);

  delay(35);
}

void printReadings() {

  Serial.print("Front: ");
  Serial.print(frontDistance);

  Serial.print(" | Left: ");
  Serial.print(leftDistance);

  Serial.print(" | Right: ");
  Serial.println(rightDistance);
}

// ========== TURN FUNCTIONS ==========

void rotateLeft90() {

  Serial.println("TURN LEFT");

  stopMotors();
  delay(100);

  turnLeft();
  delay(TURN_90_MS);

  stopMotors();
  delay(150);
}

void rotateRight90() {

  Serial.println("TURN RIGHT");

  stopMotors();
  delay(100);

  turnRight();
  delay(TURN_90_MS);

  stopMotors();
  delay(150);
}

// ========== SETUP ==========

void setup() {

  Serial.begin(115200);

  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);

  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);

  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);

  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);

  // Disable motor drivers during initialization
  digitalWrite(LEFT_REN, LOW);
  digitalWrite(LEFT_LEN, LOW);
  digitalWrite(RIGHT_REN, LOW);
  digitalWrite(RIGHT_LEN, LOW);

  stopMotors();

  // Enable motors
  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);

  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

  Serial.println("MAZE ROBOT READY");
  delay(3000);
}

// ========== MAIN LOOP ==========

void loop() {

  readAllSensors();
  printReadings();

  // Invalid front reading
  if (frontDistance < 0) {

    stopMotors();

    Serial.println("INVALID FRONT SENSOR");
    delay(200);
    return;
  }

  // Front path clear
  if (frontDistance > FRONT_LIMIT) {

    if (frontDistance <= SLOW_LIMIT) {

      Serial.println("SLOW FORWARD");
      moveSlow();

    }
    else {

      Serial.println("FORWARD");
      moveForward();

    }

    return;
  }

  // Front obstacle
  Serial.println("FRONT OBSTACLE");

  stopMotors();
  delay(100);

  // Recheck side paths while stationary
  readAllSensors();

  if (frontDistance < 0) {
    stopMotors();
    return;
  }

  if (frontDistance > FRONT_LIMIT) {
    return;
  }

  bool leftClear =
      leftDistance > SIDE_OPEN;

  bool rightClear =
      rightDistance > SIDE_OPEN;

  // Both sides clear
  if (leftClear && rightClear) {

    if (leftDistance >= rightDistance) {

      rotateLeft90();

    }
    else {

      rotateRight90();

    }
  }

  // Only left clear
  else if (leftClear) {

    rotateLeft90();

  }

  // Only right clear
  else if (rightClear) {

    rotateRight90();

  }

  // All directions blocked or unknown
  else {

    stopMotors();

    Serial.println("ALL PATHS BLOCKED");

    delay(300);
  }
}