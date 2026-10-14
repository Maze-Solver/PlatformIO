#include <Arduino.h>
#include <util/atomic.h>
#include <math.h>

// Ultrasonic sensor pins
const byte FRONT_TRIG = 30, FRONT_ECHO = 31;
const byte LEFT_TRIG = 32, LEFT_ECHO = 33;
const byte RIGHT_TRIG = 34, RIGHT_ECHO = 35;

// BTS7960 pins
const byte LEFT_RPWM = 2, LEFT_LPWM = 3;
const byte RIGHT_RPWM = 4, RIGHT_LPWM = 5;
const byte LEFT_REN = 22, LEFT_LEN = 23;
const byte RIGHT_REN = 24, RIGHT_LEN = 25;

// Encoder pins
const byte LEFT_ENC_A = 18, LEFT_ENC_B = 10;
const byte RIGHT_ENC_A = 19, RIGHT_ENC_B = 11;

// Motor directions
const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = true;

// Robot geometry
const float CORRIDOR_WIDTH = 25.0;
const float CHASSIS_WIDTH = 18.0;
const float CENTER_SIDE = 6.75;
const float FRONT_TO_AXLE = 14.5;

// Ultrasonic thresholds
const float FRONT_STOP = 3.5;
const float FRONT_SLOW = 18.0;
const float SIDE_WALL_MAX = 11.0;
const float SIDE_OPEN = 12.0;
const float MAX_DISTANCE = 200.0;

// Lower motor speeds
const int FORWARD_PWM = 35;
const int SLOW_PWM = 40;
const int TURN_PWM = 40;

// Motor trim
const int LEFT_TRIM = -5;
const int RIGHT_TRIM = 5;

// Wall centering
const float KP = 5.0;
const float DEADBAND = 0.3;
const int MAX_CORRECTION = 12;

// Acceleration
const int RAMP_STEP = 8;
const unsigned long RAMP_INTERVAL = 8;

// Encoder calibration
// Replace with experimentally measured values.
const long LEFT_TURN_90_TICKS = 215;
const long RIGHT_TURN_90_TICKS = 215;

// Timing
const unsigned long ECHO_TIMEOUT = 12000UL;
const unsigned long TURN_TIMEOUT = 4000UL;
const int SENSOR_GAP_MS = 30;

// Variables
volatile long leftTicks = 0;
volatile long rightTicks = 0;

float frontDistance = -1;
float leftDistance = -1;
float rightDistance = -1;

int currentLeft = 0;
int currentRight = 0;

unsigned long lastRampTime = 0;
bool movementFault = false;

// Encoder interrupts
void leftEncoderISR() {
  bool a = digitalRead(LEFT_ENC_A);
  bool b = digitalRead(LEFT_ENC_B);
  leftTicks += (a == b) ? 1 : -1;
}

void rightEncoderISR() {
  bool a = digitalRead(RIGHT_ENC_A);
  bool b = digitalRead(RIGHT_ENC_B);
  rightTicks += (a == b) ? 1 : -1;
}

void getTicks(long &left, long &right) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    left = leftTicks;
    right = rightTicks;
  }
}

// Motor control
void setMotor(byte rpwm, byte lpwm, int speed, bool reversed) {
  speed = constrain(speed, -255, 255);
  if (reversed) speed = -speed;

  if (speed > 0) {
    analogWrite(lpwm, 0);
    analogWrite(rpwm, speed);
  } else if (speed < 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  } else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}

void driveRaw(int left, int right) {
  setMotor(LEFT_RPWM, LEFT_LPWM, left, LEFT_REVERSED);
  setMotor(RIGHT_RPWM, RIGHT_LPWM, right, RIGHT_REVERSED);
}

void stopMotors() {
  currentLeft = 0;
  currentRight = 0;
  driveRaw(0, 0);
}

int rampOne(int current, int target) {
  if (current < target)
    return min(current + RAMP_STEP, target);
  if (current > target)
    return max(current - RAMP_STEP, target);
  return current;
}

void driveStep(int targetLeft, int targetRight) {
  unsigned long now = millis();
  if (now - lastRampTime < RAMP_INTERVAL) return;
  lastRampTime = now;

  targetLeft = constrain(targetLeft, 0, 255);
  targetRight = constrain(targetRight, 0, 255);

  currentLeft = rampOne(currentLeft, targetLeft);
  currentRight = rampOne(currentRight, targetRight);

  driveRaw(currentLeft, currentRight);
}

// Ultrasonic measurement
float readDistance(byte trig, byte echo, bool sideSensor) {
  digitalWrite(trig, LOW);
  delayMicroseconds(3);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(echo, HIGH, ECHO_TIMEOUT);

  if (duration == 0)
    return sideSensor ? MAX_DISTANCE : -1;

  float distance = duration * 0.0343 / 2.0;

  if (distance < 2.0) return -1;
  if (distance > MAX_DISTANCE)
    return sideSensor ? MAX_DISTANCE : -1;

  return distance;
}

void readAllSensors() {
  frontDistance = readDistance(FRONT_TRIG, FRONT_ECHO, false);
  delay(SENSOR_GAP_MS);

  leftDistance = readDistance(LEFT_TRIG, LEFT_ECHO, true);
  delay(SENSOR_GAP_MS);

  rightDistance = readDistance(RIGHT_TRIG, RIGHT_ECHO, true);
  delay(SENSOR_GAP_MS);
}

void printReadings() {
  Serial.print("Front: ");
  Serial.print(frontDistance, 1);
  Serial.print(" | Left: ");
  Serial.print(leftDistance, 1);
  Serial.print(" | Right: ");
  Serial.println(rightDistance, 1);
}

// Wall detection
bool leftWall() {
  return leftDistance >= 2.0 && leftDistance < SIDE_WALL_MAX;
}

bool rightWall() {
  return rightDistance >= 2.0 && rightDistance < SIDE_WALL_MAX;
}

bool leftOpen() {
  return leftDistance >= SIDE_OPEN;
}

bool rightOpen() {
  return rightDistance >= SIDE_OPEN;
}

// Wall centering
void moveCentered(int basePWM) {
  float error = 0;

  if (leftWall() && rightWall())
    error = (leftDistance - rightDistance) / 2.0;
  else if (leftWall())
    error = leftDistance - CENTER_SIDE;
  else if (rightWall())
    error = CENTER_SIDE - rightDistance;

  if (fabs(error) < DEADBAND) error = 0;

  int correction = constrain((int)(KP * error),
                             -MAX_CORRECTION, MAX_CORRECTION);

  int leftPWM = constrain(basePWM - correction + LEFT_TRIM, 0, 255);
  int rightPWM = constrain(basePWM + correction + RIGHT_TRIM, 0, 255);

  driveStep(leftPWM, rightPWM);

  Serial.print("Correction: ");
  Serial.println(correction);
}

// Encoder-controlled 90-degree turn
bool rotate90(bool turnLeft) {
  Serial.println(turnLeft ? "TURN LEFT" : "TURN RIGHT");

  stopMotors();
  delay(150);

  long startL, startR;
  getTicks(startL, startR);

  unsigned long startTime = millis();

  while (millis() - startTime < TURN_TIMEOUT) {
    long l, r;
    getTicks(l, r);

    long progressL = labs(l - startL);
    long progressR = labs(r - startR);

    if (progressL >= LEFT_TURN_90_TICKS &&
        progressR >= RIGHT_TURN_90_TICKS) {
      stopMotors();
      delay(200);
      return true;
    }

    int leftPWM = progressL >= LEFT_TURN_90_TICKS ? 0 : TURN_PWM;
    int rightPWM = progressR >= RIGHT_TURN_90_TICKS ? 0 : TURN_PWM;

    if (turnLeft)
      driveRaw(-leftPWM, rightPWM);
    else
      driveRaw(leftPWM, -rightPWM);

    delay(5);
  }

  stopMotors();
  movementFault = true;
  Serial.println("TURN TIMEOUT - CHECK ENCODERS");
  return false;
}

// Confirm side paths
bool confirmOpenings(bool &leftClear, bool &rightClear) {
  readAllSensors();

  if (frontDistance < 0 || frontDistance > FRONT_STOP)
    return false;

  bool firstLeft = leftOpen();
  bool firstRight = rightOpen();

  delay(60);
  readAllSensors();

  if (frontDistance < 0 || frontDistance > FRONT_STOP)
    return false;

  leftClear = firstLeft && leftOpen();
  rightClear = firstRight && rightOpen();

  return true;
}

// Setup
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

  digitalWrite(LEFT_REN, LOW);
  digitalWrite(LEFT_LEN, LOW);
  digitalWrite(RIGHT_REN, LOW);
  digitalWrite(RIGHT_LEN, LOW);

  stopMotors();

  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),
                  leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A),
                  rightEncoderISR, CHANGE);

  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);
  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

  Serial.println("MAZE ROBOT READY");
  Serial.println("ULTRASONIC DECISION + ENCODER TURNING");
  Serial.println("LOW SPEED MODE");
  delay(3000);
}

// Main loop
void loop() {
  if (movementFault) {
    stopMotors();
    delay(100);
    return;
  }

  readAllSensors();
  printReadings();

  // Front sensor failure
  if (frontDistance < 0) {
    stopMotors();
    Serial.println("FRONT SENSOR ERROR");
    delay(150);
    return;
  }

  // Front clear - continue straight
  if (frontDistance > FRONT_STOP) {
    if (frontDistance <= FRONT_SLOW) {
      Serial.println("SLOW FORWARD");
      moveCentered(SLOW_PWM);
    } else {
      Serial.println("FORWARD");
      moveCentered(FORWARD_PWM);
    }
    return;
  }

  // Front obstacle - now check turning options
  stopMotors();
  Serial.println("FRONT OBSTACLE");
  delay(150);

  bool leftClear = false;
  bool rightClear = false;

  if (!confirmOpenings(leftClear, rightClear)) {
    stopMotors();
    Serial.println("RECHECK FAILED");
    return;
  }

  Serial.print("Left Open: ");
  Serial.print(leftClear ? "YES" : "NO");
  Serial.print(" | Right Open: ");
  Serial.println(rightClear ? "YES" : "NO");

  if (leftClear && rightClear) {
    if (leftDistance >= rightDistance)
      rotate90(true);
    else
      rotate90(false);
  } else if (leftClear) {
    rotate90(true);
  } else if (rightClear) {
    rotate90(false);
  } else {
    stopMotors();
    Serial.println("DEAD END - STOP");
    delay(300);
  }
}