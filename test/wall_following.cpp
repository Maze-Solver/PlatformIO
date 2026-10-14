#include <Arduino.h>
#include <util/atomic.h>
#include <math.h>

/*
  MAZE ROBOT - WALL FOLLOWING + DEAD END U-TURN

  Arduino Mega 2560
  3 x HC-SR04 ultrasonic sensors
  2 x BTS7960 motor drivers
  2 x DC motors with encoders

  BEHAVIOR:
  - Front clear       -> Move forward with wall correction
  - Front blocked     -> Check left and right
  - Left open         -> Turn left 90 degrees
  - Right open        -> Turn right 90 degrees
  - Both sides open   -> Choose wider side
  - All paths blocked -> Reverse, U-turn 180 degrees

  Original wall-centering logic preserved.
*/

// ============================================
// ULTRASONIC SENSOR PINS
// ============================================

const byte FRONT_TRIG = 30, FRONT_ECHO = 31;
const byte LEFT_TRIG  = 32, LEFT_ECHO  = 33;
const byte RIGHT_TRIG = 34, RIGHT_ECHO = 35;

// ============================================
// BTS7960 MOTOR DRIVER PINS
// ============================================

const byte LEFT_RPWM = 2, LEFT_LPWM = 3;
const byte RIGHT_RPWM = 4, RIGHT_LPWM = 5;

const byte LEFT_REN = 22, LEFT_LEN = 23;
const byte RIGHT_REN = 24, RIGHT_LEN = 25;

// ============================================
// ENCODER PINS
// ============================================

const byte LEFT_ENC_A = 18, LEFT_ENC_B = 10;
const byte RIGHT_ENC_A = 19, RIGHT_ENC_B = 11;

// ============================================
// MOTOR DIRECTIONS
// ============================================

const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = true;

// ============================================
// ROBOT GEOMETRY
// ============================================

const float CORRIDOR_WIDTH = 25.0;
const float CHASSIS_WIDTH = 18.0;
const float CENTER_SIDE = 6.75;
const float FRONT_TO_AXLE = 14.5;

// ============================================
// ULTRASONIC THRESHOLDS
// ============================================

// Preserve original stopping threshold
const float FRONT_STOP = 3;

const float FRONT_SLOW = 18.0;

const float SIDE_WALL_MAX = 11.0;
const float SIDE_OPEN = 12.0;

const float MAX_DISTANCE = 200.0;

// ============================================
// MOTOR SPEEDS
// ============================================

const int FORWARD_PWM = 35;
const int SLOW_PWM = 30;

const int TURN_PWM = 40;
const int REVERSE_PWM = 40;

// ============================================
// MOTOR TRIM
// ============================================

const int LEFT_TRIM = 0;
const int RIGHT_TRIM = 0;

// ============================================
// WALL CENTERING - ORIGINAL SETTINGS
// ============================================

const float KP = 8.0;
const float DEADBAND = 0.1;

const int MAX_CORRECTION = 20;

// ============================================
// ACCELERATION
// ============================================

const int RAMP_STEP = 8;
const unsigned long RAMP_INTERVAL = 8;

// ============================================
// ENCODER CALIBRATION
// ============================================

// Original 90-degree turning values
const long LEFT_TURN_90_TICKS = 215;
const long RIGHT_TURN_90_TICKS = 215;

// Initial 180-degree calibration
// Adjust experimentally for accurate 180-degree rotation
const long LEFT_TURN_180_TICKS = 470;
const long RIGHT_TURN_180_TICKS = 470;

// Initial reverse distance calibration
const long REVERSE_TICKS = 80;

// ============================================
// TIMING
// ============================================

const unsigned long ECHO_TIMEOUT = 12000UL;

const unsigned long TURN_TIMEOUT = 4000UL;
const unsigned long UTURN_TIMEOUT = 7000UL;
const unsigned long REVERSE_TIMEOUT = 3000UL;

const int SENSOR_GAP_MS = 30;

// ============================================
// VARIABLES
// ============================================

volatile long leftTicks = 0;
volatile long rightTicks = 0;

float frontDistance = -1;
float leftDistance = -1;
float rightDistance = -1;

int currentLeft = 0;
int currentRight = 0;

unsigned long lastRampTime = 0;

bool movementFault = false;

// Used to limit reverse travel to previously
// traversed distance after a turn.
long forwardStartL = 0;
long forwardStartR = 0;
bool forwardTracking = false;

// ============================================
// ENCODER INTERRUPTS
// ============================================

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

// ============================================
// READ ENCODERS
// ============================================

void getTicks(long &left, long &right) {

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    left = leftTicks;
    right = rightTicks;
  }
}

// ============================================
// MOTOR CONTROL
// ============================================

void setMotor(byte rpwm, byte lpwm,
              int speed, bool reversed) {

  speed = constrain(speed, -255, 255);

  if (reversed)
    speed = -speed;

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

  setMotor(
    LEFT_RPWM, LEFT_LPWM,
    left, LEFT_REVERSED
  );

  setMotor(
    RIGHT_RPWM, RIGHT_LPWM,
    right, RIGHT_REVERSED
  );
}

void stopMotors() {

  currentLeft = 0;
  currentRight = 0;

  driveRaw(0, 0);
}

// ============================================
// ACCELERATION
// ============================================

int rampOne(int current, int target) {

  if (current < target)
    return min(current + RAMP_STEP, target);

  if (current > target)
    return max(current - RAMP_STEP, target);

  return current;
}

void driveStep(int targetLeft, int targetRight) {

  unsigned long now = millis();

  if (now - lastRampTime < RAMP_INTERVAL)
    return;

  lastRampTime = now;

  targetLeft = constrain(targetLeft, 0, 255);
  targetRight = constrain(targetRight, 0, 255);

  currentLeft = rampOne(currentLeft, targetLeft);
  currentRight = rampOne(currentRight, targetRight);

  driveRaw(currentLeft, currentRight);
}

// ============================================
// ULTRASONIC MEASUREMENT
// ============================================

float readDistance(byte trig, byte echo,
                   bool sideSensor) {

  digitalWrite(trig, LOW);
  delayMicroseconds(3);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duration =
    pulseIn(echo, HIGH, ECHO_TIMEOUT);

  if (duration == 0)
    return sideSensor ? MAX_DISTANCE : -1;

  float distance = duration * 0.0343 / 2.0;

  if (distance < 2.0)
    return -1;

  if (distance > MAX_DISTANCE)
    return sideSensor ? MAX_DISTANCE : -1;

  return distance;
}

// ============================================
// READ ALL ULTRASONIC SENSORS
// ============================================

void readAllSensors() {

  frontDistance =
    readDistance(FRONT_TRIG, FRONT_ECHO, false);

  delay(SENSOR_GAP_MS);

  leftDistance =
    readDistance(LEFT_TRIG, LEFT_ECHO, true);

  delay(SENSOR_GAP_MS);

  rightDistance =
    readDistance(RIGHT_TRIG, RIGHT_ECHO, true);

  delay(SENSOR_GAP_MS);
}

// ============================================
// PRINT SENSOR READINGS
// ============================================

void printReadings() {

  Serial.print("Front: ");
  Serial.print(frontDistance, 1);

  Serial.print(" | Left: ");
  Serial.print(leftDistance, 1);

  Serial.print(" | Right: ");
  Serial.println(rightDistance, 1);
}

// ============================================
// WALL DETECTION
// ============================================

bool leftWall() {

  return leftDistance >= 2.0 &&
         leftDistance < SIDE_WALL_MAX;
}

bool rightWall() {

  return rightDistance >= 2.0 &&
         rightDistance < SIDE_WALL_MAX;
}

bool leftOpen() {

  return leftDistance >= SIDE_OPEN;
}

bool rightOpen() {

  return rightDistance >= SIDE_OPEN;
}

// ============================================
// WALL CENTERING
// ORIGINAL CODE - UNCHANGED
// ============================================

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

// ============================================
// RESET FORWARD DISTANCE TRACKING
// ============================================

void resetForwardTracking() {

  getTicks(forwardStartL, forwardStartR);

  forwardTracking = true;
}

long getForwardTravelTicks() {

  if (!forwardTracking)
    return 0;

  long l, r;
  getTicks(l, r);

  long leftTravel = labs(l - forwardStartL);
  long rightTravel = labs(r - forwardStartR);

  return min(leftTravel, rightTravel);
}

// ============================================
// ENCODER CONTROLLED 90 DEGREE TURN
// ORIGINAL TURNING LOGIC
// ============================================

bool rotate90(bool turnLeft) {

  Serial.println(
    turnLeft ? "TURN LEFT" : "TURN RIGHT"
  );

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

      resetForwardTracking();
      return true;
    }

    int leftPWM =
      progressL >= LEFT_TURN_90_TICKS
      ? 0 : TURN_PWM;

    int rightPWM =
      progressR >= RIGHT_TURN_90_TICKS
      ? 0 : TURN_PWM;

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

// ============================================
// REVERSE BEFORE U-TURN
// ============================================

bool reverseBeforeUTurn() {

  Serial.println("REVERSING BEFORE U-TURN");

  // Restrict reverse to measured corridor travel
  // since the last turn.
  long availableTicks = getForwardTravelTicks();

  long targetTicks = min(REVERSE_TICKS, availableTicks);

  // A very short measured path is not enough to
  // guarantee clearance. Do not reverse blindly.
  if (targetTicks < 10) {

    Serial.println("INSUFFICIENT KNOWN REVERSE PATH");
    movementFault = true;
    stopMotors();

    return false;
  }

  Serial.print("Reverse target ticks: ");
  Serial.println(targetTicks);

  stopMotors();
  delay(150);

  long startL, startR;
  getTicks(startL, startR);

  unsigned long startTime = millis();

  while (millis() - startTime < REVERSE_TIMEOUT) {

    long l, r;
    getTicks(l, r);

    long progressL = labs(l - startL);
    long progressR = labs(r - startR);

    if (progressL >= targetTicks &&
        progressR >= targetTicks) {

      stopMotors();
      delay(200);

      Serial.println("REVERSE COMPLETE");

      return true;
    }

    int leftPWM =
      progressL >= targetTicks
      ? 0 : REVERSE_PWM;

    int rightPWM =
      progressR >= targetTicks
      ? 0 : REVERSE_PWM;

    driveRaw(-leftPWM, -rightPWM);

    delay(5);
  }

  stopMotors();
  movementFault = true;

  Serial.println("REVERSE TIMEOUT - CHECK ENCODERS");

  return false;
}

// ============================================
// 180 DEGREE U-TURN
// REVERSE FIRST, THEN ROTATE
// ============================================

bool uTurn() {

  Serial.println("==========================");
  Serial.println("DEAD END DETECTED");
  Serial.println("REVERSE + 180 U-TURN");
  Serial.println("==========================");

  stopMotors();
  delay(200);

  // STEP 1: REVERSE
  if (!reverseBeforeUTurn()) {

    Serial.println("U-TURN ABORTED");
    return false;
  }

  stopMotors();
  delay(200);

  // STEP 2: RECORD STARTING ENCODER TICKS
  long startL, startR;
  getTicks(startL, startR);

  unsigned long startTime = millis();

  Serial.println("ROTATING 180 DEGREES");

  // STEP 3: ROTATE IN PLACE
  while (millis() - startTime < UTURN_TIMEOUT) {

    long l, r;
    getTicks(l, r);

    long progressL = labs(l - startL);
    long progressR = labs(r - startR);

    if (progressL >= LEFT_TURN_180_TICKS &&
        progressR >= RIGHT_TURN_180_TICKS) {

      stopMotors();
      delay(250);

      resetForwardTracking();

      Serial.println("180 U-TURN COMPLETE");
      return true;
    }

    int leftPWM =
      progressL >= LEFT_TURN_180_TICKS
      ? 0 : TURN_PWM;

    int rightPWM =
      progressR >= RIGHT_TURN_180_TICKS
      ? 0 : TURN_PWM;

    // Left wheel backward, right wheel forward
    driveRaw(-leftPWM, rightPWM);

    delay(5);
  }

  stopMotors();
  movementFault = true;

  Serial.println("U-TURN TIMEOUT - CHECK ENCODERS");

  return false;
}

// ============================================
// CONFIRM SIDE OPENINGS
// ============================================

bool confirmOpenings(bool &leftClear,
                     bool &rightClear) {

  readAllSensors();

  if (frontDistance < 0 ||
      frontDistance > FRONT_STOP)
    return false;

  bool firstLeft = leftOpen();
  bool firstRight = rightOpen();

  delay(60);

  readAllSensors();

  if (frontDistance < 0 ||
      frontDistance > FRONT_STOP)
    return false;

  leftClear = firstLeft && leftOpen();
  rightClear = firstRight && rightOpen();

  return true;
}

// ============================================
// SETUP
// ============================================

void setup() {

  Serial.begin(115200);

  // Ultrasonic sensor pins
  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  // Motor PWM pins
  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);

  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);

  // Motor enable pins
  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);

  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);

  // Disable drivers initially
  digitalWrite(LEFT_REN, LOW);
  digitalWrite(LEFT_LEN, LOW);

  digitalWrite(RIGHT_REN, LOW);
  digitalWrite(RIGHT_LEN, LOW);

  stopMotors();

  // Encoder pins
  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);

  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);

  // Encoder interrupts
  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENC_A),
    leftEncoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENC_A),
    rightEncoderISR,
    CHANGE
  );

  // Enable motor drivers
  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);

  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

  resetForwardTracking();

  Serial.println("==========================");
  Serial.println("MAZE ROBOT READY");
  Serial.println("ORIGINAL WALL CORRECTION");
  Serial.println("ENCODER CONTROLLED TURNS");
  Serial.println("REVERSE + 180 U-TURN");
  Serial.println("==========================");

  delay(3000);
}

// ============================================
// MAIN LOOP
// ============================================

void loop() {

  // Stop if movement fault occurs
  if (movementFault) {

    stopMotors();
    delay(100);

    return;
  }

  // Read ultrasonic sensors
  readAllSensors();

  printReadings();

  // ========================================
  // FRONT SENSOR FAILURE
  // ========================================

  if (frontDistance < 0) {

    stopMotors();

    Serial.println("FRONT SENSOR ERROR");

    delay(150);
    return;
  }

  // ========================================
  // FRONT CLEAR - MOVE FORWARD
  // ========================================

  if (frontDistance > FRONT_STOP) {

    if (frontDistance <= FRONT_SLOW) {

      Serial.println("SLOW FORWARD");

      moveCentered(SLOW_PWM);

    }
    else {

      Serial.println("FORWARD");

      moveCentered(FORWARD_PWM);
    }

    return;
  }

  // ========================================
  // FRONT BLOCKED
  // ========================================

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

  // ========================================
  // BOTH SIDES OPEN
  // ========================================

  if (leftClear && rightClear) {

    if (leftDistance >= rightDistance)
      rotate90(true);
    else
      rotate90(false);
  }

  // ========================================
  // ONLY LEFT OPEN
  // ========================================

  else if (leftClear) {

    rotate90(true);
  }

  // ========================================
  // ONLY RIGHT OPEN
  // ========================================

  else if (rightClear) {

    rotate90(false);
  }

  // ========================================
  // DEAD END - REVERSE + U-TURN
  // ========================================

  else {

    stopMotors();

    Serial.println("DEAD END - REVERSE + U-TURN");

    delay(200);

    if (uTurn()) {

      Serial.println("U-TURN SUCCESSFUL");
      Serial.println("CONTINUING MAZE FOLLOWING");

    }
    else {

      stopMotors();

      Serial.println("U-TURN FAILED");
    }

    delay(200);
  }
}