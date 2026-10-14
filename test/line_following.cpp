#include <Arduino.h>
#include <util/atomic.h>
#include <math.h>

<<<<<<< HEAD
/*
   MAZE ROBOT - 8 CHANNEL ANALOG IR LINE FOLLOWER
   WITH SHARP / 90 DEGREE CORNER HANDLING

   Arduino Mega 2560
   8-channel analog IR array
   Black line on white background

   Sensor order:

   LEFT                                RIGHT
   A0   A1   A2   A3   A4   A5   A6   A7

   -3500                         +3500

   BLACK = value > LINE_THRESHOLD
*/

// ============================================================
// IR SENSOR ARRAY
// ============================================================

const uint8_t LINE_SENSOR_COUNT = 8;

const uint8_t LINE_SENSOR_PINS[LINE_SENSOR_COUNT] =
{
  A0, A1, A2, A3, A4, A5, A6, A7
};

const int LINE_THRESHOLD = 800;

const int16_t LINE_POSITIONS[LINE_SENSOR_COUNT] =
{
  -3500,
  -2500,
  -1500,
  -500,
   500,
   1500,
   2500,
   3500
};


// ============================================================
// MOTOR DRIVER PINS
// ============================================================

const int LEFT_RPWM = 2;
const int LEFT_LPWM = 3;

const int LEFT_REN = 22;
const int LEFT_LEN = 23;

const int RIGHT_RPWM = 4;
const int RIGHT_LPWM = 5;

const int RIGHT_REN = 24;
const int RIGHT_LEN = 25;


// ============================================================
// MOTOR DIRECTIONS
// ============================================================

const bool LEFT_REVERSED  = false;
const bool RIGHT_REVERSED = true;


// ============================================================
// NORMAL LINE FOLLOWING SETTINGS
// ============================================================

const int BASE_SPEED = 35;

const int CURVE_SPEED = 43;

const int MAX_SPEED = 90;

const int MIN_SPEED = 25;

=======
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
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299

// ============================================================
// PD SETTINGS
// ============================================================

const float KP = 0.018;
const float KD = 0.035;

<<<<<<< HEAD

// ============================================================
// SHARP TURN SETTINGS
// ============================================================

/*
   When error becomes this large,
   the line is near the edge of the sensor array.
*/

const int SHARP_TRIGGER_ERROR = 2100;


/*
   Robot must find the line close to the centre
   before leaving sharp-turn mode.
*/

const int SHARP_EXIT_ERROR = 1000;


/*
   Outer wheel forward speed during sharp turn.
*/

const int SHARP_OUTER_SPEED = 55;


/*
   Inner wheel reverse speed.

   This allows the robot to rotate much more sharply.

   Increase to 30-35 if it still cannot take a 90 degree corner.
   Reduce to 15-20 if turning is too aggressive.
*/

const int SHARP_INNER_REVERSE = 25;


/*
   Do not exit sharp-turn mode immediately.
*/

const unsigned long SHARP_MIN_TIME = 70;


/*
   Safety timeout.
*/

const unsigned long SHARP_MAX_TIME = 1300;


// ============================================================
// LOST LINE SEARCH
// ============================================================

const int SEARCH_OUTER_SPEED = 42;

const int SEARCH_INNER_REVERSE = 18;


// ============================================================
// SENSOR STORAGE
// ============================================================

int sensorValue[LINE_SENSOR_COUNT];

bool sensorBlack[LINE_SENSOR_COUNT];


// ============================================================
// TURN STATE
// ============================================================

enum TurnMode
{
  NORMAL_MODE,
  SHARP_LEFT,
  SHARP_RIGHT
};

TurnMode turnMode = NORMAL_MODE;

unsigned long sharpTurnStart = 0;


// ============================================================
// VARIABLES
// ============================================================

int lastError = 0;

/*
   -1 = last direction was LEFT
    1 = last direction was RIGHT
*/

int lastDirection = 0;

unsigned long lastPrintTime = 0;


// ============================================================
// MOTOR FUNCTION
// ============================================================

void setMotor(
  int rpwm,
  int lpwm,
  int speed,
  bool reversed)
{
  speed = constrain(speed, -255, 255);

  if (reversed)
  {
    speed = -speed;
  }
=======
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
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299

  if (speed > 0)
  {
    analogWrite(lpwm, 0);
    analogWrite(rpwm, speed);
<<<<<<< HEAD
  }
  else if (speed < 0)
  {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  }
  else
  {
=======
  } else if (speed < 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  } else {
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}

<<<<<<< HEAD

// ============================================================
// DRIVE MOTORS
// ============================================================

void driveMotors(int leftSpeed, int rightSpeed)
{
  setMotor(
    LEFT_RPWM,
    LEFT_LPWM,
    leftSpeed,
    LEFT_REVERSED
  );

  setMotor(
    RIGHT_RPWM,
    RIGHT_LPWM,
    rightSpeed,
    RIGHT_REVERSED
  );
}


// ============================================================
// STOP MOTORS
// ============================================================

void stopMotors()
{
  driveMotors(0, 0);
}


// ============================================================
// READ LINE
// ============================================================

bool readLine(int &error)
{
  long positionTotal = 0;
  long signalTotal = 0;

  for (uint8_t i = 0; i < LINE_SENSOR_COUNT; i++)
  {
    sensorValue[i] = analogRead(LINE_SENSOR_PINS[i]);

    sensorBlack[i] =
      sensorValue[i] > LINE_THRESHOLD;

    int signal =
      max(0, sensorValue[i] - LINE_THRESHOLD);

    if (signal > 0)
    {
      positionTotal +=
        (long)signal * LINE_POSITIONS[i];

      signalTotal += signal;
    }
  }


  // No black line detected
  if (signalTotal == 0)
  {
    return false;
  }


  error =
    positionTotal / signalTotal;

  return true;
}


// ============================================================
// DETECT SHARP LEFT
// ============================================================

bool detectSharpLeft(int error)
{
  bool leftEdge =
    sensorBlack[0] ||
    sensorBlack[1];

  bool oppositeEdge =
    sensorBlack[6] ||
    sensorBlack[7];


  /*
     Two ways of detecting the corner:

     1. Calculated line position is extremely left

     OR

     2. A0/A1 both see black while the opposite
        edge does not see black.
  */

  bool strongLeft =
    error < -SHARP_TRIGGER_ERROR;

  bool cornerPattern =
    sensorBlack[0] &&
    sensorBlack[1] &&
    !oppositeEdge;


  return leftEdge &&
         (strongLeft || cornerPattern);
}


// ============================================================
// DETECT SHARP RIGHT
// ============================================================

bool detectSharpRight(int error)
{
  bool rightEdge =
    sensorBlack[6] ||
    sensorBlack[7];

  bool oppositeEdge =
    sensorBlack[0] ||
    sensorBlack[1];


  bool strongRight =
    error > SHARP_TRIGGER_ERROR;

  bool cornerPattern =
    sensorBlack[6] &&
    sensorBlack[7] &&
    !oppositeEdge;


  return rightEdge &&
         (strongRight || cornerPattern);
}


// ============================================================
// CHECK WHETHER LINE IS CENTRED AGAIN
// ============================================================

bool lineCentered(int error)
{
  /*
     At least one of the two centre sensors
     must see black.
  */

  bool centerDetected =
    sensorBlack[3] ||
    sensorBlack[4];


  /*
     A0 and A7 should no longer be on the line.

     This is important at a 90 degree corner.
     Otherwise the robot could exit the corner
     while it is still crossing the horizontal part
     of the corner.
  */

  bool extremeSensorsClear =
    !sensorBlack[0] &&
    !sensorBlack[7];


  bool errorSmall =
    abs(error) < SHARP_EXIT_ERROR;


  return
    centerDetected &&
    extremeSensorsClear &&
    errorSmall;
}


// ============================================================
// START SHARP LEFT TURN
// ============================================================

void startSharpLeft()
{
  turnMode = SHARP_LEFT;

  sharpTurnStart = millis();

  lastDirection = -1;
}


// ============================================================
// START SHARP RIGHT TURN
// ============================================================

void startSharpRight()
{
  turnMode = SHARP_RIGHT;

  sharpTurnStart = millis();

  lastDirection = 1;
}


// ============================================================
// PERFORM SHARP TURN
// ============================================================

void performSharpTurn(
  bool lineFound,
  int error)
{
  unsigned long turnTime =
    millis() - sharpTurnStart;


  // ----------------------------------------------------------
  // Check whether new line direction has been acquired
  // ----------------------------------------------------------

  if (turnTime >= SHARP_MIN_TIME)
  {
    if (lineFound && lineCentered(error))
    {
      turnMode = NORMAL_MODE;

      lastError = error;

      return;
    }
  }


  // ----------------------------------------------------------
  // Safety timeout
  // ----------------------------------------------------------

  if (turnTime > SHARP_MAX_TIME)
  {
    turnMode = NORMAL_MODE;

    return;
  }


  // ----------------------------------------------------------
  // SHARP LEFT
  // ----------------------------------------------------------

  if (turnMode == SHARP_LEFT)
  {
    /*
       Motor mapping is compensated for the physical
       right-wheel reversal.
    */

    driveMotors(
       SHARP_OUTER_SPEED,
      -SHARP_INNER_REVERSE
    );

    return;
  }


  // ----------------------------------------------------------
  // SHARP RIGHT
  // ----------------------------------------------------------

  if (turnMode == SHARP_RIGHT)
  {
    /*
       Motor mapping is compensated for the physical
       right-wheel reversal.
    */

    driveMotors(
      -SHARP_INNER_REVERSE,
       SHARP_OUTER_SPEED
    );

    return;
  }
}


// ============================================================
// SEARCH FOR LOST LINE
// ============================================================

void searchForLine()
{
  /*
     Use last known line position.
  */

  if (lastError < -300)
  {
    lastDirection = -1;
  }
  else if (lastError > 300)
  {
    lastDirection = 1;
  }


  // ----------------------------------------------------------
  // Search LEFT
  // ----------------------------------------------------------

  if (lastDirection < 0)
  {
    driveMotors(
      -SEARCH_INNER_REVERSE,
       SEARCH_OUTER_SPEED
    );
  }


  // ----------------------------------------------------------
  // Search RIGHT
  // ----------------------------------------------------------

  else if (lastDirection > 0)
  {
    driveMotors(
       SEARCH_OUTER_SPEED,
      -SEARCH_INNER_REVERSE
    );
  }


  // ----------------------------------------------------------
  // No direction known
  // ----------------------------------------------------------

  else
  {
    driveMotors(
      30,
      30
    );
  }
}


// ============================================================
// FOLLOW LINE
// ============================================================

void followLine()
{
  int error = 0;

  bool lineFound =
    readLine(error);


  // ==========================================================
  // ALREADY IN A SHARP TURN
  // ==========================================================

  if (turnMode != NORMAL_MODE)
  {
    performSharpTurn(
      lineFound,
      error
    );

    /*
       If still turning, stop here.
    */

    if (turnMode != NORMAL_MODE)
    {
      return;
    }


    /*
       If line has just been reacquired,
       continue below with normal PD.
    */

    if (!lineFound)
    {
      searchForLine();
      return;
    }
  }


  // ==========================================================
  // LINE LOST
  // ==========================================================

  if (!lineFound)
  {
    searchForLine();

    return;
  }


  // ==========================================================
  // DETECT SHARP LEFT CORNER
  // ==========================================================

  if (detectSharpLeft(error))
  {
    lastError = error;

    startSharpLeft();

    performSharpTurn(
      true,
      error
    );

    return;
  }


  // ==========================================================
  // DETECT SHARP RIGHT CORNER
  // ==========================================================

  if (detectSharpRight(error))
  {
    lastError = error;

    startSharpRight();

    performSharpTurn(
      true,
      error
    );

    return;
  }


  // ==========================================================
  // SAVE LAST DIRECTION
  // ==========================================================

  if (error < -300)
  {
    lastDirection = -1;
  }
  else if (error > 300)
  {
    lastDirection = 1;
  }


  // ==========================================================
  // SLOW DOWN BEFORE BIG CURVES
  // ==========================================================

  int currentBaseSpeed = BASE_SPEED;

  if (abs(error) > 1500)
  {
    currentBaseSpeed = CURVE_SPEED;
  }


  // ==========================================================
  // PD CONTROL
  // ==========================================================

  int derivative =
    error - lastError;


  /*
     IMPORTANT:

     Positive error = line on RIGHT.

     To turn right:
       LEFT wheel must become faster
       RIGHT wheel must become slower.

     Therefore correction is POSITIVE here.
  */

  float correction =
    -((KP * error) +
      (KD * derivative));


  lastError = error;


  // ==========================================================
  // MOTOR SPEEDS
  // ==========================================================

  int leftSpeed =
    currentBaseSpeed + correction;

  int rightSpeed =
    currentBaseSpeed - correction;


  /*
     Normal line following remains forward-only.

     Reverse is only used for:
       - sharp corners
       - lost-line recovery
  */

  leftSpeed =
    constrain(
      leftSpeed,
      0,
      MAX_SPEED
    );

  rightSpeed =
    constrain(
      rightSpeed,
      0,
      MAX_SPEED
    );


  // ==========================================================
  // MINIMUM PRACTICAL MOTOR PWM
  // ==========================================================

  if (leftSpeed > 0 &&
      leftSpeed < MIN_SPEED)
  {
    leftSpeed = MIN_SPEED;
  }


  if (rightSpeed > 0 &&
      rightSpeed < MIN_SPEED)
  {
    rightSpeed = MIN_SPEED;
  }


  // ==========================================================
  // DRIVE
  // ==========================================================

  driveMotors(
    leftSpeed,
    rightSpeed
  );
}


// ============================================================
// SERIAL MONITOR
// ============================================================

void printSensorStatus()
{
  if (millis() - lastPrintTime < 150)
  {
    return;
  }

  lastPrintTime = millis();


  Serial.print("IR: ");


  for (uint8_t i = 0;
       i < LINE_SENSOR_COUNT;
       i++)
  {
    Serial.print(sensorValue[i]);

    Serial.print("(");

    if (sensorBlack[i])
    {
      Serial.print("B");
    }
    else
    {
      Serial.print("W");
    }

    Serial.print(")");

    if (i < LINE_SENSOR_COUNT - 1)
    {
      Serial.print(" ");
    }
  }


  Serial.print("   Mode=");

  if (turnMode == NORMAL_MODE)
  {
    Serial.print("NORMAL");
  }
  else if (turnMode == SHARP_LEFT)
  {
    Serial.print("SHARP_LEFT");
  }
  else
  {
    Serial.print("SHARP_RIGHT");
  }


  Serial.print("   Error=");
  Serial.println(lastError);
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);


  // ----------------------------------------------------------
  // IR sensors
  // ----------------------------------------------------------

  for (uint8_t i = 0;
       i < LINE_SENSOR_COUNT;
       i++)
  {
    pinMode(
      LINE_SENSOR_PINS[i],
      INPUT
    );
  }


  // ----------------------------------------------------------
  // Motor PWM pins
  // ----------------------------------------------------------
=======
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
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);
  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);


  // ----------------------------------------------------------
  // BTS7960 enable pins
  // ----------------------------------------------------------

  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);
  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);

<<<<<<< HEAD

  stopMotors();

=======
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
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299

  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);
  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

<<<<<<< HEAD

  delay(1000);


  Serial.println();
  Serial.println("===============================");
  Serial.println("8 SENSOR LINE FOLLOWER");
  Serial.println("SHARP CORNER MODE ENABLED");
  Serial.println("===============================");
  Serial.println();
}


// ============================================================
// LOOP
// ============================================================
=======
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
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299

void loop()
{
  followLine();

<<<<<<< HEAD
  printSensorStatus();

  delay(5);
=======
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
>>>>>>> d2b6787783843bda7923b2b7cf3b24bbd6ab3299
}