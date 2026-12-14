#include <Arduino.h>

/*
  LINE TEST - 8 CHANNEL ANALOG IR LINE FOLLOWER (user's logic, 2026-12-13)

  Arduino Mega 2560, 8-channel analog IR array, black line on white bridge.
  Same logic as test/line_following.cpp; only the thresholds are new.
  The previous line test (copy of full_run.cpp) is in backups/line_test_fullcopy_20261213.cpp.

  IR (as mounted on this robot, see full_run.cpp "A0 is on the right"):
  A0 A1 A2 A3 A4 A5 A6 A7
  RIGHT -------------------- LEFT

  Black gives values ABOVE the sensor's threshold.
*/

// ============================================================
// IR SENSOR ARRAY
// ============================================================

const uint8_t LINE_SENSOR_COUNT = 8;

const uint8_t LINE_SENSOR_PINS[LINE_SENSOR_COUNT] = {A0, A1, A2, A3, A4, A5, A6, A7};

/*
   Per-sensor thresholds (battery only, IR_LINE_WHITE / IR_LINE_BLACK in full_run.cpp):
   bridge white {686,638,682,706,725,664,717,839}
   line black   {983,975,977,980,971,956,979,1000}
   threshold = midpoint.

   value > threshold = BLACK
   value < threshold = WHITE
*/
const int LINE_THRESHOLD[LINE_SENSOR_COUNT] = {835, 807, 830, 843, 848, 810, 848, 920};

/*
   Sensor positions
   A0    A1    A2    A3   A4    A5    A6    A7
 -3500 -2500 -1500 -500  +500 +1500 +2500 +3500
*/
const int16_t LINE_POSITIONS[LINE_SENSOR_COUNT] = {-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};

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

const bool LEFT_REVERSED  = false;
const bool RIGHT_REVERSED = true;

// ============================================================
// LINE FOLLOWING SETTINGS
// ============================================================

const int BASE_SPEED = 75;      // start slowly
const int MAX_SPEED = 90;       // maximum forward PWM during correction
const int MIN_SPEED = 25;       // minimum moving PWM (no motor buzz)

const float KP = 0.018;         // error range about -3500 ... +3500
const float KD = 0.035;         // small derivative against zig-zag

const int SEARCH_SPEED = 40;    // in-place turn while recovering: keep LOW

// ---------------- FAIL-SAFE RECOVERY (line lost) ----------------
// 1. ramp down to a stop, 2. reverse slowly until any sensor sees black (max REVERSE_MAX_CM),
// 3. turn in place toward the line until it is near the centre, 4. carry on.
// The turn is limited (PIVOT_MAX_CM of wheel travel): the robot STOPS instead of spinning round
// and following the old line back the way it came.
const uint8_t LOST_CONFIRM = 3;          // lost samples in a row before recovering (tape joints / gaps)
const int REVERSE_SPEED = 40;
const float REVERSE_MAX_CM = 6.0;        // a few cm only
const float PIVOT_MAX_CM = 15.0;         // right-wheel travel limit for the turn (about 110 deg; tune on the robot)
const int CENTRED_ERROR = 1000;          // line counts as centred when |error| < 1000 (between A2 and A5)
const int RAMP_STEP = 3;                 // PWM change per 6 ms while recovering (no sudden brake: IR array)

// Right encoder (the left one is dead): distance while reversing / turning.
const uint8_t RIGHT_ENC_A = 19;
const float RIGHT_TICKS_PER_CM = 23.36;

// ============================================================
// VARIABLES
// ============================================================

int lastError = 0;
unsigned long lastPrintTime = 0;

int curL = 0, curR = 0;                  // last wheel commands (for the ramps)
uint8_t lostCount = 0;
bool failStop = false;                   // recovery failed: stay stopped until RESET

volatile uint32_t rightTicks = 0;
void onRightTick() { ++rightTicks; }
float rightCmSince(uint32_t t0)
{
  noInterrupts(); uint32_t t = rightTicks; interrupts();
  return (t - t0) / RIGHT_TICKS_PER_CM;
}
uint32_t ticksNow() { noInterrupts(); uint32_t t = rightTicks; interrupts(); return t; }

// ============================================================
// MOTORS
// ============================================================

void setMotor(int rpwm, int lpwm, int speed, bool reversed)
{
  speed = constrain(speed, -255, 255);
  if (reversed) speed = -speed;

  if (speed > 0)      { analogWrite(lpwm, 0); analogWrite(rpwm, speed); }
  else if (speed < 0) { analogWrite(rpwm, 0); analogWrite(lpwm, -speed); }
  else                { analogWrite(rpwm, 0); analogWrite(lpwm, 0); }
}

void driveMotors(int leftSpeed, int rightSpeed)
{
  curL = leftSpeed; curR = rightSpeed;
  setMotor(LEFT_RPWM, LEFT_LPWM, leftSpeed, LEFT_REVERSED);
  setMotor(RIGHT_RPWM, RIGHT_LPWM, rightSpeed, RIGHT_REVERSED);
}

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
    int value = analogRead(LINE_SENSOR_PINS[i]);

    // A higher value means a darker surface (the black line).
    int signal = max(0, value - LINE_THRESHOLD[i]);

    if (signal > 0)
    {
      positionTotal += static_cast<long>(signal) * LINE_POSITIONS[i];
      signalTotal += signal;
    }
  }

  // No sensor sees black
  if (signalTotal == 0) return false;

  // Weighted average position of the black sensors
  error = positionTotal / signalTotal;
  return true;
}

// ============================================================
// FAIL-SAFE RECOVERY
// ============================================================

// One ramp step (RAMP_STEP per wheel) toward the target, then wait one loop.
void stepToward(int l, int r)
{
  driveMotors(curL + constrain(l - curL, -RAMP_STEP, RAMP_STEP),
              curR + constrain(r - curR, -RAMP_STEP, RAMP_STEP));
  delay(6);
}
void rampTo(int l, int r)
{
  while (curL != l || curR != r) stepToward(l, r);
}

// Returns true when the line is back near the centre; false = give up (robot stopped).
bool recoverLine()
{
  int dir = (lastError < 0) ? +1 : -1;    // +1 = line on the A0 side = turn RIGHT
  int e = 0;
  Serial.println(dir > 0 ? "LINE LOST: recovery (line was on the right)" : "LINE LOST: recovery (line was on the left)");

  // 1. Smooth stop
  rampTo(0, 0);

  // 2. Slow reverse until any sensor sees black, at most REVERSE_MAX_CM
  bool seen = false;
  uint32_t t0 = ticksNow();
  unsigned long ms0 = millis();
  while (rightCmSince(t0) < REVERSE_MAX_CM && millis() - ms0 < 2000)
  {
    stepToward(-REVERSE_SPEED, -REVERSE_SPEED);
    if (readLine(e)) { seen = true; break; }
  }
  rampTo(0, 0);
  if (seen)
  {
    Serial.print("  reverse: line seen after cm="); Serial.println(rightCmSince(t0), 1);
    if (abs(e) < CENTRED_ERROR) { lastError = e; return true; }   // already centred
    dir = (e < 0) ? +1 : -1;                                    // turn toward where it is now
  }
  else
  {
    Serial.println("  reverse: no line, turning");
  }

  // 3. Turn in place toward the line until it is near the centre (limited)
  t0 = ticksNow();
  uint8_t centred = 0;
  while (rightCmSince(t0) < PIVOT_MAX_CM)
  {
    stepToward(dir * SEARCH_SPEED, -dir * SEARCH_SPEED);
    if (readLine(e) && abs(e) < CENTRED_ERROR) { if (++centred >= 2) break; }
    else centred = 0;
  }
  rampTo(0, 0);
  if (centred < 2)
  {
    Serial.println("  turn limit reached: FAIL-SAFE STOP (press RESET)");
    return false;
  }
  Serial.print("  line found, turned cm="); Serial.println(rightCmSince(t0), 1);
  lastError = e;
  return true;
}

// ============================================================
// FOLLOW LINE
// ============================================================

void followLine()
{
  if (failStop) { stopMotors(); return; }

  int error = 0;
  bool lineFound = readLine(error);

  // LINE LOST (e.g. the L corner): fail-safe recovery (reverse a few cm, then turn toward the line).
  // On this robot A0 is on the RIGHT (negative error = line on the right, as the PD below steers).
  if (!lineFound)
  {
    if (++lostCount < LOST_CONFIRM) return;        // short gap: keep the last command
    lostCount = 0;
    if (!recoverLine()) { failStop = true; stopMotors(); }
    return;
  }
  lostCount = 0;

  // PD CONTROL
  int derivative = error - lastError;
  float correction = -((KP * error) + (KD * derivative));
  lastError = error;

  int leftSpeed  = BASE_SPEED + correction;
  int rightSpeed = BASE_SPEED - correction;

  // Never reverse a wheel during normal following: slow it instead.
  leftSpeed  = constrain(leftSpeed, 0, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, 0, MAX_SPEED);

  // Too small to move: use the minimum practical PWM.
  if (leftSpeed > 0 && leftSpeed < MIN_SPEED)   leftSpeed = MIN_SPEED;
  if (rightSpeed > 0 && rightSpeed < MIN_SPEED) rightSpeed = MIN_SPEED;

  driveMotors(leftSpeed, rightSpeed);
}

// ============================================================
// SERIAL MONITOR
// ============================================================

void printSensorStatus()
{
  if (millis() - lastPrintTime < 200) return;
  lastPrintTime = millis();

  Serial.print("IR: ");
  for (uint8_t i = 0; i < LINE_SENSOR_COUNT; i++)
  {
    int value = analogRead(LINE_SENSOR_PINS[i]);
    Serial.print(value);
    Serial.print(value > LINE_THRESHOLD[i] ? "(B)" : "(W)");
    if (i < LINE_SENSOR_COUNT - 1) Serial.print("  ");
  }
  Serial.println();
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(500000);   // same speed as the other envs / logger

  for (uint8_t i = 0; i < LINE_SENSOR_COUNT; i++) pinMode(LINE_SENSOR_PINS[i], INPUT);

  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightTick, CHANGE);

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);
  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);

  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);
  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);

  stopMotors();   // stop before enabling the drivers

  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);
  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);

  delay(1000);

  Serial.println();
  Serial.println("==============================");
  Serial.println("LINE TEST: 8 SENSOR LINE FOLLOWER READY");
  Serial.println("BLACK LINE / WHITE BACKGROUND");
  Serial.println("==============================");
  Serial.println();
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
  followLine();
  printSensorStatus();
  delay(5);
}
