/*
  ARDUINO MEGA 2560: WALL CENTERING, ENCODER 90 TURNS, DEAD-END U-TURN
  Derived from the supplied working sketch. Encoder-only; no gyro.
  TURN TICKS ARE STARTING VALUES ONLY; measure actual angle and calibrate.
  U-turn requires available reverse travel. It cannot confirm rear clearance,
  so test in a clear area before running in a tight maze.
  If a safety/encoder error occurs, the sketch stops until reset.
*/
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

  No gyro or Wire library is used. Turns use wheel encoders.
  Reactive wall follower only: does not map/explore every maze cell.
  Reference code supplies wall steering and turn-choice ideas, not pin mappings.
  Do NOT copy its L298 motor connections or encoder count target (200/460).
  Encoder angle and reverse clearance require physical calibration.
  A missing ultrasonic echo is UNKNOWN, never proof of an opening.
  CAUTION: without rear obstacle sensing a reverse or U-turn cannot be
  guaranteed collision-free. Test with emergency power disconnect.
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

// Stop at a 4 cm front-sensor gap
const float FRONT_STOP = 4.0;

const float FRONT_SLOW = 18.0;

const float SIDE_WALL_MAX = 12.0; // Wall if measured <12 cm
const float SIDE_OPEN = 12.0;

const float MAX_DISTANCE = 200.0;

// ============================================
// MOTOR SPEEDS
// ============================================

const int FORWARD_PWM = 45; // higher base speed allows effective steering without wheel stall
const int SLOW_PWM = 35;

const int TURN_PWM = 40; // Increase if motors stall
const int TURN_90_PWM = 46; // Calibrate to avoid stalling
const int REVERSE_PWM = 40;

// ============================================
// MOTOR TRIM
// ============================================

const int LEFT_TRIM = 0;
const int RIGHT_TRIM = 0;

// ============================================
// WALL CENTERING - STRONGER CORRECTION
// ============================================

const float KP = 9.0;
const float KD = 1.8; // damp oscillations using change in side error
const float DEADBAND = 0.1;

const int MAX_CORRECTION = 22; // stronger correction with minimum wheel PWM

// ============================================
// ACCELERATION
// ============================================

const int RAMP_STEP = 8;
const unsigned long RAMP_INTERVAL = 8;

// ============================================
// ENCODER CALIBRATION
// ============================================

// Existing 90-degree targets retained; actual angle needs floor calibration.
// Equal/opposite encoder travel alone does NOT prove a physical 90 degrees.
const long LEFT_TURN_90_TICKS = 235; // Initial +9.3% correction; calibrate on floor
const long RIGHT_TURN_90_TICKS = 235; // Initial +9.3% correction; calibrate on floor

// A dead-end U-turn should be approximately 180 degrees, so the encoder
// target is roughly double the 90-degree value for each side.
const long LEFT_TURN_180_TICKS = 2 * LEFT_TURN_90_TICKS;
const long RIGHT_TURN_180_TICKS = 2 * RIGHT_TURN_90_TICKS;

// Initial reverse distance calibration
const long REVERSE_TICKS = 80; // about 3.4 cm with measured ~23.4 ticks/cm

// ============================================
// TIMING
// ============================================

const unsigned long ECHO_TIMEOUT = 12000UL;

const unsigned long TURN_TIMEOUT = 5500UL;
const unsigned long UTURN_TIMEOUT = 11000UL;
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
float previousWallError = 0;
float filteredWallError = 0;
unsigned long previousWallMs = 0;

int currentLeft = 0;
int currentRight = 0;

unsigned long lastRampTime = 0;

bool movementFault = false;
const float LEFT_COUNTS_PER_CM=23.50f, RIGHT_COUNTS_PER_CM=23.36f;
bool cornerApproach=false;
long approachStartL=0, approachStartR=0;
byte lastWallMode=0;
const long TURN_MAX_SKEW_TICKS=28;
const int TURN_MIN_PWM=38;
const float TURN_SYNC_KP=0.8f;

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
                   bool /*sideSensor*/) {

  digitalWrite(trig, LOW);
  delayMicroseconds(3);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duration =
    pulseIn(echo, HIGH, ECHO_TIMEOUT);

  if (duration == 0)
    return -1; // Unknown: retry while stopped, not a confirmed opening.

  float distance = duration * 0.0343 / 2.0;

  if (distance < 2.0)
    return -1;

  if (distance > MAX_DISTANCE)
    return -1; // Unknown: retry while stopped, not a confirmed opening.

  return distance;
}

// ============================================
// READ ALL ULTRASONIC SENSORS
// ============================================

void readAllSensors() {

  frontDistance =
    readDistance(FRONT_TRIG, FRONT_ECHO, false);

  // Stop immediately rather than waiting for both side readings.
  if (frontDistance < 0 || frontDistance <= FRONT_STOP) stopMotors();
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
  // Hold position on an invalid close-range measurement; do not steer blindly.
  bool L = leftWall(), R = rightWall();
  // A side opening can create a large wall-error step before the front stop.
  // In that approach zone hold wheel travel equal, then stop and pivot.
  bool approachingOpening = frontDistance <= FRONT_SLOW &&
                           (leftOpen() || rightOpen());
  if (approachingOpening) {
    long l,r; getTicks(l,r);
    if (!cornerApproach) {
      approachStartL=l; approachStartR=r; cornerApproach=true;
      filteredWallError=previousWallError=0; previousWallMs=0;
    }
    float dl=labs(l-approachStartL)/LEFT_COUNTS_PER_CM;
    float dr=labs(r-approachStartR)/RIGHT_COUNTS_PER_CM;
    int correction=(int)constrain(5.0f*(dl-dr),-8.0f,8.0f);
    driveStep(basePWM-correction+LEFT_TRIM,basePWM+correction+RIGHT_TRIM);
    return;
  }
  if (cornerApproach) {
    cornerApproach=false;
    filteredWallError=previousWallError=0; previousWallMs=0;
  }
  byte mode=(L?1:0)|(R?2:0);
  if (mode!=lastWallMode) {
    lastWallMode=mode;
    filteredWallError=previousWallError=0; previousWallMs=0;
  }
  if ((!L && !R) && (leftDistance < 0 || rightDistance < 0)) {
    stopMotors();
    Serial.println("SIDE MEASUREMENT UNKNOWN");
    return;
  }

  float error = 0;
  if (L && R) {
    error = (leftDistance - rightDistance) * 0.5f;
  } else if (L) {
    error = leftDistance - CENTER_SIDE;
  } else if (R) {
    error = CENTER_SIDE - rightDistance;
  } else {
    // No nearby walls. Correct only motor trim until a wall is visible.
    filteredWallError = previousWallError = 0;
    previousWallMs = millis();
  }

  if (fabs(error) < DEADBAND) error = 0;
  // Low pass filtering reduces HC-SR04 jitter.
  filteredWallError = 0.65f * filteredWallError + 0.35f * error;
  unsigned long now = millis();
  float derivative = 0;
  if (previousWallMs && now > previousWallMs) {
    float dt = (now - previousWallMs) * 0.001f;
    // cap derivative to avoid spikes on a wall opening
    derivative = constrain((filteredWallError - previousWallError) / dt,
                           -8.0f, 8.0f);
  }
  previousWallMs = now;
  previousWallError = filteredWallError;

  int correction = (int)(KP * filteredWallError + KD * derivative);
  // Keep both wheels powered while still allowing stronger steering.
  const int MIN_WHEEL_PWM = 24;
  int availableCorrection = min(MAX_CORRECTION, max(0, basePWM - MIN_WHEEL_PWM));
  correction = constrain(correction, -availableCorrection, availableCorrection);

  // Positive error: robot is closer to RIGHT wall, steer LEFT.
  int leftPWM = constrain(basePWM - correction + LEFT_TRIM, 0, 255);
  int rightPWM = constrain(basePWM + correction + RIGHT_TRIM, 0, 255);
  driveStep(leftPWM, rightPWM);
  Serial.print("Wall err: "); Serial.print(filteredWallError, 2);
  Serial.print(" correction: "); Serial.println(correction);
}

// ============================================
// RESET FORWARD DISTANCE TRACKING
// ============================================

void resetForwardTracking() {

  getTicks(forwardStartL, forwardStartR);

  forwardTracking = true;
  cornerApproach=false; lastWallMode=0;
  filteredWallError = previousWallError = 0;
  previousWallMs = 0;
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

// Zero PWM is the existing driver's stop command. Encoder quiet verifies
// coasting has ended; it is not an assertion that the driver actively brakes.
bool waitForWheelsToSettle() {
  stopMotors();
  long lastL,lastR; getTicks(lastL,lastR);
  unsigned long began=millis(),quietSince=began;
  while(millis()-began<1200UL) {
    long l,r; getTicks(l,r);
    if(l!=lastL || r!=lastR) { quietSince=millis(); lastL=l; lastR=r; }
    if(millis()-quietSince>=150UL) return true;
    delay(2);
  }
  stopMotors(); movementFault=true;
  Serial.println("STOP: wheels did not settle"); return false;
}

bool rotate90(bool turnLeft) {
  Serial.println(turnLeft?"STOP -> PIVOT LEFT 90":"STOP -> PIVOT RIGHT 90");
  if(!waitForWheelsToSettle()) return false;
  long startL,startR; getTicks(startL,startR);
  long lastL=0,lastR=0;
  unsigned long began=millis(),motionL=began,motionR=began;
  while(millis()-began<TURN_TIMEOUT) {
    long l,r; getTicks(l,r);
    long pl=labs(l-startL),pr=labs(r-startR);
    bool doneL=pl>=LEFT_TURN_90_TICKS,doneR=pr>=RIGHT_TURN_90_TICKS;
    if(doneL && doneR) {
      if(!waitForWheelsToSettle()) return false;
      getTicks(l,r); pl=labs(l-startL); pr=labs(r-startR);
      Serial.print("Settled 90 counts L/R: "); Serial.print(pl);
      Serial.print(" / "); Serial.println(pr);
      // Do not launch forward if coast has substantially exceeded a target.
      if(pl>LEFT_TURN_90_TICKS+18 || pr>RIGHT_TURN_90_TICKS+18) {
        movementFault=true; Serial.println("STOP: turn coast overshoot; calibrate"); return false;
      }
      resetForwardTracking();
      // Main loop obtains fresh front and side readings before driving.
      return true;
    }
    unsigned long now=millis();
    if(pl!=lastL) { lastL=pl; motionL=now; }
    if(pr!=lastR) { lastR=pr; motionR=now; }
    if((!doneL && now-motionL>1000UL) || (!doneR && now-motionR>1000UL)) {
      stopMotors(); movementFault=true;
      Serial.println("STOP: turn wheel stalled / encoder missing"); return false;
    }
    // Compare fractions, so separate left/right target calibration is allowed.
    float normalizedL=(float)pl/LEFT_TURN_90_TICKS;
    float normalizedR=(float)pr/RIGHT_TURN_90_TICKS;
    float skew=(normalizedL-normalizedR)*
               (LEFT_TURN_90_TICKS+RIGHT_TURN_90_TICKS)*0.5f;
    if(fabs(skew)>TURN_MAX_SKEW_TICKS) {
      stopMotors(); movementFault=true;
      Serial.println("STOP: turn wheels unbalanced; pivot would move"); return false;
    }
    float fraction=max(normalizedL,normalizedR);
    int base=TURN_90_PWM;
    if(fraction>0.70f)
      base=(int)(TURN_90_PWM-(TURN_90_PWM-TURN_MIN_PWM)*
                 constrain((fraction-0.70f)/0.30f,0.0f,1.0f));
    int lp=base,rp=base;
    // Slow only the wheel that is ahead; do not boost overall turning speed.
    int adjustment=(int)constrain(fabs(skew)*TURN_SYNC_KP,0.0f,12.0f);
    if(skew>0) lp=max(30,base-adjustment);
    else rp=max(30,base-adjustment);
    // Near completion, both wheels slow together. A small remaining mismatch
    // can finish independently; a large mismatch is stopped above.
    if(doneL) lp=0;
    if(doneR) rp=0;
    if(turnLeft) driveRaw(-lp,rp);
    else driveRaw(lp,-rp);
    delay(2);
  }
  stopMotors(); movementFault=true;
  Serial.println("TURN TIMEOUT - CHECK ENCODERS"); return false;
}

// ============================================
// REVERSE BEFORE U-TURN
// ============================================

bool reverseBeforeUTurn() {

  Serial.println("REVERSING BEFORE U-TURN");

  // Restrict reverse to measured corridor travel
  // since the last turn.
  long availableTicks = getForwardTravelTicks();

  // Allow a shorter, known reverse in a short segment; retain margin.
  // This is NOT a rear-obstacle detector. Test with supervision.
  const long marginTicks = 15;
  long targetTicks = min(REVERSE_TICKS, max(0L, availableTicks-marginTicks));
  if (targetTicks < 30) {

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
  unsigned long motionL = startTime, motionR = startTime;
  long lastL = 0, lastR = 0;

  Serial.println("ROTATING 180 DEGREES");

  // STEP 3: ROTATE IN PLACE
  while (millis() - startTime < UTURN_TIMEOUT) {

    long l, r;
    getTicks(l, r);

    long progressL = labs(l - startL);
    long progressR = labs(r - startR);

    if (progressL >= LEFT_TURN_180_TICKS &&
        progressR >= RIGHT_TURN_180_TICKS) {

      if (!waitForWheelsToSettle()) return false;
      getTicks(l, r);
      progressL = labs(l - startL);
      progressR = labs(r - startR);
      if (progressL > LEFT_TURN_180_TICKS + 18 ||
          progressR > RIGHT_TURN_180_TICKS + 18) {
        movementFault = true;
        Serial.println("STOP: U-turn coast overshoot; calibrate");
        return false;
      }

      resetForwardTracking();

      Serial.println("180 U-TURN COMPLETE");
      return true;
    }

    unsigned long now = millis();
    if (progressL != lastL) { lastL = progressL; motionL = now; }
    if (progressR != lastR) { lastR = progressR; motionR = now; }
    if ((progressL < LEFT_TURN_180_TICKS && now - motionL > 1000UL) ||
        (progressR < RIGHT_TURN_180_TICKS && now - motionR > 1000UL)) {
      stopMotors();
      movementFault = true;
      Serial.println("STOP: U-turn wheel stalled / encoder missing");
      return false;
    }

    float normalizedL = (float)progressL / LEFT_TURN_180_TICKS;
    float normalizedR = (float)progressR / RIGHT_TURN_180_TICKS;
    float skew = (normalizedL - normalizedR) *
                 (LEFT_TURN_180_TICKS + RIGHT_TURN_180_TICKS) * 0.5f;
    if (fabs(skew) > TURN_MAX_SKEW_TICKS) {
      stopMotors();
      movementFault = true;
      Serial.println("STOP: U-turn wheels unbalanced");
      return false;
    }

    int leftPWM = TURN_PWM;
    int rightPWM = TURN_PWM;
    int adjustment = (int)constrain(fabs(skew) * TURN_SYNC_KP, 0.0f, 12.0f);
    if (skew > 0) leftPWM = max(25, TURN_PWM - adjustment);
    else rightPWM = max(25, TURN_PWM - adjustment);

    if (progressL >= LEFT_TURN_180_TICKS) leftPWM = 0;

    if (progressR >= RIGHT_TURN_180_TICKS) rightPWM = 0;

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

// 0 = unknown/boundary band; 1 = measured wall; 2 = measured opening.
byte classifySide(float distance) {
  if (distance >= 2.0 && distance < SIDE_OPEN) return 1;
  if (distance >= SIDE_OPEN && distance <= MAX_DISTANCE) return 2;
  return 0;
}

bool confirmOpenings(bool &leftClear, bool &rightClear) {
  leftClear = rightClear = false;
  byte wallL=0, openL=0, wallR=0, openR=0;
  // Require at least 3 consistent measurements per side. Timeouts are
  // UNKNOWN, never falsely interpreted as a wall or opening.
  for (byte sample=0; sample<5; ++sample) {
    readAllSensors();
    // A fluctuating front echo must not provoke a turn while moving.
    if (frontDistance < 0) return false;
    if (frontDistance > FRONT_STOP + 1.5f) return false;
    byte l = classifySide(leftDistance);
    byte r = classifySide(rightDistance);
    if (l==1) ++wallL; else if (l==2) ++openL;
    if (r==1) ++wallR; else if (r==2) ++openR;
  }
  if (max(wallL,openL)<3 || max(wallR,openR)<3) {
    Serial.println("SIDE UNKNOWN: HOLD, RECHECK");
    return false;
  }
  leftClear  = openL >= 3;
  rightClear = openR >= 3;
  if (leftClear && wallL>=3) return false;
  if (rightClear && wallR>=3) return false;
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
  Serial.println("STRONGER WALL CORRECTION");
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