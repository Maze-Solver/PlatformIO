#include <Arduino.h>

/*
   MAZE ROBOT - 8 CHANNEL ANALOG IR LINE FOLLOWER
   WITH SHARP / 90 DEGREE CORNER HANDLING

   Arduino Mega 2560
   8-channel analog IR array
   Black line on white background

   Sensor order:

   LEFT                                RIGHT
   A0   A1   A2   A3   A4   A5   A6   A7

   -3500                            +3500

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


// Adjust this according to your calibration
const int LINE_THRESHOLD = 800;


// Physical sensor positions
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
// BTS7960 MOTOR DRIVER PINS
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
// MOTOR DIRECTION
// ============================================================

const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = true;


// ============================================================
// NORMAL LINE FOLLOWING SPEEDS
// ============================================================

const int BASE_SPEED = 35;

const int CURVE_SPEED = 43;

const int MAX_SPEED = 90;

const int MIN_SPEED = 25;


// ============================================================
// PD CONTROL
// ============================================================

const float KP = 0.018;
const float KD = 0.035;


// ============================================================
// SHARP / 90 DEGREE TURN SETTINGS
// ============================================================

// Line position at which sharp-turn mode starts
const int SHARP_TRIGGER_ERROR = 2100;


// Robot must recover closer to centre before
// returning to normal PD control
const int SHARP_EXIT_ERROR = 1000;


// Outer wheel speed
const int SHARP_OUTER_SPEED = 55;


// Inner wheel reverse speed
const int SHARP_INNER_REVERSE = 25;


// Minimum sharp-turn time
const unsigned long SHARP_MIN_TIME = 70;


// Maximum allowed sharp-turn time
const unsigned long SHARP_MAX_TIME = 1300;


// ============================================================
// LOST LINE RECOVERY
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
// CONTROL VARIABLES
// ============================================================

int lastError = 0;

/*
   -1 = line was last detected on LEFT
    1 = line was last detected on RIGHT
*/
int lastDirection = 0;

unsigned long lastPrintTime = 0;


// ============================================================
// MOTOR CONTROL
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

  if (speed > 0)
  {
    analogWrite(lpwm, 0);
    analogWrite(rpwm, speed);
  }
  else if (speed < 0)
  {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  }
  else
  {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}


// ============================================================
// DRIVE BOTH MOTORS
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
// STOP
// ============================================================

void stopMotors()
{
  driveMotors(0, 0);
}


// ============================================================
// READ THE 8 IR SENSORS
// ============================================================

bool readLine(int &error)
{
  long positionTotal = 0;
  long signalTotal = 0;

  for (uint8_t i = 0; i < LINE_SENSOR_COUNT; i++)
  {
    sensorValue[i] = analogRead(LINE_SENSOR_PINS[i]);

    // BLACK gives value above threshold
    sensorBlack[i] =
      sensorValue[i] > LINE_THRESHOLD;

    /*
       Strength of black detection.

       The further above threshold,
       the stronger that sensor contributes.
    */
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


  // Weighted line position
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


  bool strongLeft =
    error < -SHARP_TRIGGER_ERROR;


  bool cornerPattern =
    sensorBlack[0] &&
    sensorBlack[1] &&
    !oppositeEdge;


  return
    leftEdge &&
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


  return
    rightEdge &&
    (strongRight || cornerPattern);
}


// ============================================================
// CHECK WHETHER LINE HAS RETURNED TO CENTRE
// ============================================================

bool lineCentered(int error)
{
  // At least one center sensor should detect black
  bool centerDetected =
    sensorBlack[3] ||
    sensorBlack[4];


  // Extreme sensors should leave the horizontal line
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
// START SHARP LEFT
// ============================================================

void startSharpLeft()
{
  turnMode = SHARP_LEFT;

  sharpTurnStart = millis();

  lastDirection = -1;
}


// ============================================================
// START SHARP RIGHT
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
  // Has the robot found the new direction?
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
     Remember which side the line was
     located before it disappeared.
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
  // No previous direction known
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
// MAIN LINE FOLLOWING FUNCTION
// ============================================================

void followLine()
{
  int error = 0;

  bool lineFound =
    readLine(error);


  // ==========================================================
  // CURRENTLY DOING SHARP TURN
  // ==========================================================

  if (turnMode != NORMAL_MODE)
  {
    performSharpTurn(
      lineFound,
      error
    );


    // Still turning
    if (turnMode != NORMAL_MODE)
    {
      return;
    }


    // Sharp turn finished but line disappeared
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
  // DETECT SHARP LEFT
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
  // DETECT SHARP RIGHT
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
  // SAVE LAST KNOWN DIRECTION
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
  // SPEED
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


  float correction =
    -((KP * error) +
      (KD * derivative));


  lastError = error;


  // ==========================================================
  // MOTOR SPEED
  // ==========================================================

  int leftSpeed =
    currentBaseSpeed + correction;

  int rightSpeed =
    currentBaseSpeed - correction;


  // Normal line following is forward only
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
  // MINIMUM MOTOR PWM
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
  // BTS7960 PWM pins
  // ----------------------------------------------------------

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);

  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);


  // ----------------------------------------------------------
  // BTS7960 ENABLE pins
  // ----------------------------------------------------------

  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);

  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);


  // Enable motor drivers
  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);

  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);


  stopMotors();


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

void loop()
{
  followLine();

  printSensorStatus();

  delay(5);
}