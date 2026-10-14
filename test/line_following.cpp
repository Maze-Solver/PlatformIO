#include <Arduino.h>

/*
  MAZE ROBOT - 8 CHANNEL ANALOG IR LINE FOLLOWER

  Arduino Mega 2560
  8-channel analog IR array
  Black line on white background
  Sensor height: approximately 6 mm

  IR:
  A0 A1 A2 A3 A4 A5 A6 A7
  LEFT -------------------- RIGHT

  Motor drivers:
  2 x BTS7960

  IMPORTANT:
  Black should give values ABOVE the corresponding threshold.
*/

// ============================================================
// IR SENSOR ARRAY
// ============================================================

const uint8_t LINE_SENSOR_COUNT = 8;

const uint8_t LINE_SENSOR_PINS[LINE_SENSOR_COUNT] =
{
  A0, A1, A2, A3, A4, A5, A6, A7
};

/*
   Common threshold for all sensors.

   Measured white readings: approximately 365-856
   Measured black readings: approximately 948-1005

   value > threshold = BLACK
   value < threshold = WHITE
*/
const int LINE_THRESHOLD = 800;

/*
   Sensor positions

   LEFT                           RIGHT

   A0    A1    A2    A3   A4    A5    A6    A7

 -3500 -2500 -1500 -500  +500 +1500 +2500 +3500
*/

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
// LINE FOLLOWING SETTINGS
// ============================================================

/*
   Start slowly.

   25 was probably too low for the motors to overcome friction.
*/

const int BASE_SPEED = 55;

/*
   Maximum forward PWM during correction
*/
const int MAX_SPEED = 90;

/*
   Minimum moving PWM.

   Prevent very tiny PWM values that may only make the motor buzz.
*/
const int MIN_SPEED = 25;


/*
   Proportional gain

   Error range approximately:
   -3500 ... +3500

   Example:
   error = 1000

   correction =
   0.018 * 1000
   = 18
*/
const float KP = 0.018;


/*
   Small derivative control helps reduce zig-zagging.
*/
const float KD = 0.035;


/*
   Speed when line is completely lost.
   Keep this LOW.
*/
const int SEARCH_SPEED = 40;


// ============================================================
// VARIABLES
// ============================================================

int lastError = 0;

unsigned long lastPrintTime = 0;


// ============================================================
// MOTOR FUNCTION
// ============================================================

void setMotor(int rpwm,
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
// DRIVE ROBOT
// ============================================================

void driveMotors(int leftSpeed,
                 int rightSpeed)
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
// READ LINE
// ============================================================

bool readLine(int &error)
{
  long positionTotal = 0;
  long signalTotal = 0;


  for (uint8_t i = 0;
       i < LINE_SENSOR_COUNT;
       i++)
  {
    int value =
      analogRead(LINE_SENSOR_PINS[i]);


    // A higher value means stronger reflection from the black line.
    int signal = max(0, value - LINE_THRESHOLD);

    if (signal > 0)
    {
      positionTotal +=
        static_cast<long>(signal) * LINE_POSITIONS[i];
      signalTotal += signal;
    }
  }


  // ----------------------------------------
  // No sensor sees black
  // ----------------------------------------

  if (signalTotal == 0)
  {
    return false;
  }


  // ----------------------------------------
  // Average position of all black sensors
  // ----------------------------------------

  error =
    positionTotal / signalTotal;


  return true;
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
  // LINE LOST
  // ==========================================================

  if (!lineFound)
  {
    /*
       Turn toward the direction where
       the line was last detected.
    */

    if (lastError < 0)
    {
      // Line was on LEFT

      driveMotors(
        0,
        SEARCH_SPEED
      );
    }

    else
    {
      // Line was on RIGHT

      driveMotors(
        SEARCH_SPEED,
        0
      );
    }

    return;
  }


  // ==========================================================
  // PD CONTROL
  // ==========================================================

  int derivative =
    error - lastError;


  float correction =
    -((KP * error)
      + (KD * derivative));


  lastError = error;


  // ==========================================================
  // CALCULATE MOTOR SPEED
  // ==========================================================

  int leftSpeed =
    BASE_SPEED + correction;

  int rightSpeed =
    BASE_SPEED - correction;


  /*
     IMPORTANT:

     During normal line following,
     don't reverse the wheels.

     A very large error should slow one wheel,
     not suddenly drive it backwards.
  */

  leftSpeed =
    constrain(leftSpeed,
              0,
              MAX_SPEED);

  rightSpeed =
    constrain(rightSpeed,
              0,
              MAX_SPEED);


  /*
     If motor should move but calculated PWM
     is too small, use minimum practical PWM.
  */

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
  if (millis() - lastPrintTime < 200)
  {
    return;
  }

  lastPrintTime = millis();


  Serial.print("IR: ");


  for (uint8_t i = 0;
       i < LINE_SENSOR_COUNT;
       i++)
  {
    int value =
      analogRead(LINE_SENSOR_PINS[i]);

    Serial.print(value);

    Serial.print("(");

    if (value > LINE_THRESHOLD)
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
      Serial.print("  ");
    }
  }


  Serial.println();
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);


  // ----------------------------------------------------------
  // IR pins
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

  pinMode(
    LEFT_RPWM,
    OUTPUT
  );

  pinMode(
    LEFT_LPWM,
    OUTPUT
  );

  pinMode(
    RIGHT_RPWM,
    OUTPUT
  );

  pinMode(
    RIGHT_LPWM,
    OUTPUT
  );


  // ----------------------------------------------------------
  // BTS7960 enable pins
  // ----------------------------------------------------------

  pinMode(
    LEFT_REN,
    OUTPUT
  );

  pinMode(
    LEFT_LEN,
    OUTPUT
  );

  pinMode(
    RIGHT_REN,
    OUTPUT
  );

  pinMode(
    RIGHT_LEN,
    OUTPUT
  );


  // ----------------------------------------------------------
  // Stop before enabling drivers
  // ----------------------------------------------------------

  stopMotors();


  // ----------------------------------------------------------
  // Enable BTS7960
  // ----------------------------------------------------------

  digitalWrite(
    LEFT_REN,
    HIGH
  );

  digitalWrite(
    LEFT_LEN,
    HIGH
  );

  digitalWrite(
    RIGHT_REN,
    HIGH
  );

  digitalWrite(
    RIGHT_LEN,
    HIGH
  );


  delay(1000);


  Serial.println();
  Serial.println(
    "=============================="
  );

  Serial.println(
    "8 SENSOR LINE FOLLOWER READY"
  );

  Serial.println(
    "BLACK LINE / WHITE BACKGROUND"
  );

  Serial.println(
    "Sensor height = approximately 6 mm"
  );

  Serial.println(
    "=============================="
  );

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