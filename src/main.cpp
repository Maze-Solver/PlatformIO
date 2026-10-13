#include <Arduino.h>
#include <Wire.h>

/*
 ============================================================
    4x4 UNKNOWN-ENDPOINT MAZE SOLVER + BLACK LINE FOLLOWER
 ============================================================

    MCU       : Arduino Mega 2560
    Motors    : 2 DC encoder motors
    Drivers   : 2 BTS7960
    Maze      : 4 x 4
    Sensors   : 3 x HC-SR04
                5-channel IR array
                MPU6050 gyro

    Navigation:
      1. DFS exploration of unknown maze
      2. Encoders determine cell travel
      3. Gyro controls heading and 90-degree turns
      4. Ultrasonics map walls
      5. IR array detects black-line transition
      6. Robot changes to line-following mode

 ============================================================
*/


// ============================================================
//                    USER CALIBRATION
// ============================================================

// Distance between the CENTER of two adjacent cells.
const float CELL_TRAVEL_MM = 250.0;

// Wheel size.
const float WHEEL_DIAMETER_MM = 65.0;

// IMPORTANT:
// Determine this experimentally.
// Rotate wheel exactly ONE full revolution and count LEFT/RIGHT
// encoder ticks using the interrupt method used in this sketch.
const float ENCODER_TICKS_PER_WHEEL_REV = 600.0;


// Ultrasonic maze parameters
const float WALL_THRESHOLD_CM = 15.0;
const float EXIT_OPEN_CM       = 25.0;

// Emergency stop if unexpected object appears while moving.
const float EMERGENCY_FRONT_CM = 4.0;


// Motor PWM
const int MAZE_MIN_PWM    = 75;
const int MAZE_CRUISE_PWM = 125;

const int TURN_FAST_PWM   = 105;
const int TURN_SLOW_PWM   = 75;

const int LINE_BASE_PWM   = 115;


// ============================================================
//       MOTOR / ENCODER DIRECTION CALIBRATION
// ============================================================

/*
 Logical positive motor command MUST mean:
        robot moves FORWARD.

 Because your motors are installed opposite each other,
 one usually needs to be reversed.

 If robot rotates instead of moving forward:

 Change:
 RIGHT_MOTOR_SIGN = -1

 to:
 RIGHT_MOTOR_SIGN = +1

 or vice versa.
*/

const int LEFT_MOTOR_SIGN  = +1;
const int RIGHT_MOTOR_SIGN = -1;


/*
 Encoder count should increase when robot moves forward.

 Change these signs if required after encoder test.
*/

const int LEFT_ENCODER_SIGN  = +1;
const int RIGHT_ENCODER_SIGN = -1;


// ============================================================
//                    GYRO CONFIGURATION
// ============================================================

/*
 We define:

     Clockwise/right rotation = POSITIVE yaw
     Counter-clockwise/left   = NEGATIVE yaw

 MPU6050 physical mounting orientation may reverse this.

 TEST:
 Turn robot manually to the RIGHT.

 yawDeg should INCREASE.

 If it decreases:
 change GYRO_Z_SIGN.
*/

const float GYRO_Z_SIGN = -1.0;


// ============================================================
//                     CONTROL GAINS
// ============================================================

// Straight-driving gyro correction
const float KP_GYRO = 2.3;

// Encoder synchronization correction
const float KP_ENCODER = 0.35;


// Line follower
const float LINE_KP = 32.0;
const float LINE_KD = 16.0;


// Turn accuracy
const float TURN_TOLERANCE_DEG = 2.0;


// ============================================================
//                         PINS
// ============================================================

// LEFT BTS7960
const int LEFT_RPWM = 4;
const int LEFT_LPWM = 5;
const int LEFT_REN  = 22;
const int LEFT_LEN  = 23;

// RIGHT BTS7960
const int RIGHT_RPWM = 6;
const int RIGHT_LPWM = 7;
const int RIGHT_REN  = 24;
const int RIGHT_LEN  = 25;


// Encoders
const int LEFT_ENC_A  = 18;
const int LEFT_ENC_B  = 26;

const int RIGHT_ENC_A = 19;
const int RIGHT_ENC_B = 27;


// Ultrasonic
const int FRONT_TRIG = 30;
const int FRONT_ECHO = 31;

const int LEFT_TRIG = 32;
const int LEFT_ECHO = 33;

const int RIGHT_TRIG = 34;
const int RIGHT_ECHO = 35;


// Five-channel IR sensor
const int IR_PINS[5] =
{
  36, 37, 38, 39, 40
};


/*
 Many digital IR modules produce LOW when detecting black.

 If your sensor produces HIGH on black, change this.
*/
const int IR_BLACK_LEVEL = LOW;


// ============================================================
//                        MPU6050
// ============================================================

const uint8_t MPU_ADDR = 0x68;

float gyroBiasZ = 0.0;
float yawDeg = 0.0;

float desiredYawDeg = 0.0;

unsigned long previousGyroTime = 0;


// ============================================================
//                         ENCODERS
// ============================================================

volatile long leftEncoderTicks  = 0;
volatile long rightEncoderTicks = 0;


// ============================================================
//                         MAZE
// ============================================================

const int MAZE_SIZE = 4;


/*
 Wall bit definitions

 bit 0 -> North
 bit 1 -> East
 bit 2 -> South
 bit 3 -> West
*/

const uint8_t WALL_N = 0x01;
const uint8_t WALL_E = 0x02;
const uint8_t WALL_S = 0x04;
const uint8_t WALL_W = 0x08;


enum Direction
{
  NORTH = 0,
  EAST  = 1,
  SOUTH = 2,
  WEST  = 3
};


const int dRow[4] = {-1, 0, 1, 0};
const int dCol[4] = {0, 1, 0, -1};


uint8_t mazeWalls[MAZE_SIZE][MAZE_SIZE];
bool visited[MAZE_SIZE][MAZE_SIZE];

int8_t parentRow[MAZE_SIZE][MAZE_SIZE];
int8_t parentCol[MAZE_SIZE][MAZE_SIZE];


// Robot starting position
int robotRow = 3;
int robotCol = 0;

Direction robotHeading = NORTH;


// ============================================================
//                      OPERATING MODE
// ============================================================

enum RobotMode
{
  MODE_MAZE,
  MODE_LINE,
  MODE_DONE,
  MODE_ERROR
};

RobotMode robotMode = MODE_MAZE;


// ============================================================
//                     WALL OBSERVATION
// ============================================================

struct WallObservation
{
  float frontDistance;
  float leftDistance;
  float rightDistance;

  bool frontWall;
  bool leftWall;
  bool rightWall;
};


// ============================================================
//                      MOTOR FUNCTIONS
// ============================================================

void setSingleMotor(
  int rpwmPin,
  int lpwmPin,
  int command,
  int motorSign
)
{
  command = constrain(command, -255, 255);

  command *= motorSign;

  if (command > 0)
  {
    analogWrite(rpwmPin, command);
    analogWrite(lpwmPin, 0);
  }
  else if (command < 0)
  {
    analogWrite(rpwmPin, 0);
    analogWrite(lpwmPin, -command);
  }
  else
  {
    analogWrite(rpwmPin, 0);
    analogWrite(lpwmPin, 0);
  }
}


void setLeftMotor(int command)
{
  setSingleMotor(
    LEFT_RPWM,
    LEFT_LPWM,
    command,
    LEFT_MOTOR_SIGN
  );
}


void setRightMotor(int command)
{
  setSingleMotor(
    RIGHT_RPWM,
    RIGHT_LPWM,
    command,
    RIGHT_MOTOR_SIGN
  );
}


void setMotors(int leftCommand, int rightCommand)
{
  setLeftMotor(leftCommand);
  setRightMotor(rightCommand);
}


void stopMotors()
{
  setMotors(0, 0);
}


// ============================================================
//                     ENCODER INTERRUPTS
// ============================================================

void leftEncoderISR()
{
  if (digitalRead(LEFT_ENC_B))
    leftEncoderTicks -= LEFT_ENCODER_SIGN;
  else
    leftEncoderTicks += LEFT_ENCODER_SIGN;
}


void rightEncoderISR()
{
  if (digitalRead(RIGHT_ENC_B))
    rightEncoderTicks -= RIGHT_ENCODER_SIGN;
  else
    rightEncoderTicks += RIGHT_ENCODER_SIGN;
}


void resetEncoders()
{
  noInterrupts();

  leftEncoderTicks = 0;
  rightEncoderTicks = 0;

  interrupts();
}


void getEncoderValues(long &leftValue, long &rightValue)
{
  noInterrupts();

  leftValue  = leftEncoderTicks;
  rightValue = rightEncoderTicks;

  interrupts();
}


float mmToEncoderTicks(float distanceMM)
{
  float wheelCircumference =
      PI * WHEEL_DIAMETER_MM;

  float wheelRevolutions =
      distanceMM / wheelCircumference;

  return wheelRevolutions *
         ENCODER_TICKS_PER_WHEEL_REV;
}


// ============================================================
//                      MPU6050 FUNCTIONS
// ============================================================

void writeMPU(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MPU_ADDR);

  Wire.write(reg);
  Wire.write(value);

  Wire.endTransmission();
}


int16_t readGyroZRaw()
{
  Wire.beginTransmission(MPU_ADDR);

  // Gyroscope Z high byte register
  Wire.write(0x47);

  Wire.endTransmission(false);

  Wire.requestFrom(
    MPU_ADDR,
    (uint8_t)2
  );

  if (Wire.available() < 2)
    return 0;

  int16_t value =
      ((int16_t)Wire.read() << 8)
      | Wire.read();

  return value;
}


void initializeMPU()
{
  Wire.begin();

  // Wake MPU6050
  writeMPU(0x6B, 0x00);

  delay(100);

  // Gyro ±250 deg/s
  writeMPU(0x1B, 0x00);

  // Digital low-pass filtering
  writeMPU(0x1A, 0x03);

  delay(100);
}


void calibrateGyro()
{
  Serial.println("Keep robot completely stationary...");
  Serial.println("Calibrating gyro.");

  const int samples = 1000;

  long sum = 0;

  for (int i = 0; i < samples; i++)
  {
    sum += readGyroZRaw();
    delay(2);
  }

  float averageRaw =
      (float)sum / samples;

  /*
    MPU6050 ±250 deg/s scale:
        131 LSB / deg/s
  */

  gyroBiasZ =
      averageRaw / 131.0;

  yawDeg = 0.0;
  desiredYawDeg = 0.0;

  previousGyroTime = micros();

  Serial.print("Gyro bias = ");
  Serial.println(gyroBiasZ);

  Serial.println("Gyro calibration complete.");
}


void updateGyro()
{
  unsigned long currentTime = micros();

  if (previousGyroTime == 0)
  {
    previousGyroTime = currentTime;
    return;
  }

  float dt =
      (currentTime - previousGyroTime)
      / 1000000.0;

  previousGyroTime = currentTime;

  int16_t rawZ =
      readGyroZRaw();

  float angularVelocity =
      ((float)rawZ / 131.0)
      - gyroBiasZ;

  yawDeg +=
      GYRO_Z_SIGN *
      angularVelocity *
      dt;
}


// ============================================================
//                     ULTRASONIC FUNCTIONS
// ============================================================

float readUltrasonicCM(
  int trigPin,
  int echoPin
)
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(3);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  unsigned long duration =
      pulseIn(
        echoPin,
        HIGH,
        18000UL
      );

  if (duration == 0)
    return 999.0;

  return duration * 0.0343 / 2.0;
}


float median3(float a, float b, float c)
{
  if (a > b)
  {
    float t = a;
    a = b;
    b = t;
  }

  if (b > c)
  {
    float t = b;
    b = c;
    c = t;
  }

  if (a > b)
  {
    float t = a;
    a = b;
    b = t;
  }

  return b;
}


float filteredUltrasonic(
  int trigPin,
  int echoPin
)
{
  float d1 =
      readUltrasonicCM(
        trigPin,
        echoPin
      );

  delay(10);

  float d2 =
      readUltrasonicCM(
        trigPin,
        echoPin
      );

  delay(10);

  float d3 =
      readUltrasonicCM(
        trigPin,
        echoPin
      );

  return median3(d1, d2, d3);
}


WallObservation observeWalls()
{
  WallObservation observation;

  observation.frontDistance =
      filteredUltrasonic(
        FRONT_TRIG,
        FRONT_ECHO
      );

  delay(15);

  observation.leftDistance =
      filteredUltrasonic(
        LEFT_TRIG,
        LEFT_ECHO
      );

  delay(15);

  observation.rightDistance =
      filteredUltrasonic(
        RIGHT_TRIG,
        RIGHT_ECHO
      );

  observation.frontWall =
      observation.frontDistance <
      WALL_THRESHOLD_CM;

  observation.leftWall =
      observation.leftDistance <
      WALL_THRESHOLD_CM;

  observation.rightWall =
      observation.rightDistance <
      WALL_THRESHOLD_CM;

  return observation;
}


// ============================================================
//                     IR ARRAY FUNCTIONS
// ============================================================

bool sensorBlack(int index)
{
  return digitalRead(IR_PINS[index])
         == IR_BLACK_LEVEL;
}


int countBlackSensors()
{
  int count = 0;

  for (int i = 0; i < 5; i++)
  {
    if (sensorBlack(i))
      count++;
  }

  return count;
}


bool strongBlackLineDetected()
{
  /*
    Require at least two sensors.

    This is safer than switching maze mode
    because of one noisy IR sensor.
  */

  return countBlackSensors() >= 2;
}


// ============================================================
//                      MAZE WALL MAP
// ============================================================

uint8_t directionWallBit(Direction direction)
{
  switch (direction)
  {
    case NORTH:
      return WALL_N;

    case EAST:
      return WALL_E;

    case SOUTH:
      return WALL_S;

    case WEST:
      return WALL_W;
  }

  return 0;
}


Direction oppositeDirection(Direction direction)
{
  return (Direction)(
    ((int)direction + 2) % 4
  );
}


Direction leftDirection(Direction direction)
{
  return (Direction)(
    ((int)direction + 3) % 4
  );
}


Direction rightDirection(Direction direction)
{
  return (Direction)(
    ((int)direction + 1) % 4
  );
}


bool validCell(int row, int col)
{
  return
    row >= 0 &&
    row < MAZE_SIZE &&
    col >= 0 &&
    col < MAZE_SIZE;
}


void setWall(
  int row,
  int col,
  Direction direction
)
{
  if (!validCell(row, col))
    return;

  mazeWalls[row][col] |=
      directionWallBit(direction);

  int nr =
      row + dRow[(int)direction];

  int nc =
      col + dCol[(int)direction];

  if (validCell(nr, nc))
  {
    mazeWalls[nr][nc] |=
      directionWallBit(
        oppositeDirection(direction)
      );
  }
}


bool hasWall(
  int row,
  int col,
  Direction direction
)
{
  return
    mazeWalls[row][col]
    & directionWallBit(direction);
}


void updateMazeFromObservation(
  const WallObservation &obs
)
{
  Direction frontDir =
      robotHeading;

  Direction leftDir =
      leftDirection(robotHeading);

  Direction rightDir =
      rightDirection(robotHeading);

  if (obs.frontWall)
  {
    setWall(
      robotRow,
      robotCol,
      frontDir
    );
  }

  if (obs.leftWall)
  {
    setWall(
      robotRow,
      robotCol,
      leftDir
    );
  }

  if (obs.rightWall)
  {
    setWall(
      robotRow,
      robotCol,
      rightDir
    );
  }
}


// ============================================================
//                 BOUNDARY EXIT DETECTION
// ============================================================

bool directionPointsOutside(
  int row,
  int col,
  Direction direction
)
{
  int nr =
      row + dRow[(int)direction];

  int nc =
      col + dCol[(int)direction];

  return !validCell(nr, nc);
}


int findBoundaryExit(
  const WallObservation &obs
)
{
  Direction frontDir =
      robotHeading;

  Direction leftDir =
      leftDirection(robotHeading);

  Direction rightDir =
      rightDirection(robotHeading);


  if (
    directionPointsOutside(
      robotRow,
      robotCol,
      frontDir
    )
    &&
    obs.frontDistance > EXIT_OPEN_CM
  )
  {
    return frontDir;
  }


  if (
    directionPointsOutside(
      robotRow,
      robotCol,
      leftDir
    )
    &&
    obs.leftDistance > EXIT_OPEN_CM
  )
  {
    return leftDir;
  }


  if (
    directionPointsOutside(
      robotRow,
      robotCol,
      rightDir
    )
    &&
    obs.rightDistance > EXIT_OPEN_CM
  )
  {
    return rightDir;
  }


  return -1;
}


// ============================================================
//                       90 DEG TURNS
// ============================================================

bool turnRight90()
{
  desiredYawDeg += 90.0;

  unsigned long startTime = millis();

  while (yawDeg <
         desiredYawDeg -
         TURN_TOLERANCE_DEG)
  {
    updateGyro();

    float remaining =
        desiredYawDeg - yawDeg;

    int pwm;

    if (remaining > 25.0)
      pwm = TURN_FAST_PWM;
    else
      pwm = TURN_SLOW_PWM;


    /*
      RIGHT TURN requested by previous robot design:

      Left wheel moves
      Right wheel stays stopped.
    */

    setLeftMotor(pwm);
    setRightMotor(0);


    if (millis() - startTime > 3000)
    {
      stopMotors();

      Serial.println(
        "ERROR: Right turn timeout."
      );

      return false;
    }
  }

  stopMotors();

  delay(100);

  return true;
}


bool turnLeft90()
{
  desiredYawDeg -= 90.0;

  unsigned long startTime = millis();

  while (yawDeg >
         desiredYawDeg +
         TURN_TOLERANCE_DEG)
  {
    updateGyro();

    float remaining =
        yawDeg - desiredYawDeg;

    int pwm;

    if (remaining > 25.0)
      pwm = TURN_FAST_PWM;
    else
      pwm = TURN_SLOW_PWM;


    /*
      LEFT TURN:

      Right wheel moves
      Left wheel stays stopped.
    */

    setLeftMotor(0);
    setRightMotor(pwm);


    if (millis() - startTime > 3000)
    {
      stopMotors();

      Serial.println(
        "ERROR: Left turn timeout."
      );

      return false;
    }
  }

  stopMotors();

  delay(100);

  return true;
}


// ============================================================
//                    TURN TO DIRECTION
// ============================================================

bool turnToDirection(Direction target)
{
  int difference =
      ((int)target -
       (int)robotHeading + 4) % 4;


  if (difference == 0)
  {
    return true;
  }


  if (difference == 1)
  {
    if (!turnRight90())
      return false;
  }


  else if (difference == 3)
  {
    if (!turnLeft90())
      return false;
  }


  else if (difference == 2)
  {
    if (!turnRight90())
      return false;

    delay(80);

    if (!turnRight90())
      return false;
  }


  robotHeading = target;

  return true;
}


// ============================================================
//                    STRAIGHT MOVEMENT
// ============================================================

bool driveStraightMM(float distanceMM)
{
  resetEncoders();

  long targetTicks =
      (long)mmToEncoderTicks(
        distanceMM
      );

  unsigned long startTime =
      millis();

  unsigned long lastFrontCheck =
      0;


  while (true)
  {
    updateGyro();


    long leftTicks;
    long rightTicks;

    getEncoderValues(
      leftTicks,
      rightTicks
    );


    long leftProgress =
        labs(leftTicks);

    long rightProgress =
        labs(rightTicks);


    long progress =
        (leftProgress +
         rightProgress) / 2;


    if (progress >= targetTicks)
      break;


    // -----------------------------------------
    // Emergency front obstacle detection
    // -----------------------------------------

    if (
      millis() -
      lastFrontCheck > 90
    )
    {
      lastFrontCheck = millis();

      float frontDistance =
          readUltrasonicCM(
            FRONT_TRIG,
            FRONT_ECHO
          );

      if (
        frontDistance <
        EMERGENCY_FRONT_CM
      )
      {
        stopMotors();

        Serial.println(
          "Emergency obstacle stop."
        );

        return false;
      }
    }


    // -----------------------------------------
    // Smooth acceleration/deceleration
    // -----------------------------------------

    long remaining =
        targetTicks - progress;

    int basePWM =
        MAZE_CRUISE_PWM;


    long accelerationZone =
        targetTicks / 4;


    if (progress <
        accelerationZone)
    {
      basePWM = map(
        progress,
        0,
        accelerationZone,
        MAZE_MIN_PWM,
        MAZE_CRUISE_PWM
      );
    }


    if (remaining <
        accelerationZone)
    {
      basePWM = map(
        remaining,
        0,
        accelerationZone,
        MAZE_MIN_PWM,
        MAZE_CRUISE_PWM
      );
    }


    basePWM =
        constrain(
          basePWM,
          MAZE_MIN_PWM,
          MAZE_CRUISE_PWM
        );


    // -----------------------------------------
    // Gyro heading correction
    // -----------------------------------------

    float gyroError =
        desiredYawDeg - yawDeg;


    float gyroCorrection =
        KP_GYRO * gyroError;


    // -----------------------------------------
    // Encoder synchronization
    // -----------------------------------------

    float encoderError =
        (float)(
          rightProgress -
          leftProgress
        );


    float encoderCorrection =
        KP_ENCODER *
        encoderError;


    float correction =
        gyroCorrection +
        encoderCorrection;


    correction =
        constrain(
          correction,
          -55,
          55
        );


    /*
      Positive correction:

      Increase left motor
      Decrease right motor

      -> robot steers RIGHT
    */

    int leftPWM =
        basePWM + correction;

    int rightPWM =
        basePWM - correction;


    leftPWM =
        constrain(
          leftPWM,
          0,
          255
        );

    rightPWM =
        constrain(
          rightPWM,
          0,
          255
        );


    setMotors(
      leftPWM,
      rightPWM
    );


    // Movement timeout
    if (
      millis() -
      startTime > 6000
    )
    {
      stopMotors();

      Serial.println(
        "ERROR: Straight movement timeout."
      );

      return false;
    }
  }


  stopMotors();

  delay(100);

  return true;
}


// ============================================================
//                 DFS NAVIGATION FUNCTIONS
// ============================================================

int selectUnvisitedDirection()
{
  Direction candidates[4];

  /*
    Priority:

      Straight
      Left
      Right
      Back

    This reduces unnecessary turning.
  */

  candidates[0] =
      robotHeading;

  candidates[1] =
      leftDirection(robotHeading);

  candidates[2] =
      rightDirection(robotHeading);

  candidates[3] =
      oppositeDirection(robotHeading);


  for (int i = 0; i < 4; i++)
  {
    Direction direction =
        candidates[i];


    if (
      hasWall(
        robotRow,
        robotCol,
        direction
      )
    )
    {
      continue;
    }


    int nr =
        robotRow +
        dRow[(int)direction];

    int nc =
        robotCol +
        dCol[(int)direction];


    if (!validCell(nr, nc))
      continue;


    if (!visited[nr][nc])
    {
      return direction;
    }
  }


  return -1;
}


// ============================================================
//                       MOVE ONE CELL
// ============================================================

bool moveToCell(Direction direction)
{
  int newRow =
      robotRow +
      dRow[(int)direction];

  int newCol =
      robotCol +
      dCol[(int)direction];


  if (!validCell(newRow, newCol))
  {
    return false;
  }


  if (!turnToDirection(direction))
  {
    return false;
  }


  if (!driveStraightMM(CELL_TRAVEL_MM))
  {
    return false;
  }


  robotRow = newRow;
  robotCol = newCol;


  Serial.print("Reached cell: ");
  Serial.print(robotRow);
  Serial.print(",");
  Serial.println(robotCol);


  return true;
}


// ============================================================
//                    LINE ACQUISITION
// ============================================================

bool acquireBlackLine(float maxDistanceMM)
{
  resetEncoders();

  long maxTicks =
      mmToEncoderTicks(
        maxDistanceMM
      );


  while (true)
  {
    updateGyro();


    if (strongBlackLineDetected())
    {
      stopMotors();

      Serial.println(
        "Black line acquired."
      );

      return true;
    }


    long leftTicks;
    long rightTicks;

    getEncoderValues(
      leftTicks,
      rightTicks
    );


    long progress =
        (labs(leftTicks) +
         labs(rightTicks)) / 2;


    if (progress >= maxTicks)
    {
      stopMotors();

      Serial.println(
        "Line acquisition distance exceeded."
      );

      return false;
    }


    float headingError =
        desiredYawDeg -
        yawDeg;


    float correction =
        KP_GYRO *
        headingError;


    correction =
        constrain(
          correction,
          -40,
          40
        );


    setMotors(
      85 + correction,
      85 - correction
    );
  }
}


// ============================================================
//                    LINE FOLLOWING
// ============================================================

void lineFollowerStep()
{
  /*
       LEFT                  RIGHT

       IR0  IR1  IR2  IR3  IR4

       -2   -1    0   +1   +2
  */

  const int weights[5] =
  {
    -2, -1, 0, 1, 2
  };


  int activeSensors = 0;
  int weightedSum = 0;


  for (int i = 0; i < 5; i++)
  {
    if (sensorBlack(i))
    {
      weightedSum +=
          weights[i];

      activeSensors++;
    }
  }


  static float previousError = 0;


  // ------------------------------------------
  // Line lost
  // ------------------------------------------

  if (activeSensors == 0)
  {
    /*
      Search toward last known direction.
    */

    if (previousError < 0)
    {
      // Line was left.
      setLeftMotor(0);
      setRightMotor(90);
    }

    else
    {
      // Line was right.
      setLeftMotor(90);
      setRightMotor(0);
    }

    return;
  }


  // ------------------------------------------
  // Calculate line position
  // ------------------------------------------

  float error =
      (float)weightedSum /
      activeSensors;


  float proportional =
      LINE_KP *
      error;


  float derivative =
      LINE_KD *
      (error -
       previousError);


  float correction =
      proportional +
      derivative;


  correction =
      constrain(
        correction,
        -100,
        100
      );


  /*
    error > 0:

      line is on RIGHT

      Left motor faster
      Right motor slower
  */

  int leftPWM =
      LINE_BASE_PWM +
      correction;

  int rightPWM =
      LINE_BASE_PWM -
      correction;


  leftPWM =
      constrain(
        leftPWM,
        0,
        255
      );

  rightPWM =
      constrain(
        rightPWM,
        0,
        255
      );


  setMotors(
    leftPWM,
    rightPWM
  );


  previousError = error;
}


// ============================================================
//                      MAZE STEP
// ============================================================

void mazeNavigationStep()
{
  stopMotors();

  Serial.println();
  Serial.println("-------------------");

  Serial.print("Current cell: ");
  Serial.print(robotRow);
  Serial.print(",");
  Serial.println(robotCol);


  // ----------------------------------------
  // Check black line first
  // ----------------------------------------

  if (strongBlackLineDetected())
  {
    Serial.println(
      "Black line detected."
    );

    robotMode = MODE_LINE;

    return;
  }


  // ----------------------------------------
  // Read walls
  // ----------------------------------------

  WallObservation observation =
      observeWalls();


  Serial.print("Front: ");
  Serial.print(
    observation.frontDistance
  );

  Serial.print(" cm   Left: ");
  Serial.print(
    observation.leftDistance
  );

  Serial.print(" cm   Right: ");
  Serial.print(
    observation.rightDistance
  );

  Serial.println(" cm");


  // ----------------------------------------
  // Detect boundary exit
  // ----------------------------------------

  int exitDirection =
      findBoundaryExit(
        observation
      );


  if (exitDirection >= 0)
  {
    Serial.println(
      "*** MAZE EXIT DETECTED ***"
    );


    if (
      !turnToDirection(
        (Direction)exitDirection
      )
    )
    {
      robotMode = MODE_ERROR;
      return;
    }


    /*
      Slowly move outside maze
      until IR sensors find line.
    */

    acquireBlackLine(300.0);


    robotMode = MODE_LINE;

    Serial.println(
      "Changing to LINE FOLLOWING MODE."
    );

    return;
  }


  // ----------------------------------------
  // Update map
  // ----------------------------------------

  updateMazeFromObservation(
    observation
  );


  visited[robotRow][robotCol] =
      true;


  // ----------------------------------------
  // Find new unvisited neighbour
  // ----------------------------------------

  int nextDirection =
      selectUnvisitedDirection();


  if (nextDirection >= 0)
  {
    Direction direction =
        (Direction)nextDirection;


    int newRow =
        robotRow +
        dRow[(int)direction];

    int newCol =
        robotCol +
        dCol[(int)direction];


    /*
      Store DFS parent.

      This provides the route for
      backtracking if we reach
      a dead end.
    */

    if (
      parentRow[newRow][newCol] == -1
    )
    {
      parentRow[newRow][newCol] =
          robotRow;

      parentCol[newRow][newCol] =
          robotCol;
    }


    if (!moveToCell(direction))
    {
      robotMode = MODE_ERROR;
    }

    return;
  }


  // ----------------------------------------
  // Dead end -> DFS backtracking
  // ----------------------------------------

  int pRow =
      parentRow[robotRow][robotCol];

  int pCol =
      parentCol[robotRow][robotCol];


  if (pRow < 0 || pCol < 0)
  {
    /*
      Returned to starting cell and
      no unexplored paths remain.
    */

    Serial.println(
      "All reachable cells explored."
    );

    Serial.println(
      "No endpoint was found."
    );

    robotMode = MODE_DONE;

    return;
  }


  Direction backDirection =
      NORTH;


  for (int d = 0; d < 4; d++)
  {
    int nr =
        robotRow +
        dRow[d];

    int nc =
        robotCol +
        dCol[d];


    if (
      nr == pRow &&
      nc == pCol
    )
    {
      backDirection =
          (Direction)d;

      break;
    }
  }


  Serial.println(
    "Dead end -> backtracking."
  );


  if (!moveToCell(backDirection))
  {
    robotMode = MODE_ERROR;
  }
}


// ============================================================
//                          SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);


  // -------------------------------
  // BTS7960
  // -------------------------------

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);

  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);

  pinMode(LEFT_REN, OUTPUT);
  pinMode(LEFT_LEN, OUTPUT);

  pinMode(RIGHT_REN, OUTPUT);
  pinMode(RIGHT_LEN, OUTPUT);


  digitalWrite(LEFT_REN, HIGH);
  digitalWrite(LEFT_LEN, HIGH);

  digitalWrite(RIGHT_REN, HIGH);
  digitalWrite(RIGHT_LEN, HIGH);


  stopMotors();


  // -------------------------------
  // Encoders
  // -------------------------------

  pinMode(
    LEFT_ENC_A,
    INPUT_PULLUP
  );

  pinMode(
    LEFT_ENC_B,
    INPUT_PULLUP
  );

  pinMode(
    RIGHT_ENC_A,
    INPUT_PULLUP
  );

  pinMode(
    RIGHT_ENC_B,
    INPUT_PULLUP
  );


  attachInterrupt(
    digitalPinToInterrupt(
      LEFT_ENC_A
    ),
    leftEncoderISR,
    RISING
  );


  attachInterrupt(
    digitalPinToInterrupt(
      RIGHT_ENC_A
    ),
    rightEncoderISR,
    RISING
  );


  // -------------------------------
  // Ultrasonic sensors
  // -------------------------------

  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);


  // -------------------------------
  // IR array
  // -------------------------------

  for (int i = 0; i < 5; i++)
  {
    pinMode(
      IR_PINS[i],
      INPUT
    );
  }


  // -------------------------------
  // Initialize maze arrays
  // -------------------------------

  for (int r = 0;
       r < MAZE_SIZE;
       r++)
  {
    for (int c = 0;
         c < MAZE_SIZE;
         c++)
    {
      mazeWalls[r][c] = 0;

      visited[r][c] = false;

      parentRow[r][c] = -1;

      parentCol[r][c] = -1;
    }
  }


  // -------------------------------
  // MPU6050
  // -------------------------------

  initializeMPU();

  delay(500);

  calibrateGyro();


  Serial.println();
  Serial.println(
    "============================"
  );

  Serial.println(
    "4x4 MAZE SOLVER READY"
  );

  Serial.println(
    "Start = (3,0), NORTH"
  );

  Serial.println(
    "============================"
  );


  delay(1000);
}


// ============================================================
//                           LOOP
// ============================================================

void loop()
{
  updateGyro();


  switch (robotMode)
  {
    case MODE_MAZE:

      mazeNavigationStep();

      break;


    case MODE_LINE:

      lineFollowerStep();

      break;


    case MODE_DONE:

      stopMotors();

      break;


    case MODE_ERROR:

      stopMotors();

      Serial.println(
        "ROBOT ERROR - MOTORS STOPPED"
      );

      delay(1000);

      break;
  }
}