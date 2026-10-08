#include <Arduino.h>

// LEFT motor
const int L_RPWM = 2;
const int L_LPWM = 3;
const int L_REN  = 22;
const int L_LEN  = 23;

// RIGHT motor
const int R_RPWM = 4;
const int R_LPWM = 5;
const int R_REN  = 24;
const int R_LEN  = 25;

// Speeds
const int OUTER_SPEED = 200;
const int INNER_SPEED = 90;

const unsigned long LOOP_TIME_MS = 4000;

void setMotor(int rpwmPin, int lpwmPin, int speed);
void stopMotors();
void driveFigure8();

void setup()
{
    pinMode(L_RPWM, OUTPUT);
    pinMode(L_LPWM, OUTPUT);
    pinMode(L_REN, OUTPUT);
    pinMode(L_LEN, OUTPUT);

    pinMode(R_RPWM, OUTPUT);
    pinMode(R_LPWM, OUTPUT);
    pinMode(R_REN, OUTPUT);
    pinMode(R_LEN, OUTPUT);

    // Enable both BTS7960 drivers
    digitalWrite(L_REN, HIGH);
    digitalWrite(L_LEN, HIGH);

    digitalWrite(R_REN, HIGH);
    digitalWrite(R_LEN, HIGH);

    stopMotors();

    delay(2000);
}


void driveFigure8()
{
    // LEFT loop
    setMotor(L_RPWM, L_LPWM, INNER_SPEED);
    setMotor(R_RPWM, R_LPWM, OUTER_SPEED);

    delay(LOOP_TIME_MS);

    // RIGHT loop
    setMotor(L_RPWM, L_LPWM, OUTER_SPEED);
    setMotor(R_RPWM, R_LPWM, INNER_SPEED);

    delay(LOOP_TIME_MS);
}

void setMotor(int rpwmPin, int lpwmPin, int speed)
{
    speed = constrain(speed, -255, 255);

    if (speed >= 0)
    {
        analogWrite(rpwmPin, speed);
        analogWrite(lpwmPin, 0);
    }
    else
    {
        analogWrite(rpwmPin, 0);
        analogWrite(lpwmPin, -speed);
    }
}

void stopMotors()
{
    analogWrite(L_RPWM, 0);
    analogWrite(L_LPWM, 0);

    analogWrite(R_RPWM, 0);
    analogWrite(R_LPWM, 0);
}

void loop()
{
    driveFigure8();

    stopMotors();

    delay(3000);
}
