#include <Arduino.h>

const byte IR_PINS[8] = {40, 41, 42, 43, 44, 45, 46, 47};

const bool BLACK_IS_LOW = true;

int irRaw[8];
bool irBlack[8];
int blackCount = 0;

void setup() {
  Serial.begin(115200);

  for (byte i = 0; i < 8; i++) {
    pinMode(IR_PINS[i], INPUT);
  }

  Serial.println("8 CHANNEL IR SENSOR TEST");
}

void loop() {
  blackCount = 0;

  Serial.print("Raw: ");

  for (byte i = 0; i < 8; i++) {
    irRaw[i] = digitalRead(IR_PINS[i]);
    Serial.print(irRaw[i]);
    Serial.print(" ");
  }

  Serial.print(" | Black: ");

  for (byte i = 0; i < 8; i++) {
    irBlack[i] = BLACK_IS_LOW
                 ? (irRaw[i] == LOW)
                 : (irRaw[i] == HIGH);

    Serial.print(irBlack[i] ? 1 : 0);

    if (irBlack[i]) blackCount++;
  }

  Serial.print(" | Count: ");
  Serial.println(blackCount);

  delay(200);
}