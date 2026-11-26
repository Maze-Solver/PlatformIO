9#include <Arduino.h>
#include <Wire.h>

// =====================================
// MPU6050 GYRO YAW TEST (Arduino Mega 2560)
// - Integrates only fresh samples (DATA_RDY polling)
// - Stillness check during calibration, with retries
// - I2C timeout + automatic re-init on repeated errors
// =====================================

// ---------- Configuration ----------
const uint8_t MPU_ADDR = 0x68;           // 0x69 if AD0 is high

// +1: counter-clockwise yaw is positive
// -1: clockwise yaw is positive
// Mount MPU6050 flat, Z-axis upward.
const float GYRO_Z_SIGN = -1.0f;

const float GYRO_SCALE = 131.0f;         // LSB per deg/s at +/-250 deg/s

const int   CAL_SAMPLES   = 1000;        // 1000 samples at 200 Hz = 5 s
const float CAL_MAX_SPREAD = 1.0f;       // max (max - min) in deg/s allowed during calibration
const int   CAL_MAX_TRIES = 3;

const float DEADBAND_DPS  = 0.05f;       // ignore tiny residual rates; set 0 to disable
const bool  WRAP_YAW      = false;       // true: keep yaw in [-180, 180)
const uint8_t MAX_CONSECUTIVE_ERRORS = 10;

// ---------- Registers ----------
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_INT_ENABLE   = 0x38;
const uint8_t REG_INT_STATUS   = 0x3A;
const uint8_t REG_GYRO_ZOUT_H  = 0x47;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;

// ---------- State ----------
float gyroBiasZ = 0.0f;
float gyroZ     = 0.0f;
float yawAngle  = 0.0f;

unsigned long previousTime  = 0;
unsigned long lastPrintTime = 0;
uint8_t consecutiveErrors   = 0;

enum SampleResult { SAMPLE_OK, SAMPLE_NONE, SAMPLE_ERROR };

// =====================================
// I2C helpers
// =====================================

void busBegin() {
  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);       // 3 ms timeout, reset bus on timeout
#endif
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(MPU_ADDR, len) != len) return false;

  for (uint8_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  return readBytes(reg, &value, 1);
}

// =====================================
// Gyro reading
// =====================================

bool readGyroZ(float &rate) {
  uint8_t buf[2];
  if (!readBytes(REG_GYRO_ZOUT_H, buf, 2)) return false;

  // Explicit byte order (no evaluation-order ambiguity)
  int16_t raw = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
  rate = (float)raw / GYRO_SCALE;
  return true;
}

// Returns a sample only if a new one is ready (INT_STATUS bit 0).
// Reading INT_STATUS clears the flag.
SampleResult pollGyroZ(float &rate) {
  uint8_t status;
  if (!readRegister(REG_INT_STATUS, status)) return SAMPLE_ERROR;
  if (!(status & 0x01)) return SAMPLE_NONE;
  if (!readGyroZ(rate)) return SAMPLE_ERROR;
  return SAMPLE_OK;
}

// =====================================
// Initialization
// =====================================

bool initializeMPU() {
  uint8_t id = 0;

  if (!readRegister(REG_WHO_AM_I, id)) {
    Serial.println("MPU6050 not responding!");
    return false;
  }

  Serial.print("WHO_AM_I: 0x");
  Serial.println(id, HEX);

  // Genuine MPU6050 = 0x68. Clones / MPU6500-family often report 0x70-0x72.
  // Warn instead of failing so a clone with correct wiring still works.
  if (id != 0x68 && id != 0x70 && id != 0x71 && id != 0x72) {
    Serial.println("Warning: unexpected sensor ID, continuing anyway.");
  }

  if (!writeRegister(REG_PWR_MGMT_1, 0x01)) return false;  // wake, PLL on X gyro
  delay(100);
  if (!writeRegister(REG_GYRO_CONFIG, 0x00)) return false; // +/-250 deg/s
  if (!writeRegister(REG_CONFIG, 0x03)) return false;      // DLPF ~44 Hz, 1 kHz gyro rate
  if (!writeRegister(REG_SMPLRT_DIV, 0x04)) return false;  // 1000 / (1 + 4) = 200 Hz
  if (!writeRegister(REG_INT_ENABLE, 0x01)) return false;  // data-ready flag

  Serial.println("MPU6050 initialized.");
  return true;
}

// =====================================
// Calibration
// =====================================

// Collects CAL_SAMPLES fresh samples. Returns false on communication failure.
bool collectCalibration(float &mean, float &spread) {
  float sum = 0.0f;
  float mn = 1e9f;
  float mx = -1e9f;
  int n = 0;
  unsigned long lastGood = millis();

  while (n < CAL_SAMPLES) {
    float rate;
    SampleResult s = pollGyroZ(rate);

    if (s == SAMPLE_OK) {
      sum += rate;
      if (rate < mn) mn = rate;
      if (rate > mx) mx = rate;
      n++;
      lastGood = millis();
    } else if (millis() - lastGood > 200) {
      return false;                      // no good data for 200 ms
    }

    delayMicroseconds(500);
  }

  mean = sum / CAL_SAMPLES;
  spread = mx - mn;
  return true;
}

bool calibrateGyro() {
  Serial.println();
  Serial.println("GYRO CALIBRATION STARTED");
  Serial.println("DO NOT MOVE THE ROBOT!");
  delay(2000);

  bool ok = false;

  for (int attempt = 1; attempt <= CAL_MAX_TRIES; attempt++) {
    float mean, spread;

    if (!collectCalibration(mean, spread)) {
      Serial.println("Gyro read failed during calibration!");
      break;
    }

    Serial.print("Attempt ");
    Serial.print(attempt);
    Serial.print(": bias ");
    Serial.print(mean, 4);
    Serial.print(" deg/s, spread ");
    Serial.print(spread, 3);
    Serial.println(" deg/s");

    if (spread <= CAL_MAX_SPREAD) {
      gyroBiasZ = mean;
      ok = true;
      break;
    }

    Serial.println("Motion detected, retrying...");
    delay(1000);
  }

  yawAngle = 0.0f;
  gyroZ = 0.0f;
  previousTime = micros();               // calibration took a while; restart dt

  if (!ok) {
    Serial.println("CALIBRATION FAILED (keeping previous bias).");
    return false;
  }

  Serial.println();
  Serial.println("CALIBRATION COMPLETE");
  Serial.print("Gyro Z Bias = ");
  Serial.print(gyroBiasZ, 6);
  Serial.println(" deg/s");
  Serial.println("Yaw angle reset to 0.");
  Serial.println();
  Serial.println("Rotate robot manually:");
  Serial.println("RIGHT 90 degrees -> yaw about +90");
  Serial.println("LEFT 90 degrees  -> yaw about -90");
  Serial.println();
  Serial.println("Send R to recalibrate.");
  Serial.println("Send Z to zero the yaw angle.");
  return true;
}

// =====================================
// Yaw update
// =====================================

float wrap180(float a) {
  while (a >= 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void updateGyro() {
  float rawRate;
  SampleResult s = pollGyroZ(rawRate);

  if (s == SAMPLE_NONE) return;          // nothing new, don't integrate

  if (s == SAMPLE_ERROR) {
    if (++consecutiveErrors >= MAX_CONSECUTIVE_ERRORS) {
      Serial.println("Gyro communication error, re-initializing...");
      busBegin();
      initializeMPU();
      consecutiveErrors = 0;
      previousTime = micros();
    }
    return;
  }

  consecutiveErrors = 0;

  unsigned long now = micros();
  float dt = (now - previousTime) / 1000000.0f;
  previousTime = now;

  if (dt <= 0.0f || dt > 0.1f) return;   // skip first/stale interval

  float rate = GYRO_Z_SIGN * (rawRate - gyroBiasZ);
  if (fabs(rate) < DEADBAND_DPS) rate = 0.0f;
  gyroZ = rate;

  yawAngle += gyroZ * dt;
  if (WRAP_YAW) yawAngle = wrap180(yawAngle);
}

// =====================================
// SETUP / LOOP
// =====================================

void setup() {
  Serial.begin(115200);
  busBegin();
  delay(1000);

  Serial.println("=========================");
  Serial.println("MPU6050 GYRO TEST");
  Serial.println("=========================");

  if (!initializeMPU()) {
    Serial.println("Check MPU6050 wiring!");
    while (true) delay(1000);
  }

  if (!calibrateGyro()) {
    Serial.println("Calibration failed! Keep the robot still and reset.");
    while (true) delay(1000);
  }
}

void loop() {
  while (Serial.available()) {
    char command = Serial.read();

    if (command == 'R' || command == 'r') {
      calibrateGyro();
    } else if (command == 'Z' || command == 'z') {
      yawAngle = 0.0f;
      previousTime = micros();
      Serial.println("Yaw reset to 0.");
    }
  }

  updateGyro();

  if (millis() - lastPrintTime >= 100) {
    lastPrintTime = millis();

    Serial.print("Angular Velocity Z: ");
    Serial.print(gyroZ, 3);
    Serial.print(" deg/s | Yaw: ");
    Serial.print(yawAngle, 2);
    Serial.println(" degrees");
  }
}
