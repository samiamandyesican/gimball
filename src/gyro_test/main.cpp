#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>

// ============================================================================
// PIN & SENSOR CONFIGURATION (GY-521 / MPU-6050)
// ============================================================================
constexpr int PIN_I2C_SDA = 13;
constexpr int PIN_I2C_SCL = 14;
constexpr int PIN_SERVO   = 12;

constexpr uint8_t MPU6050_ADDR     = 0x68;        // 0x68 if AD0 floating/GND, 0x69 if AD0=3V3
constexpr float GYRO_SENSITIVITY   = 1.0f / 65.5f; // deg/s per LSB at +/- 500 deg/s range
constexpr float ACCEL_SENSITIVITY  = 1.0f / 16384.0f; // g per LSB at +/- 2g range
constexpr float GYRO_DEADBAND      = 0.5f;        // Ignore stationary noise below 1.2 deg/s
constexpr float COMP_FILTER_ALPHA  = 0.98f;       // 98% gyro, 2% accel for Roll/Pitch

// ============================================================================
// PROPORTIONAL SERVO CONTROL PARAMETERS
// ============================================================================
constexpr int   PULSE_MIN      = 1000;
constexpr int   us_high        = 1543;
constexpr int   us_low         = 1406;
constexpr int   PULSE_STOP     = 1475; // 1542 us high + 1407 us low, divide by 2 and round
constexpr int   PULSE_MAX      = 2000;
constexpr float KP_SERVO       = 0.005f;
constexpr float KD_SERVO       = 0.0f;
constexpr float ANGLE_DEADBAND = 0.5f;

Servo yawServo;

float biasGx = 0.0f, biasGy = 0.0f, biasGz = 0.0f;
float angleX = 0.0f, angleY = 0.0f, angleZ = 0.0f;
unsigned long lastSampleMicros = 0;
unsigned long lastPrintMillis  = 0;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool initMPU6050() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);

  // Verify WHO_AM_I register (0x75) returns 0x68
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)1);
  if (!Wire.available() || Wire.read() != 0x68) return false;

  // PWR_MGMT_1 (0x6B): Wake up sensor, use PLL with X-axis gyro reference (0x01)
  writeReg(0x6B, 0x01);
  delay(50);

  // CONFIG (0x1A): Digital Low-Pass Filter ~44 Hz bandwidth (0x03)
  writeReg(0x1A, 0x03);
  // GYRO_CONFIG (0x1B): +/- 500 deg/s full-scale range (0x08)
  writeReg(0x1B, 0x08);
  // ACCEL_CONFIG (0x1C): +/- 2g full-scale range (0x00)
  writeReg(0x1C, 0x00);

  return true;
}

bool readMPU6050(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz) {
  // Burst read 14 bytes starting at ACCEL_XOUT_H (0x3B)
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)14) != 14) return false;

  // MPU-6050 registers are Big-Endian (High byte first)
  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // Skip 2 temperature bytes (0x41-0x42)
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());

  return true;
}

void calibrateBias(int samples = 400) {
  long sumX = 0, sumY = 0, sumZ = 0;
  int16_t ax, ay, az, gx, gy, gz;

  for (int i = 0; i < samples; i++) {
    if (readMPU6050(ax, ay, az, gx, gy, gz)) {
      sumX += gx;
      sumY += gy;
      sumZ += gz;
    }
    delay(5);
  }
  biasGx = (float)sumX / samples;
  biasGy = (float)sumY / samples;
  biasGz = (float)sumZ / samples;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  if (!initMPU6050()) {
    Serial.println("ERROR: GY-521 (MPU-6050) not detected on SDA=13, SCL=14.");
    while (true) { delay(500); }
  }

  calibrateBias();

  ESP32PWM::allocateTimer(1);
  yawServo.setPeriodHertz(50);
  yawServo.attach(PIN_SERVO, PULSE_MIN, PULSE_MAX);
  yawServo.writeMicroseconds(PULSE_STOP);

  lastSampleMicros = micros();
}

void loop() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastSampleMicros) * 1e-6f;

  if (dt >= 0.005f) {
    lastSampleMicros = nowMicros;
    int16_t rawAx, rawAy, rawAz, rawGx, rawGy, rawGz;

    if (readMPU6050(rawAx, rawAy, rawAz, rawGx, rawGy, rawGz)) {
      float rateX = (rawGx - biasGx) * GYRO_SENSITIVITY;
      float rateY = (rawGy - biasGy) * GYRO_SENSITIVITY;
      float rateZ = (rawGz - biasGz) * GYRO_SENSITIVITY;

      if (fabs(rateX) < GYRO_DEADBAND) rateX = 0.0f;
      if (fabs(rateY) < GYRO_DEADBAND) rateY = 0.0f;
      if (fabs(rateZ) < GYRO_DEADBAND) rateZ = 0.0f;

      // Accelerometer tilt angles (degrees)
      float axG = rawAx * ACCEL_SENSITIVITY;
      float ayG = rawAy * ACCEL_SENSITIVITY;
      float azG = rawAz * ACCEL_SENSITIVITY;
      float accelRoll  = atan2f(ayG, azG) * RAD_TO_DEG;
      float accelPitch = atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * RAD_TO_DEG;

      // Complementary filter for drift-free Roll (X) and Pitch (Y)
      angleX = COMP_FILTER_ALPHA * (angleX + rateX * dt) + (1.0f - COMP_FILTER_ALPHA) * accelRoll;
      angleY = COMP_FILTER_ALPHA * (angleY + rateY * dt) + (1.0f - COMP_FILTER_ALPHA) * accelPitch;

      // Yaw (Z) relies on gyro integration (no magnetometer on MPU-6050)
      angleZ += rateZ * dt;

      // Proportional continuous servo control from Z-angle
      int cmdUs = PULSE_STOP;
      if (fabs(angleZ) > ANGLE_DEADBAND) {
        float offsetUs = KP_SERVO * angleZ - KD_SERVO * rateZ;
        if (offsetUs > 0.0f) {
          cmdUs = constrain((int)(us_high + offsetUs), PULSE_MIN, PULSE_MAX);
        } else {
          cmdUs = constrain((int)(us_low + offsetUs), PULSE_MIN, PULSE_MAX);
        }
      } else {
        cmdUs = PULSE_STOP;
      }

      yawServo.writeMicroseconds(cmdUs);

      // Stream all 3 axes + servo pulse width to Teleplot at 20 Hz
      if (millis() - lastPrintMillis >= 50) {
        lastPrintMillis = millis();
        Serial.printf(">Roll_X:%.2f\n>Pitch_Y:%.2f\n>Yaw_Z:%.2f\n>Servo_us:%d\n",
                      angleX, angleY, angleZ, cmdUs);
      }
    }
  }
}