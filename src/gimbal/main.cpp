#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>

// ============================================================================
// PIN & SENSOR CONFIGURATION (GY-521 / MPU-6050 + SG90 180-deg Servo)
// ============================================================================
constexpr int PIN_I2C_SDA = 13;
constexpr int PIN_I2C_SCL = 14;
constexpr int PIN_SERVO   = 15;

constexpr uint8_t MPU6050_ADDR     = 0x68;             // 0x68 if AD0 floating/GND
constexpr float GYRO_SENSITIVITY   = 1.0f / 65.5f;     // deg/s per LSB at +/- 500 deg/s
constexpr float ACCEL_SENSITIVITY  = 1.0f / 16384.0f;  // g per LSB at +/- 2g
constexpr float GYRO_DEADBAND      = 1.0f;             // Ignore stationary noise < 1.0 deg/s
constexpr float COMP_FILTER_ALPHA  = 0.98f;            // 98% gyro, 2% accelerometer

// ============================================================================
// POSITIONAL SERVO PARAMETERS (SG90 180-DEGREE)
// ============================================================================
// Standard SG90 pulse bounds (500 - 2400 us covers full ~180 deg travel)
constexpr int   SG90_MIN_US      = 500;
constexpr int   SG90_MAX_US      = 2400;
constexpr int   ROLL_SERVO_CENTER_DEG = 90;    // Level horizon trim angle (adjust +/- a few deg if horn is slightly off)
constexpr float ROLL_AXIS_SIGN        = 1.0f; // Flip between -1.0f and +1.0f if servo tilts WITH the board instead of counteracting it
constexpr float ROLL_SERVO_GAIN       = 1.0f;  // 1.0 = 1:1 mechanical linkage ratio

// ============================================================================
// PI CONTROLLER PARAMETERS (Use ONLY when GY-521 is mounted on the camera stage)
// ============================================================================
constexpr float ROLL_KP_GAIN       = 0.85f; // Proportional gain (keep < 1.0 to avoid overshoot)
constexpr float ROLL_KI_GAIN       = 0.0f; // Integral gain (deg/s of trim per deg of error)
constexpr float ROLL_INTEGRAL_MAX  = 45.0f; // Anti-windup clamp (max degrees of integral trim)
constexpr float ROLL_ERROR_DEADBAND = 0.5f; // Prevent micro-hunting near 0 deg

float integralX = 0.0f;

Servo yawServo;
Servo pitchServo;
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

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)1);
  if (!Wire.available() || Wire.read() != 0x68) return false;

  writeReg(0x6B, 0x01); // Wake up MPU-6050, PLL X-gyro clock
  delay(50);
  writeReg(0x1A, 0x03); // ~44 Hz DLPF
  writeReg(0x1B, 0x08); // +/- 500 deg/s gyro range
  writeReg(0x1C, 0x00); // +/- 2g accel range
  return true;
}

bool readMPU6050(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)14) != 14) return false;

  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // Skip temperature
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void calibrateAndInitLevel(int samples = 400) {
  long sumGx = 0, sumGy = 0, sumGz = 0;
  float sumRoll = 0.0f, sumPitch = 0.0f, sumYaw = 0.0f;
  int16_t ax, ay, az, gx, gy, gz;

  for (int i = 0; i < samples; i++) {
    if (readMPU6050(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
      sumGy += gy;
      sumGz += gz;

      float axG = ax * ACCEL_SENSITIVITY;
      float ayG = ay * ACCEL_SENSITIVITY;
      float azG = az * ACCEL_SENSITIVITY;
      sumRoll  += atan2f(ayG, azG) * RAD_TO_DEG;
      sumPitch += atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * RAD_TO_DEG;
      sumYaw   += atan2f(ayG, axG) * RAD_TO_DEG; // Not used for control, but can be logged for reference
    }
    delay(5);
  }

  biasGx = (float)sumGx / samples;
  biasGy = (float)sumGy / samples;
  biasGz = (float)sumGz / samples;

  // Initialize complementary filter directly to starting gravity angle (no startup sweep)
  angleX = sumRoll / samples;
  angleY = sumPitch / samples;
  angleZ = sumYaw / samples;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  if (!initMPU6050()) {
    Serial.println("ERROR: GY-521 (MPU-6050) not detected on SDA=13, SCL=14.");
    while (true) { delay(500); }
  }

  // Calibrate gyro bias and initial gravity tilt BEFORE attaching servo PWM
  calibrateAndInitLevel();

  ESP32PWM::allocateTimer(1);
  yawServo.setPeriodHertz(50);
  // pitchServo.setPeriodHertz(50);
  // yawServo.setPeriodHertz(50);
  yawServo.attach(PIN_SERVO, SG90_MIN_US, SG90_MAX_US);
  yawServo.write(ROLL_SERVO_CENTER_DEG);

  lastSampleMicros = micros();
}

void loop() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastSampleMicros) * 1e-6f;

  // Run control loop at ~200 Hz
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

      float axG = rawAx * ACCEL_SENSITIVITY;
      float ayG = rawAy * ACCEL_SENSITIVITY;
      float azG = rawAz * ACCEL_SENSITIVITY;

      float accelRoll  = atan2f(ayG, azG) * RAD_TO_DEG;
      float accelPitch = atan2f(-axG, sqrtf(ayG * ayG + azG * azG)) * RAD_TO_DEG;
      float accelYaw   = atan2f(ayG, axG) * RAD_TO_DEG; // Not used for control, but can be logged for reference

      // Complementary filter for drift-free X-axis (Roll)
      angleX = COMP_FILTER_ALPHA * (angleX + rateX * dt) + (1.0f - COMP_FILTER_ALPHA) * accelRoll;
      angleY = COMP_FILTER_ALPHA * (angleY + rateY * dt) + (1.0f - COMP_FILTER_ALPHA) * accelPitch;
      angleZ = COMP_FILTER_ALPHA * (angleZ + rateZ * dt) + (1.0f - COMP_FILTER_ALPHA) * accelRoll;

      float errorX = 0.0f - angleX; // Target is 0.0 deg (level horizon)

      if (fabs(errorX) > ROLL_ERROR_DEADBAND) {
        integralX += errorX * dt;
        integralX = constrain(integralX, -ROLL_INTEGRAL_MAX, ROLL_INTEGRAL_MAX);
      }

      // Control output: center trim + proportional + integral correction
      float targetDeg = ROLL_SERVO_CENTER_DEG + ROLL_AXIS_SIGN * (ROLL_KP_GAIN * errorX + ROLL_KI_GAIN * integralX);
      int cmdDeg = constrain((int)roundf(targetDeg), 10, 170);
      yawServo.write(cmdDeg);

      // Stream X-axis angle and servo command to Teleplot at 20 Hz
      if (millis() - lastPrintMillis >= 50) {
        lastPrintMillis = millis();
        Serial.printf(">Roll_X:%.2f\n>Servo_deg:%d\n", angleX, targetDeg);
      }
    }
  }
}