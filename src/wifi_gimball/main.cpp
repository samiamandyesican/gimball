#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>

// ============================================================================
// WI-FI SOFTAP & UDP CONFIGURATION
// ============================================================================
const char* AP_SSID = "ESP32-Gimbal";
const char* AP_PASS = "gimbal1234";
constexpr uint16_t ESP_PORT = 4211;
int lastCmdDeg = 90;

WiFiUDP udp;
char rxBuffer[128];

IPAddress pcIP(192, 168, 4, 2);
uint16_t  pcPort = 0;
bool      clientConnected = false;

// ============================================================================
// HARDWARE PINS & SENSOR CONSTANTS
// ============================================================================
constexpr int PIN_I2C_SDA = 13;
constexpr int PIN_I2C_SCL = 14;
constexpr int PIN_SERVO_ROLL = 12;
constexpr int PIN_SERVO_PITCH = 15;
constexpr int PIN_SERVO_YAW  = 2;

constexpr uint8_t MPU6050_ADDR    = 0x68;
constexpr float ACCEL_SENSITIVITY = 1.0f / 16384.0f;

Servo yawServo;
Servo pitchServo;
Servo rollServo;

// Persistent commanded angles (initialized to neutral; act as fallback)
int lastYawDeg   = 90;
int lastPitchDeg = 90;
int lastRollDeg  = 90;

bool sensorReady = false;

constexpr int SERVO_MIN_US  = 500;
constexpr int SERVO_MAX_US  = 2400;
constexpr float SERVO_MIN_DEG = 10.0f;
constexpr float SERVO_MAX_DEG = 170.0f;

void writeServoDeg(Servo &servo, float deg) {
  float clamped = constrain(deg, SERVO_MIN_DEG, SERVO_MAX_DEG);
  int pulseUs = (int)roundf(SERVO_MIN_US + (clamped / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
  servo.writeMicroseconds(pulseUs);
}

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool initMPU6050() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000); // 100 kHz for reliable breadboard I2C
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)1);

  uint8_t who = Wire.read(); if (who == 0x00 || who == 0xFF) return false;

  writeReg(0x6B, 0x01); // Wake up
  delay(50);
  writeReg(0x1A, 0x03); // ~44 Hz DLPF
  writeReg(0x1C, 0x00); // +/- 2g accelerometer range
  return true;
}

// Registers 0x1B = GYRO_CONFIG (0x00 -> +/- 250 deg/s, 131.0 LSB/(deg/s))
constexpr float GYRO_SENSITIVITY = 1.0f / 131.0f;

bool readIMU(float &gx, float &gy, float &gz, float &wx, float &wy, float &wz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B); // Start at ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)14) != 14) return false;

  int16_t rawAx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAz = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // Skip 2 temperature bytes (0x41-0x42)
  int16_t rawWx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawWy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawWz = (int16_t)((Wire.read() << 8) | Wire.read());

  float ax = rawAx * ACCEL_SENSITIVITY;
  float ay = rawAy * ACCEL_SENSITIVITY;
  float az = rawAz * ACCEL_SENSITIVITY;
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  if (mag <= 0.001f) return false;

  gx = ax / mag;
  gy = ay / mag;
  gz = az / mag;

  // Angular rates in deg/s
  wx = rawWx * GYRO_SENSITIVITY;
  wy = rawWy * GYRO_SENSITIVITY;
  wz = rawWz * GYRO_SENSITIVITY;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(ESP_PORT);
  Serial.print("SoftAP ready at: ");
  Serial.println(WiFi.softAPIP());

  // Allocate distinct PWM timers and pre-load 90 deg neutral before attaching
  // ESP32PWM::allocateTimer(0);
  // ESP32PWM::allocateTimer(1);
  // ESP32PWM::allocateTimer(2);

  yawServo.setPeriodHertz(50);
  writeServoDeg(yawServo, lastYawDeg);
  yawServo.attach(PIN_SERVO_YAW, 500, 2400);

  pitchServo.setPeriodHertz(50);
  writeServoDeg(pitchServo, lastPitchDeg);
  pitchServo.attach(PIN_SERVO_PITCH, 500, 2400);

  rollServo.setPeriodHertz(50);
  writeServoDeg(rollServo, lastRollDeg);
  rollServo.attach(PIN_SERVO_ROLL, 500, 2400);

  sensorReady = initMPU6050();
  if (!sensorReady) {
    Serial.println("ERROR: GY-521 not detected on SDA=13, SCL=14 at boot; will retry in loop.");
    while (true) { delay(500); }
  }
}

void loop() {
  static unsigned long lastTxMicros = 0;
  unsigned long nowMicros = micros();

  // 1. Receive and parse joint command from Python
  // Drain all queued UDP packets and apply only the newest command
  int packetSize = 0;
  bool gotNewCmd = false;
  float cmdYaw = 0.0f, cmdPitch = 0.0f, cmdRoll = 0.0f;

  while ((packetSize = udp.parsePacket()) > 0) {
    pcIP = udp.remoteIP();
    pcPort = udp.remotePort();
    clientConnected = true;

    int len = udp.read(rxBuffer, sizeof(rxBuffer) - 1);
    if (len > 0) {
      rxBuffer[len] = '\0';
      float y, p, r;

      // Only update joint targets if all 3 angles parse cleanly;
      // otherwise lastYawDeg, lastPitchDeg, and lastRollDeg remain unchanged.
      if (sscanf(rxBuffer, "%f,%f,%f", &y, &p, &r) == 3) {
        cmdYaw = y;
        cmdPitch = p;
        cmdRoll = r;
        gotNewCmd = true;

      }
    }

    if (gotNewCmd) {
      float newYaw   = constrain(cmdYaw,   SERVO_MIN_DEG, SERVO_MAX_DEG);
      float newPitch = constrain(cmdPitch, SERVO_MIN_DEG, SERVO_MAX_DEG);
      float newRoll  = constrain(cmdRoll,  SERVO_MIN_DEG, SERVO_MAX_DEG);

      if (fabsf(newYaw - lastYawDeg) > 0.05f) {
        lastYawDeg = newYaw;
        writeServoDeg(yawServo, lastYawDeg);
      }
      if (fabsf(newPitch - lastPitchDeg) > 0.05f) {
        lastPitchDeg = newPitch;
        writeServoDeg(pitchServo, lastPitchDeg);
      }
      if (fabsf(newRoll - lastRollDeg) > 0.05f) {
        lastRollDeg = newRoll;
        writeServoDeg(rollServo, lastRollDeg);
      }
    }
  }

  // 2. Stream gravity vector + last parsed command back to Python at 100 Hz
  if (clientConnected && (nowMicros - lastTxMicros >= 10000)) {
    lastTxMicros = nowMicros;
    float gx, gy, gz, wx, wy, wz;

    udp.beginPacket(pcIP, pcPort);
    if (!sensorReady) {
      sensorReady = initMPU6050();
      udp.print("ERR_INIT");
    } else if (readIMU(gx, gy, gz, wx, wy, wz)) {
      udp.printf("%.4f,%.4f,%.4f,%.2f,%.2f,%.2f", gx, gy, gz, wx, wy, wz);
    } else {
      sensorReady = false;
      udp.print("ERR_I2C");
    }
    udp.endPacket();
  }
}
