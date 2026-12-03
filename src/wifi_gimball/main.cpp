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
constexpr int PIN_SERVO_YAW = 15;
constexpr int PIN_SERVO_PITCH = 12;
constexpr int PIN_SERVO_ROLL  = 2;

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

bool readGravityVector(float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)6) != 6) return false;

  int16_t rawAx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAy = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rawAz = (int16_t)((Wire.read() << 8) | Wire.read());

  float ax = rawAx * ACCEL_SENSITIVITY;
  float ay = rawAy * ACCEL_SENSITIVITY;
  float az = rawAz * ACCEL_SENSITIVITY;

  float mag = sqrtf(ax * ax + ay * ay + az * az);
  if (mag > 0.001f) {
    gx = ax / mag;
    gy = ay / mag;
    gz = az / mag;
    return true;
  }
  return false;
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
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  yawServo.setPeriodHertz(50);
  yawServo.write(lastYawDeg);
  yawServo.attach(PIN_SERVO_YAW, 500, 2400);

  pitchServo.setPeriodHertz(50);
  pitchServo.write(lastPitchDeg);
  pitchServo.attach(PIN_SERVO_PITCH, 500, 2400);

  yawServo.setPeriodHertz(50);
  yawServo.write(lastRollDeg);
  yawServo.attach(PIN_SERVO_ROLL, 500, 2400);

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
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    pcIP = udp.remoteIP();
    pcPort = udp.remotePort();
    clientConnected = true;

    int len = udp.read(rxBuffer, sizeof(rxBuffer) - 1);
    if (len > 0) {
      rxBuffer[len] = '\0';
      float cmdRoll = 90.0f;
      if (sscanf(rxBuffer, "%f", &cmdRoll) == 1) {
        lastCmdDeg = constrain((int)roundf(cmdRoll), 10, 170);
        yawServo.write(lastCmdDeg);
      }
    }
  }

  // 2. Stream gravity vector + last parsed command back to Python at 100 Hz
  if (clientConnected && (nowMicros - lastTxMicros >= 10000)) {
    lastTxMicros = nowMicros;
    float gx, gy, gz;

    udp.beginPacket(pcIP, pcPort);
    if (!sensorReady) {
      sensorReady = initMPU6050();
      udp.print("ERR_INIT");
    } else if (readGravityVector(gx, gy, gz)) {
      udp.printf("%.4f,%.4f,%.4f,%d", gx, gy, gz, lastCmdDeg);
    } else {
      sensorReady = false;
      udp.print("ERR_I2C");
    }
    udp.endPacket();
  }
}
