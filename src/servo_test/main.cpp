#include <Arduino.h>
#include <ESP32Servo.h>

constexpr int PIN_SERVO   = 15;
constexpr int SG90_MIN_US = 500;
constexpr int SG90_MAX_US = 2400;

Servo testServo;

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(1);
  testServo.setPeriodHertz(50);
  testServo.attach(PIN_SERVO, SG90_MIN_US, SG90_MAX_US);

  // Command exact electrical midpoint (1500 us / 90 deg)
  testServo.writeMicroseconds(1500);
  Serial.println("Servo locked at electrical neutral (1500 us / 90 deg).");
}

void loop() {
  delay(1000);
}