#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

const char* AP_SSID = "ESP32-Gimbal";
const char* AP_PASS = "gimbal1234";
constexpr uint16_t ESP_PORT = 4211;

WiFiUDP udp;
char rxBuffer[128];

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(ESP_PORT);

  Serial.print("SoftAP IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.printf("Listening on UDP port %u...\n", ESP_PORT);
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    int len = udp.read(rxBuffer, sizeof(rxBuffer) - 1);
    if (len > 0) rxBuffer[len] = '\0';

    Serial.printf("RX from %s:%u -> %s\n",
                  udp.remoteIP().toString().c_str(),
                  udp.remotePort(),
                  rxBuffer);

    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.printf("ACK: %s", rxBuffer);
    udp.endPacket();
  }
}