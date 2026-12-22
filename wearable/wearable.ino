// Wearable: reads motion from a CodeCell (ESP32-C3) and streams it to the gateway.
// Each UDP packet holds 6 floats: linear acceleration and rotation rate, 60 times a second.

#include <CodeCell.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "secrets.h"

// Must match the gateway
#define UDP_PORT  4210

// Sampling
#define SAMPLE_RATE_HZ  60

// Debug: print timing every N packets
#define DEBUG_PRINT_EVERY  60

CodeCell myCodeCell;
WiFiUDP  udp;

// 6-axis packet - must match gateway exactly
struct ImuPacket {
  float lx, ly, lz;   // linear acceleration
  float gx, gy, gz;   // gyroscope
};

// Timing state
static uint32_t last_sample_us  = 0;
static uint32_t packet_count    = 0;
static uint32_t min_interval_us = UINT32_MAX;
static uint32_t max_interval_us = 0;
static uint32_t sum_interval_us = 0;
static uint32_t sum_udp_us      = 0;

// Wi-Fi
void connectWiFi() {
  Serial.printf("\n[WiFi] Connecting to %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint8_t attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts++ < 30) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] Connected! IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WiFi] Failed - restarting");
    ESP.restart();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Only init the two sensors we actually use now
  myCodeCell.Init(MOTION_LINEAR_ACC + MOTION_GYRO);

  connectWiFi();
  udp.begin(UDP_PORT);

  Serial.printf("[CodeCell] Streaming 6-axis IMU at %d Hz\n", SAMPLE_RATE_HZ);
  Serial.printf("[CodeCell] Packet size: %d bytes\n\n", (int)sizeof(ImuPacket));
}

void loop() {
  if (myCodeCell.Run(SAMPLE_RATE_HZ)) {

    uint32_t t0 = micros();

    // Track inter-sample interval
    if (last_sample_us > 0) {
      uint32_t interval = t0 - last_sample_us;
      if (interval < min_interval_us) min_interval_us = interval;
      if (interval > max_interval_us) max_interval_us = interval;
      sum_interval_us += interval;
    }
    last_sample_us = t0;

    // Read only 6 axes
    ImuPacket pkt;
    myCodeCell.Motion_LinearAccRead(pkt.lx, pkt.ly, pkt.lz);
    myCodeCell.Motion_GyroRead(pkt.gx, pkt.gy, pkt.gz);

    // Reconnect if needed
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WiFi] Lost - reconnecting...");
      connectWiFi();
    }

    // Send UDP
    uint32_t t1 = micros();
    udp.beginPacket(GATEWAY_IP, UDP_PORT);
    udp.write((const uint8_t*)&pkt, sizeof(ImuPacket));
    udp.endPacket();
    uint32_t udp_us = micros() - t1;
    sum_udp_us += udp_us;

    packet_count++;

    // Print timing summary every DEBUG_PRINT_EVERY packets
    if (packet_count % DEBUG_PRINT_EVERY == 0) {
      uint32_t avg_interval = sum_interval_us / (DEBUG_PRINT_EVERY - 1);
      uint32_t avg_udp      = sum_udp_us      /  DEBUG_PRINT_EVERY;
      float    actual_hz    = 1000000.0f / avg_interval;

      Serial.printf("[PKT #%lu] interval: avg=%luus min=%luus max=%luus -> %.1f Hz\n",
                    packet_count, avg_interval, min_interval_us, max_interval_us, actual_hz);
      Serial.printf("           UDP send: avg=%luus  last=%luus\n\n", avg_udp, udp_us);

      min_interval_us = UINT32_MAX;
      max_interval_us = 0;
      sum_interval_us = 0;
      sum_udp_us      = 0;
    }
  }
}
