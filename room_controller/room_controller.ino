// Room controller: subscribes to gesture commands over MQTT and shows each one as an LED color.

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Adafruit_NeoPixel.h>

#include "secrets.h"

const int MQTT_PORT = 8883;

// Topics to subscribe
const char* TOPIC_TOGGLE_LIGHT = "home/room1/toggle_light";
const char* TOPIC_TV_TOGGLE    = "home/room1/tv_toggle";
const char* TOPIC_EXTRA        = "home/room1/extra";
const char* TOPIC_EMERGENCY    = "home/room1/emergency";

// On-board RGB LED (GPIO 38 or 48, depending on the board version)
#define RGB_PIN        38
#define RGB_COUNT      1
#define LED_BRIGHTNESS 50    // 0-255, keep low to avoid blinding

Adafruit_NeoPixel rgb(RGB_COUNT, RGB_PIN, NEO_GRB + NEO_KHZ800);

// LED color helper
void setRGB(uint8_t r, uint8_t g, uint8_t b) {
  rgb.setPixelColor(0, rgb.Color(r, g, b));
  rgb.show();
}

// Flash the LED to confirm receipt, then hold the color
void flashAndHold(uint8_t r, uint8_t g, uint8_t b) {
  // 3 quick flashes
  for (int i = 0; i < 3; i++) {
    setRGB(r, g, b);  delay(120);
    setRGB(0, 0, 0);  delay(80);
  }
  // Hold color for 2 seconds
  setRGB(r, g, b);
  delay(2000);
  // Return to off
  setRGB(0, 0, 0);
}

WiFiClientSecure secureClient;
PubSubClient     mqttClient(secureClient);

// MQTT callback - fires on every received message
void onMessage(char* topic, byte* payload, unsigned int length) {
  // Convert payload to string for printing
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];

  Serial.println("──────────────────────────────────");
  Serial.printf("[MQTT] Topic  : %s\n", topic);
  Serial.printf("[MQTT] Payload: %s\n", msg.c_str());

  // Match topic -> action
  if (strcmp(topic, TOPIC_TOGGLE_LIGHT) == 0) {
    Serial.println("[ACT]  toggle_light -> LED WHITE");
    flashAndHold(255, 255, 255);   // WHITE

  } else if (strcmp(topic, TOPIC_TV_TOGGLE) == 0) {
    Serial.println("[ACT]  tv_toggle -> LED BLUE");
    flashAndHold(0, 0, 255);       // BLUE

  } else if (strcmp(topic, TOPIC_EXTRA) == 0) {
    Serial.println("[ACT]  extra -> LED YELLOW");
    flashAndHold(255, 255, 0);     // YELLOW

  } else if (strcmp(topic, TOPIC_EMERGENCY) == 0) {
    Serial.println("[ACT]  emergency -> LED RED");
    flashAndHold(255, 0, 0);       // RED

  } else {
    Serial.println("[ACT]  Unknown topic - no action");
  }

  Serial.println("──────────────────────────────────\n");
}

// Wi-Fi connection
void connectWiFi() {
  Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint8_t attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts++ < 30) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] Connected! IP: %s\n",
                  WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WiFi] Failed - restarting");
    ESP.restart();
  }
}

// MQTT connection
void connectMQTT() {
  while (!mqttClient.connected()) {
    Serial.print("[MQTT] Connecting...");
    String clientId = "ESP32S3_Room_" + String(random(0xffff), HEX);

    if (mqttClient.connect(clientId.c_str(), MQTT_USERNAME, MQTT_PASSWORD)) {
      Serial.println(" connected!");

      // Subscribe to all gesture topics
      mqttClient.subscribe(TOPIC_TOGGLE_LIGHT);
      mqttClient.subscribe(TOPIC_TV_TOGGLE);
      mqttClient.subscribe(TOPIC_EXTRA);
      mqttClient.subscribe(TOPIC_EMERGENCY);

      Serial.println("[MQTT] Subscribed to all gesture topics");
      mqttClient.publish("home/room1/status",
                         "{\"device\":\"room-controller\",\"status\":\"online\"}", true);

      // Visual confirm: green flash on connect
      flashAndHold(0, 255, 0);

    } else {
      Serial.printf(" failed rc=%d - retry in 3s\n", mqttClient.state());
      setRGB(255, 0, 0);   // red while disconnected
      delay(3000);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("\n=== ESP32-S3 Room Controller ===");

  // Init RGB LED
  rgb.begin();
  rgb.setBrightness(LED_BRIGHTNESS);
  setRGB(0, 0, 0);   // start off

  connectWiFi();

  secureClient.setInsecure();   // skip TLS cert verification (testing)
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(onMessage);
  mqttClient.setBufferSize(512);

  connectMQTT();

  Serial.println("\n[Ready] Waiting for gesture commands...\n");
  Serial.println("  toggle_light -> WHITE");
  Serial.println("  tv_toggle    -> BLUE");
  Serial.println("  extra        -> YELLOW");
  Serial.println("  emergency    -> RED\n");
}

void loop() {
  // Reconnect if dropped
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Lost - reconnecting...");
    setRGB(255, 50, 0);   // orange = Wi-Fi lost
    connectWiFi();
  }

  if (!mqttClient.connected()) {
    setRGB(255, 0, 0);    // red = MQTT lost
    connectMQTT();
  }

  // Must be called regularly to process incoming messages
  mqttClient.loop();
}
