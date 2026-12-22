// Gateway: turns motion packets from the wearable into gestures and publishes them over MQTT.
// Core 0 handles the network and fills a rolling window; core 1 runs the gesture model.

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <IoT_project_inferencing.h>

#include "secrets.h"

const int MQTT_PORT = 8883;

// MQTT topics for your gestures
const char* TOPIC_TOGGLE_LIGHT = "home/room1/toggle_light";
const char* TOPIC_TV_TOGGLE     = "home/room1/tv_toggle";
const char* TOPIC_EXTRA         = "home/room1/extra";
const char* TOPIC_EMERGENCY     = "home/room1/emergency";
const char* TOPIC_STATUS        = "home/room1/status";

// UDP settings
#define UDP_PORT 4210

// Gesture confirmation tuning
#define CONFIDENCE_THRESHOLD  0.70f

// Consecutive matching predictions needed to accept a gesture
#define CONFIRM_THRESHOLD     2

// Time between inferences
#define STRIDE_MS             2000U

// Task / core assignment
#define CORE_WIFI       0
#define CORE_INFERENCE  1
#define STACK_WIFI      8192   // a TLS reconnect needs the room
#define STACK_INFERENCE 32768

// Model dimensions
#define N_SAMPLES  EI_CLASSIFIER_RAW_SAMPLE_COUNT
#define N_AXES     EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME
#define WINDOW_SIZE (N_SAMPLES * N_AXES)

// Fallback sample interval if the generated header does not define it
#ifndef EI_CLASSIFIER_INTERVAL_MS
#define EI_CLASSIFIER_INTERVAL_MS (1000.0f / 60.0f)
#endif

// Convert stride milliseconds into number of samples
static const uint16_t STRIDE_SAMPLES =
    (uint16_t)((float)STRIDE_MS / (float)EI_CLASSIFIER_INTERVAL_MS + 0.5f);

// Global objects
WiFiUDP          udp;
WiFiClientSecure secureClient;
PubSubClient     mqttClient(secureClient);

// Circular buffer for the latest IMU window
static float         circ_buf[WINDOW_SIZE] = {0};
static volatile int   head          = 0;
static volatile int   total_written  = 0;
static float         ei_flat[WINDOW_SIZE];

// FreeRTOS objects
static SemaphoreHandle_t buf_mutex;
static TaskHandle_t      inference_task;
static QueueHandle_t     gesture_queue;   // label indexes accepted by core 1, published by core 0

// Sample counter used to decide when to trigger inference
static uint16_t samples_since_last_inference = 0;

// Repetition tracking
static int      last_label_idx = -1;
static uint8_t  repeat_count    = 0;
static bool     gesture_completed = false;

// IMU packet layout
// Must match the sender exactly
struct ImuPacket {
  float lx, ly, lz;
  float gx, gy, gz;
};

// Edge Impulse callback
// This gives the classifier access to the flattened window
int get_signal_data(size_t offset, size_t length, float *out_ptr) {
  memcpy(out_ptr, ei_flat + offset, length * sizeof(float));
  return EIDSP_OK;
}

// Copy the circular buffer into a linear array in time order
void flatten_circular_buffer(int snap_head) {
  int part1 = WINDOW_SIZE - snap_head;
  memcpy(ei_flat, circ_buf + snap_head, part1 * sizeof(float));
  memcpy(ei_flat + part1, circ_buf, snap_head * sizeof(float));
}

// Store one IMU sample in the circular buffer
// Each sample contains 6 floats: 3 accel + 3 gyro
void push_sample_unsafe(const ImuPacket &pkt) {
  circ_buf[head + 0] = pkt.lx;
  circ_buf[head + 1] = pkt.ly;
  circ_buf[head + 2] = pkt.lz;
  circ_buf[head + 3] = pkt.gx;
  circ_buf[head + 4] = pkt.gy;
  circ_buf[head + 5] = pkt.gz;

  head = (head + N_AXES) % WINDOW_SIZE;
  total_written += N_AXES;
}

// Connect to MQTT broker
void connectMQTT() {
  while (!mqttClient.connected()) {
    Serial.print("[MQTT] Connecting...");

    String clientId = "ESP32S3_GW_" + String(random(0xffff), HEX);

    if (mqttClient.connect(clientId.c_str(), MQTT_USERNAME, MQTT_PASSWORD)) {
      Serial.println(" connected!");
      mqttClient.publish(TOPIC_STATUS,
                         "{\"device\":\"gateway\",\"status\":\"online\"}",
                         true);
    } else {
      Serial.printf(" failed rc=%d - retry in 3s\n", mqttClient.state());
      delay(3000);
    }
  }
}

// Map model labels to MQTT topics
const char* gestureToTopic(const char* label) {
  if (strcmp(label, "toggle_light") == 0) return TOPIC_TOGGLE_LIGHT;
  if (strcmp(label, "tv_toggle")    == 0) return TOPIC_TV_TOGGLE;
  if (strcmp(label, "extra")        == 0) return TOPIC_EXTRA;
  if (strcmp(label, "emergency")    == 0) return TOPIC_EMERGENCY;
  return nullptr;
}

// Publishes a gesture. Only core 0 may call this: PubSubClient is not thread-safe.
void publishGesture(size_t label_idx) {
  const char* label = ei_classifier_inferencing_categories[label_idx];
  const char* topic = gestureToTopic(label);
  if (topic == nullptr) {
    Serial.printf(">>> Unmapped label: %s\n", label);
    return;
  }

  String payload = "{\"gesture\":\"" + String(label) + "\"}";
  if (mqttClient.publish(topic, payload.c_str())) {
    Serial.printf(">>> PUBLISHED: %s -> %s\n", topic, payload.c_str());
  } else {
    Serial.printf(">>> PUBLISH FAILED for topic: %s\n", topic);
  }
}

// Core 0 task: receive UDP packets and fill the buffer
// Also decides when enough new samples have arrived to run inference
void wifiTask(void *pvParameters) {
  Serial.println("[Core0] WiFi/UDP task started");

  while (true) {
    if (!mqttClient.connected()) connectMQTT();
    mqttClient.loop();

    size_t gesture;
    while (xQueueReceive(gesture_queue, &gesture, 0) == pdTRUE) {
      publishGesture(gesture);
    }

    while (true) {
      int packetSize = udp.parsePacket();
      if (packetSize == 0) break;

      if (packetSize == sizeof(ImuPacket)) {
        ImuPacket pkt;
        udp.read((char*)&pkt, sizeof(ImuPacket));

        // Write the new sample into the circular buffer safely
        xSemaphoreTake(buf_mutex, portMAX_DELAY);
        push_sample_unsafe(pkt);
        int snap_written = total_written;
        int snap_head    = head;
        xSemaphoreGive(buf_mutex);

        // Count how many new samples have arrived since last inference
        samples_since_last_inference++;

        // Trigger inference once the stride size is reached
        if (samples_since_last_inference >= STRIDE_SAMPLES) {
          samples_since_last_inference = 0;

          // Do not run inference until the buffer has one full model window
          if (snap_written >= WINDOW_SIZE) {
            xSemaphoreTake(buf_mutex, portMAX_DELAY);
            flatten_circular_buffer(snap_head);
            xSemaphoreGive(buf_mutex);

            // Wake the inference task
            xTaskNotifyGive(inference_task);
          } else {
            Serial.printf("[Core0] Filling... %.0f%%\n",
                          100.0f * snap_written / WINDOW_SIZE);
          }
        }
      } else {
        // Discard malformed packets
        udp.flush();
        Serial.printf("[Core0] Bad packet: %d bytes (expected %d)\n",
                      packetSize, (int)sizeof(ImuPacket));
      }
    }

    vTaskDelay(1);
  }
}

// Core 1 task: run the model and interpret the result
// Repetition count keeps increasing for the same label.
// CONFIRM_THRESHOLD means "gesture complete at this count".
void inferenceTask(void *pvParameters) {
  Serial.println("[Core1] Inference task started");

  while (true) {
    // Wait until Core 0 notifies that a new inference window is ready
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    // Build the Edge Impulse signal object
    signal_t signal;
    signal.total_length = WINDOW_SIZE;
    signal.get_data     = &get_signal_data;

    // Run the classifier
    ei_impulse_result_t result = {};
    uint32_t t0 = millis();
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
    unsigned long inf_ms = millis() - t0;

    if (err != EI_IMPULSE_OK) {
      Serial.printf("[Core1][EI] Error: %d\n", err);
      continue;
    }

    // Find the label with the highest probability
    float  best_val = 0.0f;
    size_t best_idx = 0;

    for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      if (result.classification[i].value > best_val) {
        best_val = result.classification[i].value;
        best_idx = i;
      }
    }

    const char* label = result.classification[best_idx].label;
    bool is_idle      = (strcmp(label, "idle") == 0);
    bool is_confident = (best_val >= CONFIDENCE_THRESHOLD);

    // Print all class scores
    Serial.printf("[Core1][EI] (%lums) ", inf_ms);
    for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      Serial.printf("%s:%.2f  ",
                    result.classification[i].label,
                    result.classification[i].value);
    }

    // If the prediction is confident and not idle, count repeated hits
    if (is_confident && !is_idle) {
      // Same label as last time -> keep increasing the counter
      if ((int)best_idx == last_label_idx) {
        repeat_count++;
      } else {
        // New label -> start counting from 1
        last_label_idx = (int)best_idx;
        repeat_count = 1;
        gesture_completed = false;
      }

      Serial.printf("\n    [%s] repeat count = %u\n",
                    label,
                    repeat_count);

      // If we have reached the chosen threshold once, treat the gesture as complete
      if (!gesture_completed && repeat_count >= CONFIRM_THRESHOLD) {
        gesture_completed = true;

        Serial.printf(">>> GESTURE COMPLETE: %s (count = %u)\n",
                      label,
                      repeat_count);

        xQueueSend(gesture_queue, &best_idx, 0);
      }
    } else {
      // Idle or weak prediction resets the repetition tracking
      last_label_idx = -1;
      repeat_count = 0;
      gesture_completed = false;

      if (is_idle) {
        Serial.println("\n    [idle - no action]");
      } else {
        Serial.printf("\n    (%.0f%% %s - below threshold)\n",
                      best_val * 100.0f, label);
      }
    }
  }
}

// Connect to Wi-Fi
void connectWiFi() {
  Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  uint8_t attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts++ < 30) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    esp_wifi_set_ps(WIFI_PS_NONE);
    Serial.printf("\n[WiFi] IP: %s  (power save OFF)\n",
                  WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WiFi] Failed - restarting");
    ESP.restart();
  }
}

// Setup
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("\n=== ESP32-S3 Gateway ===");
  Serial.printf("    Axes   : %d  (lx ly lz gx gy gz)\n", N_AXES);
  Serial.printf("    Window : %d samples x %d axes = %d floats\n",
                N_SAMPLES, N_AXES, WINDOW_SIZE);
  Serial.printf("    Stride : %u samples ~ %.0f ms\n",
                STRIDE_SAMPLES,
                (float)STRIDE_SAMPLES * EI_CLASSIFIER_INTERVAL_MS);
  Serial.printf("    Confirm: %d repeats until gesture complete\n\n", CONFIRM_THRESHOLD);

  connectWiFi();

  // MQTT setup
  secureClient.setInsecure();
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setBufferSize(512);
  connectMQTT();

  // UDP setup
  udp.begin(UDP_PORT);

  // Shared between the two tasks
  buf_mutex = xSemaphoreCreateMutex();
  gesture_queue = xQueueCreate(4, sizeof(size_t));

  // Start inference task on Core 1
  xTaskCreatePinnedToCore(
    inferenceTask, "InferenceTask",
    STACK_INFERENCE, NULL, 2, &inference_task, CORE_INFERENCE
  );

  // Start Wi-Fi / UDP task on Core 0
  xTaskCreatePinnedToCore(
    wifiTask, "WiFiTask",
    STACK_WIFI, NULL, 1, NULL, CORE_WIFI
  );

  Serial.println("[Setup] Tasks launched\n");
}

// Main loop does nothing because FreeRTOS tasks do the work
void loop() {
  vTaskDelay(portMAX_DELAY);
}
