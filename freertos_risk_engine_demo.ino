/*
  =====================================================================
  ESP32 FreeRTOS DEMO - Landslide risk engine as RTOS tasks
  =====================================================================
  A half-day, interview-ready FreeRTOS build for your ESP32 that runs
  YOUR project's real 7-factor risk engine inside proper RTOS tasks.

  What it demonstrates (the exact RTOS vocabulary interviewers ask):
    - Tasks with priorities        (sensor 2, risk 3, console 1)
    - A queue as the thread-safe handoff between tasks
    - A mutex protecting a shared resource (the Serial port)
    - Core pinning                  (all app tasks on core 1; the
                                     ESP32 Arduino core runs Wi-Fi/BT
                                     on core 0, so this keeps your
                                     timing off the network core)
    - Watchdog-safe timing          (vTaskDelay, never busy-wait)

  Hardware: ESP32 + MPU6050 only - the SAME 4 wires as your working
  demo (VCC->3V3, GND, SDA->GPIO21, SCL->GPIO22). No new parts.

  How it works:
    sensorTask  reads tilt from the MPU6050 every 500 ms (direct
                register access - no Adafruit library, same as your
                verified DIRECT sketch) and pushes each reading into
                a queue.
    cmdTask     reads lines you type in the Serial Monitor and updates
                the six non-tilt risk inputs (they default to safe
                values; you inject demo values by hand).
    riskTask    pulls each tilt reading off the queue, runs the exact
                risk formula from your project firmware, and prints
                the result - plus publishes risk_index/alert to
                Ubidots if you fill in the credentials below.

  Board  : ESP32 Dev Module (30-pin WROOM-32, CP2102)
  Serial : 115200 baud

  LIBRARIES: PubSubClient (already installed - used by your MPU6050
  demo; required to compile even in offline mode). FreeRTOS is part
  of the ESP32 core - nothing new to install.

  COMPILE STATUS (2026-10-24): builds clean on ESP32 Arduino core
  3.3.12 (verified with a real toolchain, not just a syntax check).
  Not yet run on hardware - first upload is its hardware test.
  =====================================================================
*/

#include <WiFi.h>
#include <Wire.h>
#include <PubSubClient.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// =================== YOUR DETAILS (optional) ===================
// Leave the placeholders and the demo runs fully offline on Serial.
// Fill in the same 3 lines from your DIRECT sketch to also publish
// risk_index + alert to Ubidots (device landslide-node-1).
const char WIFI_SSID[]     = "YOUR_WIFI_NAME";
const char WIFI_PASSWORD[] = "YOUR_WIFI_PASSWORD";
const char UBIDOTS_TOKEN[] = "YOUR_UBIDOTS_TOKEN";
// ================================================================

const char   MQTT_BROKER[]  = "industrial.api.ubidots.com";
const uint16_t MQTT_PORT    = 1883;
const char   DEVICE_LABEL[] = "landslide-node-1";

constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;

// MPU6050 registers (direct access - identical to the verified demo)
constexpr uint8_t MPU_ADDR       = 0x68;
constexpr uint8_t REG_ACCEL_XOUT = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_WHO_AM_I   = 0x75;

// ---------- FreeRTOS objects ----------
struct SensorReading {
  float    tiltX;
  float    tiltY;
  uint32_t tick;          // xTaskGetTickCount() at sample time
};

// Six risk inputs that have no live sensor in this demo.
// They default to SAFE values; you inject demo values over Serial.
struct DemoInputs {
  float soilPct;        // safe < 45
  float vibrationHits;  // safe = 0
  float displMm;        // safe < 2
  float humidityPct;    // safe < 70
  float pressDropHpa;   // safe < 1
  float tempC;          // safe < 35
};

static QueueHandle_t     sensorQueue = nullptr;
static SemaphoreHandle_t serialMutex = nullptr;
static SemaphoreHandle_t inputsMutex = nullptr;
static DemoInputs        demoInputs  = {30.0f, 0.0f, 0.0f, 60.0f, 0.0f, 28.0f};

static TaskHandle_t sensorTaskHandle = nullptr;
static TaskHandle_t riskTaskHandle   = nullptr;
static TaskHandle_t cmdTaskHandle    = nullptr;

static WiFiClient   wifiClient;
static PubSubClient mqttClient(wifiClient);
static bool         mqttEnabled  = false;
static float        lastRisk     = 0.0f;
static uint32_t     lastPublishMs = 0;

// ---------- Serial helper (mutex-guarded) ----------
void safePrintf(const char *fmt, ...) {
  if (serialMutex == nullptr) return;
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  Serial.print(buf);
  xSemaphoreGive(serialMutex);
}

// ---------- MPU6050 (direct registers - same as verified demo) ----------
bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

uint8_t mpuReadByte(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return 0xFF;
  return Wire.read();
}

bool mpuReadAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  for (int i = 0; i < 8; i++) Wire.read();   // temp + gyro bytes, not needed
  ax = rawAx; ay = rawAy; az = rawAz;
  return true;
}

bool mpuInit() {
  uint8_t id = mpuReadByte(REG_WHO_AM_I);
  safePrintf("MPU6050 WHO_AM_I = 0x%02X\n", id);
  if (id == 0xFF) return false;
  if (!mpuWrite(REG_PWR_MGMT_1, 0x01)) return false;
  vTaskDelay(pdMS_TO_TICKS(50));
  return true;
}

// ---------- Risk engine: the project's verified 7-factor formula ----------
// risk = 100 * (0.25*S(soil) + 0.25*S(tilt) + 0.15*S(vib) + 0.20*S(disp)
//              + 0.08*S(hum) + 0.05*S(pdrop) + 0.02*S(temp))
// S(x) = (x - safe) / (danger - safe), clamped to [0, 1].
// Bands: < 40 NORMAL, 40-70 WARNING, 70+ DANGER.
static float factor(float reading, float safe, float danger) {
  float s = (reading - safe) / (danger - safe);
  if (s < 0.0f) s = 0.0f;
  if (s > 1.0f) s = 1.0f;
  return s;
}

static float computeRisk(float soil, float tiltMaxDeg, float vib,
                         float disp, float hum, float pdrop, float temp) {
  return 100.0f * (0.25f * factor(soil, 45.0f, 90.0f)
                 + 0.25f * factor(tiltMaxDeg, 3.0f, 20.0f)
                 + 0.15f * factor(vib, 0.0f, 8.0f)
                 + 0.20f * factor(disp, 2.0f, 40.0f)
                 + 0.08f * factor(hum, 70.0f, 100.0f)
                 + 0.05f * factor(pdrop, 1.0f, 12.0f)
                 + 0.02f * factor(temp, 35.0f, 50.0f));
}

static const char *bandName(float risk) {
  if (risk >= 70.0f) return "DANGER";
  if (risk >= 40.0f) return "WARNING";
  return "NORMAL";
}

// ---------- Task 1: sensor sampling (core 1, priority 2) ----------
void sensorTask(void *param) {
  (void)param;
  safePrintf("[sensorTask] running on core %d\n", xPortGetCoreID());
  for (;;) {
    float ax, ay, az;
    if (mpuReadAccel(ax, ay, az)) {
      SensorReading r;
      r.tiltX = atan2f(ay, sqrtf(ax * ax + az * az)) * 180.0f / (float)M_PI;
      r.tiltY = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / (float)M_PI;
      r.tick  = xTaskGetTickCount();
      // 0-tick wait: never block the sampler; drop if the consumer lags.
      xQueueSend(sensorQueue, &r, 0);
    } else {
      safePrintf("[sensorTask] read failed - skipping sample\n");
    }
    vTaskDelay(pdMS_TO_TICKS(500));   // watchdog-safe: yields the CPU
  }
}

// ---------- Task 3: console commands (core 1, priority 1) ----------
void printHelp() {
  safePrintf("\nCommands (type + Enter):\n"
             "  soil <%%>  vib <hits>  disp <mm>  hum <%%>  pdp <hPa>  temp <C>\n"
             "  show    - current inputs, last risk, task stack headroom\n"
             "  reset   - back to safe defaults\n"
             "  help    - this list\n\n");
}

void cmdTask(void *param) {
  (void)param;
  safePrintf("[cmdTask] running on core %d\n", xPortGetCoreID());
  printHelp();
  for (;;) {
    if (Serial.available()) {
      String line = Serial.readStringUntil('\n');
      line.trim();
      if (line.length() == 0) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }

      int sp = line.indexOf(' ');
      String cmd = (sp < 0) ? line : line.substring(0, sp);
      float val = (sp < 0) ? 0 : line.substring(sp + 1).toFloat();
      cmd.toLowerCase();

      bool known = true;
      xSemaphoreTake(inputsMutex, portMAX_DELAY);
      if      (cmd == "soil") demoInputs.soilPct       = val;
      else if (cmd == "vib")  demoInputs.vibrationHits = val;
      else if (cmd == "disp") demoInputs.displMm       = val;
      else if (cmd == "hum")  demoInputs.humidityPct   = val;
      else if (cmd == "pdp")  demoInputs.pressDropHpa  = val;
      else if (cmd == "temp") demoInputs.tempC         = val;
      else if (cmd == "reset") demoInputs = {30.0f, 0.0f, 0.0f, 60.0f, 0.0f, 28.0f};
      else known = false;
      xSemaphoreGive(inputsMutex);

      if (cmd == "show") {
        xSemaphoreTake(inputsMutex, portMAX_DELAY);
        DemoInputs d = demoInputs;
        xSemaphoreGive(inputsMutex);
        safePrintf("inputs: soil=%.0f%% vib=%.0f disp=%.0fmm hum=%.0f%% pdp=%.0fhPa temp=%.0fC | last risk=%.1f %s\n",
                   d.soilPct, d.vibrationHits, d.displMm, d.humidityPct,
                   d.pressDropHpa, d.tempC, lastRisk, bandName(lastRisk));
        safePrintf("stack headroom (words): sensor=%u risk=%u cmd=%u\n",
                   uxTaskGetStackHighWaterMark(sensorTaskHandle),
                   uxTaskGetStackHighWaterMark(riskTaskHandle),
                   uxTaskGetStackHighWaterMark(cmdTaskHandle));
      } else if (cmd == "help") {
        printHelp();
      } else if (known) {
        safePrintf("ok: %s = %.2f\n", cmd.c_str(), val);
      } else {
        safePrintf("unknown command '%s' - type help\n", cmd.c_str());
      }
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ---------- Task 2: risk engine + publish (core 1, priority 3) ----------
void maintainMqtt() {
  if (!mqttEnabled) return;
  if (WiFi.status() != WL_CONNECTED || mqttClient.connected()) return;
  static uint32_t lastAttempt = 0;
  if (millis() - lastAttempt < 5000) return;
  lastAttempt = millis();
  String clientId = "landslide-rtos-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  if (mqttClient.connect(clientId.c_str(), UBIDOTS_TOKEN, "")) {
    safePrintf("[riskTask] Ubidots MQTT connected\n");
  }
}

void riskTask(void *param) {
  (void)param;
  safePrintf("[riskTask] running on core %d\n", xPortGetCoreID());
  SensorReading r;
  for (;;) {
    // Block until the sensor task delivers a sample: the queue IS the sync.
    if (xQueueReceive(sensorQueue, &r, portMAX_DELAY) == pdTRUE) {
      float tiltMax = fabsf(r.tiltX) > fabsf(r.tiltY) ? fabsf(r.tiltX) : fabsf(r.tiltY);

      xSemaphoreTake(inputsMutex, portMAX_DELAY);
      DemoInputs d = demoInputs;   // snapshot under the mutex - no torn reads
      xSemaphoreGive(inputsMutex);

      lastRisk = computeRisk(d.soilPct, tiltMax, d.vibrationHits,
                             d.displMm, d.humidityPct, d.pressDropHpa, d.tempC);
      const char *band = bandName(lastRisk);
      safePrintf("[risk] tilt %6.2f/%6.2f deg -> risk %5.1f  [%s]\n",
                 r.tiltX, r.tiltY, lastRisk, band);

      if (mqttEnabled) {
        maintainMqtt();
        if (mqttClient.connected()) mqttClient.loop();
        if (millis() - lastPublishMs >= 2000) {
          lastPublishMs = millis();
          char topic[64], payload[128];
          snprintf(topic, sizeof(topic), "/v1.6/devices/%s", DEVICE_LABEL);
          snprintf(payload, sizeof(payload),
                   "{\"tilt_x\":%.2f,\"tilt_y\":%.2f,\"risk_index\":%.1f,\"alert\":%d}",
                   r.tiltX, r.tiltY, lastRisk, lastRisk >= 70.0f ? 1 : 0);
          mqttClient.publish(topic, payload);
        }
      }
    }
  }
}

// ---------- setup: build the RTOS objects, then start the tasks ----------
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  delay(300);
  Serial.println();
  Serial.println("=== ESP32 FreeRTOS demo: landslide risk engine ===");

  // Create the RTOS primitives first: mpuInit() already logs via safePrintf.
  sensorQueue = xQueueCreate(8, sizeof(SensorReading));
  serialMutex = xSemaphoreCreateMutex();
  inputsMutex = xSemaphoreCreateMutex();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  if (!mpuInit()) {
    Serial.println("MPU6050: not found at 0x68 - check the 4 wires.");
    while (true) delay(1000);   // halt before tasks are created
  }
  Serial.println("MPU6050: ready");

  mqttEnabled = String(UBIDOTS_TOKEN) != "YOUR_UBIDOTS_TOKEN";
  if (mqttEnabled) {
    Serial.printf("Connecting to Wi-Fi \"%s\" ...\n", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
      delay(500);
      Serial.print('.');
    }
    Serial.println(WiFi.status() == WL_CONNECTED ? "\nWi-Fi connected." : "\nWi-Fi FAILED - continuing offline.");
    mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
    mqttClient.setBufferSize(512);
  } else {
    Serial.println("Wi-Fi/MQTT skipped (credential placeholders) - Serial-only mode.");
  }

  // Core 1 for all app tasks: the ESP32 Arduino core keeps Wi-Fi/BT on core 0.
  xTaskCreatePinnedToCore(sensorTask, "sensor", 4096, nullptr, 2, &sensorTaskHandle, 1);
  xTaskCreatePinnedToCore(riskTask,   "risk",   4096, nullptr, 3, &riskTaskHandle,   1);
  xTaskCreatePinnedToCore(cmdTask,    "cmd",    4096, nullptr, 1, &cmdTaskHandle,    1);

  Serial.println("Tasks created. Tilt the board, or type 'help'.");
}

void loop() {
  // Everything runs in FreeRTOS tasks; the Arduino loop task just idles.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
