// SHARE-SAFE COPY - credentials replaced with placeholders.
// Safe to forward to teammates / guide. Fill the 3 marked lines at the top before uploading.
// The working copy (with real credentials) stays private - do not forward that one.

/*
  =====================================================================
  LANDSLIDE MONITORING SYSTEM - 50% HARDWARE BUILD (v2)
  SW-420 vibration + MPU6050 tilt + soil moisture -> risk index -> Landslide Platform (own server)
  =====================================================================
  SHARE-SAFE COPY - fill in your own Wi-Fi / Ubidots details
  in the YOUR DETAILS block below before uploading.

  Sensors live in this build (all three wired 7 Dec evening):
    - SW-420 vibration         : 0.15 weight in the full engine
    - MPU6050 tilt             : 0.25 weight in the full engine
    - Capacitive soil moisture : 0.25 weight in the full engine
  That is 0.65 of the full weight; the score is rescaled over
  these three live factors, the same method as before.

  RISK: the full 7-factor engine is rescaled over the two live
  factors only, so the score still runs 0-100 with the project's
  own bands:  NORMAL < 40 | WARNING 40-70 | DANGER >= 70
    risk = 100 * (0.15*vibRisk + 0.25*tiltRisk + 0.25*soilRisk) / 0.65
  Factor scoring is IDENTICAL to the main project firmware:
    vibRisk  = vibration pulses per 2 s, mapped 0 -> 20
    tiltRisk = max(|tiltX|, |tiltY|) mapped 3 -> 20 degrees
    soilRisk = soil moisture % / 100 (wetter soil = higher risk;
               raw ADC ~3200 in dry air/soil -> 0%, ~1400 in water -> 100%)

  Wiring:
    SW-420      : D0 -> D27 (GPIO27), VCC -> 3V3, GND -> GND
                  (A0, if the module has one, stays unconnected)
    MPU6050     : SDA -> D21, SCL -> D22, VCC -> 3V3, GND -> GND
                  XDA / XCL / AD0 / INT : leave unconnected
    Soil sensor : AOUT -> D34 (GPIO34), VCC -> 3V3, GND -> GND
    Alert LED   : built-in LED on GPIO2, lights at DANGER

  Board : ESP32 30-pin DevKit
  Display: Ubidots "Landslide Risk Dashboard", device landslide-node-1
           (publishes vibration, vibration_pulses, tilt_x, tilt_y,
             risk_index, alert)
  No extra libraries - HTTPClient ships with the ESP32 core.
  MPU6050 is read by direct registers - no Adafruit library (it
  rejects this clone module at its chip-ID check, direct reads work).

  DEMO TIP: at rest the module should count ~0 pulses. Tap the
  table or flick the spring to watch the count and the risk
  score jump. Sensitivity is set by the blue pot on the module.
  =====================================================================
*/

#include <WiFi.h>
#include <Wire.h>
#include <HTTPClient.h>
#include <math.h>

// =================== YOUR DETAILS (FILLED IN) ===================
const char WIFI_SSID[]     = "YOUR_WIFI_NAME";
const char WIFI_PASSWORD[] = "YOUR_WIFI_PASSWORD";
const char UBIDOTS_TOKEN[] = "YOUR_UBIDOTS_TOKEN";
// ================================================================

// Landslide Platform HTTP settings
const char   PLATFORM_URL[] = "http://YOUR_DASHBOARD_IP:8080/api/ingest";  // Landslide Platform HTTP ingest - no broker needed
const char   DEVICE_LABEL[] = "landslide-node-1";

// Pins (fixed)
constexpr uint8_t  SW420_PIN     = 27;   // SW-420 D0, interrupt-counted
constexpr uint8_t  SOIL_PIN      = 34;   // capacitive soil AOUT (ADC1, input-only pin)
// Capacitive soil calibration (12-bit ADC raw): tune from Serial raw prints
constexpr int SOIL_RAW_DRY = 3200;       // raw in dry air / dry soil  ->   0 %
constexpr int SOIL_RAW_WET = 1400;       // raw in a glass of water    -> 100 %
constexpr uint8_t  I2C_SDA_PIN   = 21;
constexpr uint8_t  I2C_SCL_PIN   = 22;
constexpr uint8_t  ALERT_LED_PIN = 2;    // built-in LED
constexpr uint32_t PUBLISH_INTERVAL_MS = 2000;

// SW-420: pulses per 2 s window at/above this count = full score
constexpr uint32_t VIB_FULL_SCALE_PULSES = 20;

// Risk bands (same as main firmware)
constexpr float WARNING_RISK = 40.0f;
constexpr float DANGER_RISK  = 70.0f;

// MPU6050 registers
constexpr uint8_t MPU_ADDR        = 0x68;
constexpr uint8_t REG_SMPLRT_DIV  = 0x19;
constexpr uint8_t REG_CONFIG      = 0x1A;
constexpr uint8_t REG_GYRO_CFG    = 0x1B;
constexpr uint8_t REG_ACCEL_CFG   = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT  = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1  = 0x6B;
constexpr uint8_t REG_WHO_AM_I    = 0x75;


uint32_t lastPublishMs = 0;

// ------------------------- utilities -------------------------
float clamp01(float v) {
  if (v < 0.0f) return 0.0f;
  if (v > 1.0f) return 1.0f;
  return v;
}
float normalizeRange(float v, float lo, float hi) {
  return clamp01((v - lo) / (hi - lo));
}

// ------------------------- SW-420 vibration -------------------------
// Same method as the main project firmware: the module's D0 pulses
// are counted on a RISING-edge interrupt and read out each cycle.
volatile uint32_t vibPulses = 0;
void IRAM_ATTR vibISR() { vibPulses++; }

uint32_t takeVibPulses() {
  noInterrupts();
  uint32_t count = vibPulses;
  vibPulses = 0;
  interrupts();
  return count;
}

// ------------------------- MPU6050 (direct) -------------------------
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
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;
  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  ax = rawAx; ay = rawAy; az = rawAz;
  return true;
}
void i2cScan() {
  Serial.println("I2C scan (looking for MPU6050 at 0x68):");
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device found at 0x%02X\n", addr);
      found++;
    }
  }
  if (!found) Serial.println("  NOTHING found - the I2C wires are not reaching the sensor.");
}

bool mpuOk = false;
uint32_t lastMpuRetryMs = 0;

bool mpuInit() {
  // Robust bring-up for clone modules: full reset, retries, and a
  // real accelerometer read as the pass test (WHO_AM_I varies by clone).
  for (uint8_t attempt = 1; attempt <= 5; attempt++) {
    uint8_t chipId = mpuReadByte(REG_WHO_AM_I);
    Serial.printf("MPU6050 try %u: WHO_AM_I = 0x%02X\n", attempt, chipId);
    mpuWrite(REG_PWR_MGMT_1, 0x80);   // reset the module
    delay(100);
    if (mpuWrite(REG_PWR_MGMT_1, 0x01)) {   // wake, clock = gyro X
      delay(50);
      mpuWrite(REG_SMPLRT_DIV, 0x07);
      mpuWrite(REG_CONFIG,     0x03);
      mpuWrite(REG_GYRO_CFG,   0x08);
      mpuWrite(REG_ACCEL_CFG,  0x08);
      delay(50);
      float ax, ay, az;
      if (mpuReadAccel(ax, ay, az)) return true;
    }
    delay(150);
  }
  return false;
}

// ------------------------- soil moisture -------------------------
// Capacitive sensor on GPIO34 (ADC1 - safe alongside Wi-Fi).
// Averaged over 8 samples; returns moisture % (0 = bone dry, 100 = soaking).
float readSoilMoisture(int &rawOut) {
  long sum = 0;
  for (int i = 0; i < 8; i++) { sum += analogRead(SOIL_PIN); delay(2); }
  rawOut = (int)(sum / 8);
  return 100.0f * normalizeRange((float)rawOut, (float)SOIL_RAW_DRY, (float)SOIL_RAW_WET);
}

// ------------------------- Wi-Fi / Platform HTTP -------------------------
void connectWiFi() {
  Serial.printf("Connecting to Wi-Fi \"%s\" ...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Wi-Fi connected. ESP32 IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi FAILED - check name/password. Must be a 2.4 GHz network.");
    Serial.println("Vibration + tilt will still print on Serial Monitor every 2 s.");
  }
}
bool publishAll(uint32_t pulses, float vibScore, float tiltX, float tiltY, float soilMoisture, float risk, uint8_t alert) {
  if (WiFi.status() != WL_CONNECTED) return false;
  char payload[320];
  snprintf(payload, sizeof(payload),
           "{\"node\":\"%s\",\"data\":{\"vibration\":%.2f,\"vibration_pulses\":%u,\"tilt_x\":%.2f,\"tilt_y\":%.2f,"
           "\"soil_moisture\":%.1f,\"risk_index\":%.2f,\"alert\":%u}}",
           DEVICE_LABEL, vibScore, (unsigned)pulses, tiltX, tiltY, soilMoisture, risk, alert);
  HTTPClient http;
  http.begin(PLATFORM_URL);
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(3000);
  int code = http.POST(payload);
  if (code == 200) {
    Serial.println("Platform: published (HTTP 200)");
  } else {
    Serial.print("Platform: publish FAILED, HTTP ");
    Serial.println(code);
  }
  http.end();
  return code == 200;
}

// ------------------------- main -------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== Landslide Monitoring - build: vibration + tilt + soil -> Landslide Platform ===");

  pinMode(ALERT_LED_PIN, OUTPUT);
  digitalWrite(ALERT_LED_PIN, LOW);

  pinMode(SW420_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SW420_PIN), vibISR, CHANGE);  // either edge: module polarity varies

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);   // slower I2C - tolerant of loose / long jumper wires
  i2cScan();
  mpuOk = mpuInit();
  if (mpuOk) {
    Serial.println("MPU6050: ready");
  } else {
    Serial.println("MPU6050: NOT responding - continuing vibration-only, retrying every 10 s.");
    Serial.println("Check: SDA -> D21, SCL -> D22, VCC -> 3V3, GND -> GND.");
  }


  connectWiFi();
}

void loop() {

  if (millis() - lastPublishMs < PUBLISH_INTERVAL_MS) return;
  lastPublishMs = millis();

  // Vibration - pulses counted by interrupt since the previous cycle
  const uint32_t pulses = takeVibPulses();
  const float vibScore = 100.0f * normalizeRange((float)pulses, 0.0f, (float)VIB_FULL_SCALE_PULSES);

  // Tilt (retry the MPU every 10 s if it is offline)
  if (!mpuOk && millis() - lastMpuRetryMs > 10000) {
    lastMpuRetryMs = millis();
    mpuOk = mpuInit();
    Serial.println(mpuOk ? "MPU6050: back online" : "MPU6050: still offline");
  }
  float tiltX = 0.0f, tiltY = 0.0f;
  if (mpuOk) {
    float ax, ay, az;
    if (mpuReadAccel(ax, ay, az)) {
      tiltX = atan2f(ay, sqrtf(ax * ax + az * az)) * 180.0f / PI;
      tiltY = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
    } else {
      mpuOk = false;
      Serial.println("MPU6050: read failed - marking offline, will retry");
    }
  }

  // Soil moisture
  int soilRaw = 0;
  const float soilMoisture = readSoilMoisture(soilRaw);

  // Risk - full-engine factors, rescaled over the three live sensors
  const float vibRisk = vibScore / 100.0f;
  const float maxTilt  = max(fabsf(tiltX), fabsf(tiltY));
  const float tiltRisk = mpuOk ? normalizeRange(maxTilt, 3.0f, 20.0f) : 0.0f;
  const float soilRisk = soilMoisture / 100.0f;
  const float risk = 100.0f * (0.15f * vibRisk + 0.25f * tiltRisk + 0.25f * soilRisk) / 0.65f;

  const char *level = (risk >= DANGER_RISK) ? "DANGER" :
                      (risk >= WARNING_RISK) ? "WARNING" : "NORMAL";
  const uint8_t alert = (risk >= DANGER_RISK) ? 1 : 0;
  digitalWrite(ALERT_LED_PIN, alert ? HIGH : LOW);

  if (mpuOk) {
    Serial.printf("Vib pulses: %3u (D0 now %s) | Vib: %5.1f | Tilt X: %6.2f | Tilt Y: %6.2f | Soil: %5.1f%% (raw %4d) | "
                  "Risk: %5.1f (%s)%s\n",
                  (unsigned)pulses, digitalRead(SW420_PIN) ? "HIGH" : "LOW ", vibScore, tiltX, tiltY, soilMoisture, soilRaw, risk, level, alert ? "  *** ALERT ***" : "");
  } else {
    Serial.printf("Vib pulses: %3u (D0 now %s) | Vib: %5.1f | Tilt: OFFLINE | Soil: %5.1f%% (raw %4d) | "
                  "Risk: %5.1f (%s)\n",
                  (unsigned)pulses, digitalRead(SW420_PIN) ? "HIGH" : "LOW ", vibScore, soilMoisture, soilRaw, risk, level);
  }

  publishAll(pulses, vibScore, tiltX, tiltY, soilMoisture, risk, alert);   // every cycle - own platform, no quota
}
