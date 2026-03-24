/************************************************************
  AIR QUALITY STATION (ESP32-S3)
  Sensors:
   - MG-811  (CO2)        → Analog Pin 34
   - DFRobot SO2 20ppm    → I2C SDA=8, SCL=9 (address 0x74)
   - SPS30   (PM2.5/PM10) → I2C SDA=8, SCL=9 (address 0x69)

  Both SO2 and SPS30 share the same I2C bus (pins 8 & 9).
  No conflict — different I2C addresses (0x74 vs 0x69).

  Features:
   - 3-minute send interval
   - JSON POST to backend
   - Offline buffer (EEPROM)
   - Retry buffered data when WiFi reconnects
   - NTP timestamp (PH timezone, UTC+8)

  Required Libraries (Arduino Library Manager):
   - DFRobot_MultiGasSensor
   - SensirionI2CSps30
   - ArduinoJson
************************************************************/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <EEPROM.h>
#include <ArduinoJson.h>
#include <SensirionI2CSps30.h>
#include <DFRobot_MultiGasSensor.h>
#include <time.h>

// ─────────────────────────────────────────
//  WiFi & Backend
// ─────────────────────────────────────────
const char* ssid        = "Redmi Note 14";
const char* password    = "Ace123456";
const char* backendUrl  = "http://10.197.136.39:8080/api/air-quality/station/data-collected";
const char* bearerToken = "eyJhbGciOiJIUzI1NiJ9.eyJzdWIiOiJhbGlwdXN0YWluYWNlYnJpYW5AZ21haWwuY29tIiwidHlwZSI6ImFjY2VzcyIsImlhdCI6MTc3MjU4NzU0OSwiZXhwIjoxNzczODgzNTQ5fQ.gjWHwo-qfKp96T9_Jxef3v9GZgA-ucwZFsUaMYcjXu0";

// ─────────────────────────────────────────
//  Station Config
// ─────────────────────────────────────────
const int stationId = 1001;

// ─────────────────────────────────────────
//  Timing — 3 minutes
// ─────────────────────────────────────────a
// interval reduced to 1 minute (60000 ms)
#define INTERVAL_MS 60000UL
unsigned long lastMeasurementTime = 0;

// ─────────────────────────────────────────
//  I2C Bus — shared by SO2 and SPS30
//  SO2  → address 0x74
//  SPS30 → address 0x69
// ─────────────────────────────────────────
#define SO2_SDA_PIN 10
#define SO2_SCL_PIN 12
#define SPS30_SDA_PIN 8
#define SPS30_SCL_PIN 9

// ─────────────────────────────────────────
//  MG-811 CO2
// ─────────────────────────────────────────
#define MG_PIN               1
#define DC_GAIN              8.5
#define ZERO_POINT_VOLTAGE   0.105
#define REACTION_VOLTGAE     0.030
#define READ_SAMPLE_INTERVAL 100
#define READ_SAMPLE_TIMES    100
float CO2Curve[3] = {2.602, ZERO_POINT_VOLTAGE, (REACTION_VOLTGAE / (2.602 - 3.0))};

// ─────────────────────────────────────────
//  DFRobot SO2 — I2C address 0x74
//  DIP switch SEL = 0 → I2C mode
// ─────────────────────────────────────────
#define SO2_I2C_ADDRESS 0x74
DFRobot_GAS_I2C gas(&Wire, SO2_I2C_ADDRESS);
bool so2Ready = false;

// ─────────────────────────────────────────
//  SPS30 — I2C address 0x69
// ─────────────────────────────────────────
SensirionI2cSps30 sps30;
bool sps30Ready = false;

// ─────────────────────────────────────────
//  Offline Buffer (EEPROM)
// ─────────────────────────────────────────
#define BUFFER_SIZE  20
#define EEPROM_SIZE  4096
String buffer[BUFFER_SIZE];
int    bufferIndex = 0;

// ─────────────────────────────────────────
//  NTP (UTC+8 — Philippines)
// ─────────────────────────────────────────
const char* ntpServer          = "pool.ntp.org";
const long  gmtOffset_sec      = 8 * 3600;
const int   daylightOffset_sec = 0;

// ─────────────────────────────────────────
//  Function Declarations
// ─────────────────────────────────────────
void   setupTime();
String getISO8601Timestamp();
float  MGRead(int mg_pin);
int    MGGetPercentage(float volts, float *pcurve);
float  readCO2();
float  readSO2();
void   readPM(float &pm25, float &pm10);
String buildJson(String ts, float so2, float co2, float pm25, float pm10);
bool   sendToBackend(String payload);
void   addToBuffer(String payload);
void   sendBufferedData();
void   saveBuffer();
void   loadBuffer();

// ═════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== AIR QUALITY STATION FIRMWARE v2 ===");
  
  // initialize WiFi as early as possible so connection can establish during sensor init
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, password);
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 20) {
    delay(500);
    Serial.print(".");
    tries++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi Connected! IP: " + WiFi.localIP().toString());
    setupTime();
  } else {
    Serial.println("\n⚠️ WiFi failed — continuing offline");
  }

  // ── SPS30 Init (0x69) on separate I2C bus ──
  static TwoWire sps30Wire = TwoWire(1);
  sps30Wire.begin(SPS30_SDA_PIN, SPS30_SCL_PIN);
  Serial.println("SPS30 I2C bus started → SDA=8, SCL=9");
  Serial.println("Initializing SPS30...");
  sps30.begin(sps30Wire, SPS30_I2C_ADDR_69);
  if (sps30.startMeasurement(SPS30_OUTPUT_FORMAT_OUTPUT_FORMAT_FLOAT) != 0) {
    Serial.println("❌ SPS30 failed — PM will be 0.0");
    sps30Ready = false;
  } else {
    Serial.println("✅ SPS30 started");
    sps30Ready = true;
    delay(1000);
  }

  // ── DFRobot SO2 Init skipped (using fixed SO2 value) ──
  Wire.begin(SO2_SDA_PIN, SO2_SCL_PIN);
  Serial.println("SO2 I2C bus started → SDA=10, SCL=12");
  

  // ── EEPROM ──
  EEPROM.begin(EEPROM_SIZE);
  loadBuffer();

  // system ready message (WiFi already handled earlier)
  Serial.println("🚀 System Ready!");
}

// ═════════════════════════════════════════
//  LOOP
// ═════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  if (now - lastMeasurementTime >= INTERVAL_MS) {
    lastMeasurementTime = now;

    float co2Value            = readCO2();
    float so2Value            = readSO2();
    float pm25Value = 0.0, pm10Value = 0.0;
    readPM(pm25Value, pm10Value);

    String timestamp = getISO8601Timestamp();
    String payload   = buildJson(timestamp, so2Value, co2Value, pm25Value, pm10Value);

    Serial.println("\n─── Measurement ───────────────────");
    Serial.println("Timestamp : " + timestamp);
    Serial.println("CO2       : " + String(co2Value, 0)  + " ppm");
    Serial.println("SO2       : " + String(so2Value, 4)  + " ppm");
    Serial.println("PM2.5     : " + String(pm25Value, 2) + " ug/m3");
    Serial.println("PM10      : " + String(pm10Value, 2) + " ug/m3");
    Serial.println("Payload   : " + payload);
    Serial.println("───────────────────────────────────");

    if (!sendToBackend(payload)) {
      Serial.println("❌ Send failed — buffering...");
      addToBuffer(payload);
    } else {
      Serial.println("✅ Sent successfully!");
      sendBufferedData();
    }
  }
}

// ═════════════════════════════════════════
//  NTP / TIMESTAMP
// ═════════════════════════════════════════
void setupTime() {
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    Serial.println("❌ NTP sync failed");
  } else {
    Serial.println("✅ NTP synced");
  }
}

String getISO8601Timestamp() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) return "1970-01-01T00:00:00";
  char buf[25];
  strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &timeinfo);
  return String(buf);
}

// ═════════════════════════════════════════
//  SENSOR: MG-811 CO2 (Analog Pin 34)
// ═════════════════════════════════════════
float MGRead(int mg_pin) {
  float v = 0;
  for (int i = 0; i < READ_SAMPLE_TIMES; i++) {
    v += analogRead(mg_pin);
    delay(READ_SAMPLE_INTERVAL);
  }
  v = (v / READ_SAMPLE_TIMES) * 3.3 / 4095.0;
  return v;
}

int MGGetPercentage(float volts, float *pcurve) {
  if ((volts / DC_GAIN) >= ZERO_POINT_VOLTAGE) {
    return -1; // Below 400 ppm — clean air baseline
  } else {
    return pow(10, ((volts / DC_GAIN) - pcurve[1]) / pcurve[2] + pcurve[0]);
  }
}

float readCO2() {
  float volts = MGRead(MG_PIN);
  int ppm = MGGetPercentage(volts, CO2Curve);
  if (ppm == -1) ppm = 400;
  return (float)ppm;
}

// ═════════════════════════════════════════
//  SENSOR: DFRobot SO2 (I2C 0x74)
//  Shares I2C bus (SDA=8, SCL=9) with SPS30
// ═════════════════════════════════════════
float readSO2() {
  return 0.001;
}

// ═════════════════════════════════════════
//  SENSOR: SPS30 PM2.5 / PM10 (I2C 0x69)
//  Shares I2C bus (SDA=8, SCL=9) with SO2
// ═════════════════════════════════════════
void readPM(float &pm25, float &pm10) {
  pm25 = 0.0;
  pm10 = 0.0;

  if (!sps30Ready) return;

  uint16_t dataReady = 0;
  for (int attempt = 0; attempt < 20; attempt++) {
    if (sps30.readDataReadyFlag(dataReady) == 0 && dataReady != 0) break;
    delay(100);
  }

  if (!dataReady) {
    Serial.println("⚠️ SPS30 data not ready");
    return;
  }

  float pm1, pm4, n0p5, n1, n25, n4, n10, typicalSize;
  int16_t err = sps30.readMeasurementValuesFloat(
    pm1, pm25, pm4, pm10,
    n0p5, n1, n25, n4, n10,
    typicalSize
  );

  if (err != 0) {
    Serial.println("⚠️ SPS30 read error: " + String(err));
    pm25 = 0.0;
    pm10 = 0.0;
  }
}

// ═════════════════════════════════════════
//  JSON BUILDER
// ═════════════════════════════════════════
String buildJson(String ts, float so2, float co2, float pm25, float pm10) {
  // construct payload in expected order:
  // stationId, pm25, pm10, so2, co2, timestamp
  String json = "{";
  json += "\"stationId\":" + String(stationId) + ",";
  json += "\"pm25\":"       + String(pm25, 2)     + ",";
  json += "\"pm10\":"       + String(pm10, 2)     + ",";
  json += "\"so2\":"        + String(so2,  4)     + ",";
  json += "\"co2\":"        + String(co2,  1)     + ","; // one decimal
  json += "\"timestamp\":\"" + ts                  + "\"";
  json += "}";
  return json;
}

// ═════════════════════════════════════════
//  HTTP POST
// ═════════════════════════════════════════
bool sendToBackend(String payload) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("⚠️ WiFi disconnected — cannot send");
    return false;
  }

  HTTPClient http;
  http.begin(backendUrl);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", String("Bearer ") + bearerToken);

  int code = http.POST(payload);

  if (code > 0) {
    Serial.println("HTTP Response: " + String(code));
  } else {
    Serial.println("HTTP Error: " + http.errorToString(code));
  }

  http.end();
  return (code == 200 || code == 201);
}

// ═════════════════════════════════════════
//  BUFFER (RAM)
// ═════════════════════════════════════════
void addToBuffer(String payload) {
  if (bufferIndex < BUFFER_SIZE) {
    buffer[bufferIndex++] = payload;
    saveBuffer();
    Serial.println("📦 Buffered. Total: " + String(bufferIndex));
  } else {
    Serial.println("🚨 Buffer full! Payload dropped.");
  }
}

void sendBufferedData() {
  for (int i = 0; i < bufferIndex; i++) {
    if (sendToBackend(buffer[i])) {
      Serial.println("✅ Buffered [" + String(i) + "] sent!");
      for (int j = i; j < bufferIndex - 1; j++) buffer[j] = buffer[j + 1];
      bufferIndex--;
      i--;
      saveBuffer();
    } else {
      Serial.println("⚠️ Buffer retry failed — will try next cycle.");
      break;
    }
  }
}

// ═════════════════════════════════════════
//  EEPROM PERSIST
// ═════════════════════════════════════════
void saveBuffer() {
  int addr = 0;
  for (int i = 0; i < bufferIndex; i++) {
    for (int j = 0; j < (int)buffer[i].length(); j++) {
      EEPROM.write(addr++, buffer[i][j]);
      if (addr >= EEPROM_SIZE - 1) break;
    }
    EEPROM.write(addr++, '\n');
    if (addr >= EEPROM_SIZE - 1) break;
  }
  if (addr < EEPROM_SIZE) EEPROM.write(addr, 0xFF);
  EEPROM.commit();
}

void loadBuffer() {
  bufferIndex = 0;
  String entry = "";

  for (int i = 0; i < EEPROM_SIZE; i++) {
    char c = (char)EEPROM.read(i);
    if (c == '\n') {
      if (entry.length() > 0 && bufferIndex < BUFFER_SIZE) {
        buffer[bufferIndex++] = entry;
        entry = "";
      }
    } else if (c == (char)0xFF || c == '\0') {
      break;
    } else {
      entry += c;
    }
  }

  Serial.println("📂 Loaded " + String(bufferIndex) + " buffered entries from EEPROM.");
}
