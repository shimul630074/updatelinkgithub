/*
  ESP32 WATER CONTROLLER (BLE-first)

  Setup flow (as per Flutter app requirement):
  1) BLE -> send WiFi SSID/PASS
  2) After WIFI_OK, BLE -> send MQTT credentials + deviceId

  Fallback:
  - If WiFi can't connect, opens AP portal: Tank_Setup / 12345678 (captive portal)

  Notes:
  - SmartConfig is intentionally removed (BLE is primary)
  - MQTT TLS is set to insecure by default; pin CA for production
*/

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <LiquidCrystal.h>
#include <Preferences.h>
#include <time.h>
#include <NimBLEDevice.h>
#include <Update.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>

/******** LCD ********/
LiquidCrystal lcd(22, 21, 19, 18, 5, 17);

/******** PINS ********/
#define TRIG_PIN 12
#define ECHO_PIN 14
#define RELAY_PIN 26

/******** RELAY ********/
static const bool RELAY_ACTIVE_LOW = true;

/******** SAFETY ********/
// Safe-off uses user cutOutPercent (not a fixed 95%).

/******** AP ********/
static const char* AP_SSID = "Tank_Setup";
static const char* AP_PASS = "12345678";

/******** DNS + WEB ********/
DNSServer dnsServer;
WebServer server(80);
const byte DNS_PORT = 53;

/******** MQTT TLS ********/
static const bool MQTT_TLS_INSECURE = true;

/******** STORAGE ********/
Preferences pref;

/******** MQTT CONFIG ********/
String mqttHost = "";
int mqttPort = 8883;
String mqttUser = "";
String mqttPass = "";
String deviceId = "WP001";
bool mqttLocked = false;

/******** TOPICS ********/
String T_CMD_MOTOR;
String T_CMD_CONFIG;
String T_CFG_TANK;
String T_CFG_AUTO;
String T_CFG_SCHEDULE;
String T_STATUS;
String T_SENSOR;
String T_HISTORY;
String T_META;
String T_CMD_UPDATE;
String T_UPDATE_STATUS;

/******** TANK CONFIG ********/
bool isRoundTank = false;
float tankL = 0, tankW = 0, tankH = 0;
float tankR = 0;

/******** AUTO CUT-IN/CUT-OUT ********/
bool offlineAutoEnabled = true;
int cutInPercent = 30;
int cutOutPercent = 90;
bool autoDemand = false;

/******** SCHEDULE ********/
struct ScheduleItem {
  bool enabled;
  int startHour;
  int startMinute;
  int stopHour;
  int stopMinute;
};

static const int MAX_SCHEDULES = 4;
ScheduleItem schedules[MAX_SCHEDULES] = {
  {true, 6, 0, 7, 0},
  {false, 0, 0, 0, 0},
  {false, 0, 0, 0, 0},
  {false, 0, 0, 0, 0}
};
int scheduleCount = 1;
bool scheduleMasterEnabled = true;

// Backward-compatible single-schedule aliases
bool scheduleEnabled = true;
int scheduleStartHour = 6;
int scheduleStartMinute = 0;
int scheduleStopHour = 7;
int scheduleStopMinute = 0;

/******** MANUAL ********/
bool manualPump = false;
bool userPumpHoldOff = false;

/******** MOTOR DEBOUNCE ********/
static const unsigned long MOTOR_STATE_DEBOUNCE_MS = 3000;
unsigned long lastMotorStateChangeMs = 0;
bool lastMotorStateApplied = false;

/******** SENSOR READING BUFFER ********/
static const int ULTRASONIC_SAMPLES = 5;
static const int SENSOR_BUFFER_SIZE = 15;
static const int DISPLAY_PERCENT_MAX_STEP = 2;
int lastSensorReadings[SENSOR_BUFFER_SIZE] = {0};
int lastSensorReadingIndex = 0;
bool sensorBufferFilled = false;
int displayPercent = 0;
float displayLiter = 0;
bool displayInitialized = false;

/******** AUTO MODE HYSTERESIS (5s stable before ON/OFF) ********/
static const unsigned long AUTO_MODE_STABLE_MS = 10000;
unsigned long autoModeLowStartMs = 0;
unsigned long autoModeHighStartMs = 0;

void requestManualOff() {
  userPumpHoldOff = true;
  autoDemand = false;
  manualPump = false;
  pref.putBool("MANUAL", manualPump);
  pumpOFF();
}
/******** WIFI STATE ********/
bool portalMode = false;
bool ntpStarted = false;
bool wifiConfigured = false;
bool wasConnectedOnce = false;
unsigned long lastWiFiTry = 0;
unsigned long firstConnectTryStart = 0;
unsigned long reconnectStart = 0;
// First-time setup: WiFi + MQTT must be saved before pump may run.
bool isSetupComplete() {
return wifiConfigured && mqttLocked;
}

void blockPumpUntilSetupComplete() {
  manualPump = false;
  userPumpHoldOff = false;
  autoDemand = false;
  pumpOFF();
}

void syncScheduleEnabledFlag() {
  if (!scheduleMasterEnabled) {
    scheduleEnabled = false;
    return;
  }
  scheduleEnabled = false;
  for (int i = 0; i < scheduleCount; i++) {
    if (schedules[i].enabled) {
      scheduleEnabled = true;
      scheduleStartHour = schedules[i].startHour;
      scheduleStartMinute = schedules[i].startMinute;
      scheduleStopHour = schedules[i].stopHour;
      scheduleStopMinute = schedules[i].stopMinute;
      break;
    }
  }
}

bool isAtSafeOffLevel(int percent) {
  return percent >= cutOutPercent;
}

bool rejectMotorOnAtSafeOff() {
  if (!isAtSafeOffLevel(displayPercent)) return false;
  manualPump = false;
  pref.putBool("MANUAL", false);
  autoDemand = false;
  pumpOFF();
  return true;
}



/******** MQTT ********/
WiFiClientSecure tlsClient;
PubSubClient mqtt(tlsClient);
unsigned long lastStatusMs = 0;
unsigned long lastSensorMs = 0;
unsigned long lastMqttTry = 0;
unsigned long lastMetaPublishMs = 0;

/******** DAILY RUNTIME ********/
bool lastPumpState = false;
time_t pumpStartEpoch = 0;
unsigned long pumpStartMillis = 0;
String pumpStartText = "";
String pumpStartMode = "";
int todayRunMin = 0;
int todayKey = 0;

/******** HISTORY ********/
struct HistoryItem {
  String start;
  String stop;
  int runMin;
  int runSec;
  String mode;
};
HistoryItem historyItems[10];
int historyCount = 0;

/******** SENSOR FAIL ********/
int lastValidPercent = 0;
float lastValidLiter = 0;
bool sensorOk = false;
int sensorFailCount = 0;

/******** LCD CACHE ********/
String lastLine1 = "";
String lastLine2 = "";

/******** IP CACHE ********/
String lastPublishedIp = "";

/******** BLE SETUP ********/
static const char* BLE_DEVICE_NAME = "WaterPump_WP001";
static const char* BLE_SERVICE_UUID = "7b2a0001-0b1e-4a7d-9f3a-000000000001";
static const char* BLE_RX_UUID      = "7b2a0002-0b1e-4a7d-9f3a-000000000002";
static const char* BLE_TX_UUID      = "7b2a0003-0b1e-4a7d-9f3a-000000000003";
NimBLECharacteristic* bleTxChar = nullptr;
String bleRxBuffer = "";

/******** OTA UPDATE SYSTEM ********/
#define FIRMWARE_VERSION "1.0.0"
unsigned long lastOtaCheckMs = 0;
static const unsigned long OTA_CHECK_INTERVAL_MS = 24 * 60 * 60 * 1000; // 24 hours
String currentFirmwareVersion = FIRMWARE_VERSION;
String latestFirmwareVersion = FIRMWARE_VERSION;
String firmwareDownloadUrl = "";
bool otaUpdateInProgress = false;
int otaUpdateProgress = 0;
// Firebase Realtime Database URL for latest firmware (set your project URL)
String FIREBASE_DB_URL = "https://your-project.firebaseio.com/firmware/latest.json";
// If your DB requires auth, set a database secret or auth token here (optional)
String FIREBASE_AUTH_TOKEN = "";

/******** UTILS ********/
static inline float inch3_to_liter(float inch3) { return inch3 * 0.016387064f; }

void pumpON()  { digitalWrite(RELAY_PIN, RELAY_ACTIVE_LOW ? LOW : HIGH); }
void pumpOFF() { digitalWrite(RELAY_PIN, RELAY_ACTIVE_LOW ? HIGH : LOW); }
bool pumpIsOn(){ return digitalRead(RELAY_PIN) == (RELAY_ACTIVE_LOW ? LOW : HIGH); }

void forcePumpState(bool on) {
  if (on) pumpON();
  else pumpOFF();
  lastMotorStateApplied = on;
  lastMotorStateChangeMs = 0;
}

void lcdPrint2Lines(const String& line1, const String& line2) {
  if (line1 == lastLine1 && line2 == lastLine2) return;
  lastLine1 = line1;
  lastLine2 = line2;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1.substring(0, 16));
  lcd.setCursor(0, 1);
  lcd.print(line2.substring(0, 16));
}

void setupTimeNTP() {
  configTime(6 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  ntpStarted = true;
}

bool timeReady() {
  struct tm t;
  return getLocalTime(&t, 50);
}

int currentDateKeyYYYYMMDD() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return 0;
  int y = timeinfo.tm_year + 1900;
  int m = timeinfo.tm_mon + 1;
  int d = timeinfo.tm_mday;
  return y * 10000 + m * 100 + d;
}

String getDateTimeTextNow() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return "unknown";
  char buf[24];
  strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buf);
}

int currentMinuteOfDay() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 50)) return -1;
  return timeinfo.tm_hour * 60 + timeinfo.tm_min;
}

bool tankMeasurementReady() {
  if (tankH <= 0.01f) return false;
  if (isRoundTank) return tankR > 0.01f;
  return tankL > 0.01f && tankW > 0.01f;
}

float totalCapacityLiters() {
  if (!tankMeasurementReady()) return 0;
  if (isRoundTank) return inch3_to_liter(3.14159f * tankR * tankR * tankH);
  return inch3_to_liter(tankL * tankW * tankH);
}

void rebuildTopics() {
  T_CMD_MOTOR    = "water/" + deviceId + "/cmd/motor";
  T_CMD_CONFIG   = "water/" + deviceId + "/cmd/config";
  T_CFG_TANK     = "water/" + deviceId + "/cfg/tank";
  T_CFG_AUTO     = "water/" + deviceId + "/cfg/auto";
  T_CFG_SCHEDULE = "water/" + deviceId + "/cfg/schedule";
  T_STATUS       = "water/" + deviceId + "/status";
  T_SENSOR       = "water/" + deviceId + "/sensor";
  T_HISTORY      = "water/" + deviceId + "/history";
  T_META         = "water/" + deviceId + "/meta";
  T_CMD_UPDATE   = "water/" + deviceId + "/cmd/update";
  T_UPDATE_STATUS = "water/" + deviceId + "/update/status";
}

void saveConfig() {
  pref.putString("mqttHost", mqttHost);
  pref.putInt("mqttPort", mqttPort);
  pref.putString("mqttUser", mqttUser);
  pref.putString("mqttPass", mqttPass);
  pref.putString("deviceId", deviceId);
  pref.putBool("MQTT_LOCK", mqttLocked);

  pref.putBool("RT", isRoundTank);
  pref.putFloat("L", tankL);
  pref.putFloat("W", tankW);
  pref.putFloat("H", tankH);
  pref.putFloat("R", tankR);

  pref.putBool("OFFA", offlineAutoEnabled);
  pref.putInt("CUTIN", cutInPercent);
  pref.putInt("CUTOUT", cutOutPercent);

  pref.putInt("SCHCOUNT", scheduleCount);
  pref.putBool("SCHMASTER", scheduleMasterEnabled);
  for (int i = 0; i < MAX_SCHEDULES; i++) {
    char enKey[16], shKey[16], smKey[16], ehKey[16], emKey[16];
    snprintf(enKey, sizeof(enKey), "SCH%d_EN", i);
    snprintf(shKey, sizeof(shKey), "SCH%d_SH", i);
    snprintf(smKey, sizeof(smKey), "SCH%d_SM", i);
    snprintf(ehKey, sizeof(ehKey), "SCH%d_EH", i);
    snprintf(emKey, sizeof(emKey), "SCH%d_EM", i);
    pref.putBool(enKey, schedules[i].enabled);
    pref.putInt(shKey, schedules[i].startHour);
    pref.putInt(smKey, schedules[i].startMinute);
    pref.putInt(ehKey, schedules[i].stopHour);
    pref.putInt(emKey, schedules[i].stopMinute);
  }

  pref.putInt("DKEY", todayKey);
  pref.putInt("DRUN", todayRunMin);
  pref.putBool("MANUAL", manualPump);
}

void loadHistory() {
  historyCount = 0;
  String s = pref.getString("HIST", "");
  if (s.isEmpty()) return;

  StaticJsonDocument<1536> doc;
  if (deserializeJson(doc, s)) return;
  JsonArray arr = doc["items"].as<JsonArray>();
  for (JsonObject item : arr) {
    if (historyCount >= 10) break;
    historyItems[historyCount].start = String(item["start"] | "");
    historyItems[historyCount].stop = String(item["stop"] | "");
    historyItems[historyCount].runMin = item["runMin"] | 0;
    int runSec = item["runSec"] | 0;
    if (runSec <= 0 && historyItems[historyCount].runMin > 0) {
      runSec = historyItems[historyCount].runMin * 60;
    }
    historyItems[historyCount].runSec = runSec;
    historyItems[historyCount].mode = String(item["mode"] | "unknown");
    historyCount++;
  }
}

void saveHistory() {
  StaticJsonDocument<1536> doc;
  JsonArray arr = doc.createNestedArray("items");
  for (int i = 0; i < historyCount; i++) {
    JsonObject o = arr.createNestedObject();
    o["start"] = historyItems[i].start;
    o["stop"] = historyItems[i].stop;
    o["runMin"] = historyItems[i].runMin;
    o["runSec"] = historyItems[i].runSec;
    o["mode"] = historyItems[i].mode;
  }
  String out;
  serializeJson(doc, out);
  pref.putString("HIST", out);
}

String normalizePumpHistoryMode(const String& mode) {
  String m = mode;
  m.toLowerCase();
  if (m.indexOf("schedule") >= 0) return "schedule";
  if (m.indexOf("auto") >= 0) return "auto";
  if (m.indexOf("manual") >= 0) return "manual";
  return "unknown";
}

void addHistoryItem(const String& startText, const String& stopText, int runSec, const String& mode) {
  if (runSec < 0) runSec = 0;
  const int runMin = runSec / 60;
  const String modeNorm = normalizePumpHistoryMode(mode);
  if (historyCount < 10) {
    historyItems[historyCount] = {startText, stopText, runMin, runSec, modeNorm};
    historyCount++;
  } else {
    for (int i = 0; i < 9; i++) historyItems[i] = historyItems[i + 1];
    historyItems[9] = {startText, stopText, runMin, runSec, modeNorm};
  }
  saveHistory();
}

void loadConfig() {
  pref.begin("tank", false);

  mqttHost = pref.getString("mqttHost", "");
  mqttPort = pref.getInt("mqttPort", 8883);
  mqttUser = pref.getString("mqttUser", "");
  mqttPass = pref.getString("mqttPass", "");
  deviceId = pref.getString("deviceId", "WP001");
  mqttLocked = pref.getBool("MQTT_LOCK", false);

  isRoundTank = pref.getBool("RT", false);
  tankL = pref.getFloat("L", 0);
  tankW = pref.getFloat("W", 0);
  tankH = pref.getFloat("H", 0);
  tankR = pref.getFloat("R", 0);

  offlineAutoEnabled = pref.getBool("OFFA", true);
  cutInPercent = pref.getInt("CUTIN", 30);
  cutOutPercent = pref.getInt("CUTOUT", 90);

  scheduleCount = pref.getInt("SCHCOUNT", 1);
  scheduleMasterEnabled = pref.getBool("SCHMASTER", true);
  if (scheduleCount > MAX_SCHEDULES) scheduleCount = MAX_SCHEDULES;
  if (scheduleCount < 0) scheduleCount = 1;
  
  for (int i = 0; i < MAX_SCHEDULES; i++) {
    char enKey[16], shKey[16], smKey[16], ehKey[16], emKey[16];
    snprintf(enKey, sizeof(enKey), "SCH%d_EN", i);
    snprintf(shKey, sizeof(shKey), "SCH%d_SH", i);
    snprintf(smKey, sizeof(smKey), "SCH%d_SM", i);
    snprintf(ehKey, sizeof(ehKey), "SCH%d_EH", i);
    snprintf(emKey, sizeof(emKey), "SCH%d_EM", i);
    
    schedules[i].enabled = pref.getBool(enKey, (i == 0));
    schedules[i].startHour = pref.getInt(shKey, (i == 0 ? 6 : 0));
    schedules[i].startMinute = pref.getInt(smKey, 0);
    schedules[i].stopHour = pref.getInt(ehKey, (i == 0 ? 7 : 0));
    schedules[i].stopMinute = pref.getInt(emKey, 0);
  }

  if (scheduleCount > 0) {
    syncScheduleEnabledFlag();
  } else {
    scheduleEnabled = false;
  }

  todayKey = pref.getInt("DKEY", 0);
  todayRunMin = pref.getInt("DRUN", 0);
  manualPump = pref.getBool("MANUAL", false);

  String savedSsid = pref.getString("wifi_ssid", "");
  wifiConfigured = !savedSsid.isEmpty();

  if (!isSetupComplete()) {
    manualPump = false;
    pref.putBool("MANUAL", false);
  }

  // Load firmware version
  currentFirmwareVersion = pref.getString("FW_VERSION", FIRMWARE_VERSION);
  latestFirmwareVersion = currentFirmwareVersion;
  lastOtaCheckMs = 0; // Reset OTA check timer

  loadHistory();
  rebuildTopics();
}

static void sortFloatArray(float* arr, int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (arr[j] < arr[i]) {
        float t = arr[i];
        arr[i] = arr[j];
        arr[j] = t;
      }
    }
  }
}

static void sortIntArray(int* arr, int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (arr[j] < arr[i]) {
        int t = arr[i];
        arr[i] = arr[j];
        arr[j] = t;
      }
    }
  }
}

bool readUltrasonicPulse(float &distanceCm) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration <= 0) return false;

  distanceCm = duration * 0.034f / 2.0f;
  if (distanceCm < 2.0f || distanceCm > 400.0f) return false;
  return true;
}

bool readUltrasonic(float &distanceCm, float &waterHeightIn, int &percent, float &currentLiter) {
  float samples[ULTRASONIC_SAMPLES];
  int validCount = 0;

  for (int i = 0; i < ULTRASONIC_SAMPLES; i++) {
    if (readUltrasonicPulse(samples[validCount])) validCount++;
    if (i + 1 < ULTRASONIC_SAMPLES) delay(25);
  }
  if (validCount < 3) return false;

  sortFloatArray(samples, validCount);
  distanceCm = samples[validCount / 2];

  float distanceIn = distanceCm / 2.54f;
  if (!tankMeasurementReady()) {
    waterHeightIn = 0;
    percent = 0;
    currentLiter = 0;
    return true;
  }

  waterHeightIn = tankH - distanceIn;
  waterHeightIn = constrain(waterHeightIn, 0, tankH);

  float totalLiter = totalCapacityLiters();
  float curLiter = 0;

  if (isRoundTank) curLiter = inch3_to_liter(3.14159f * tankR * tankR * waterHeightIn);
  else curLiter = inch3_to_liter(tankL * tankW * waterHeightIn);

  currentLiter = curLiter;
  percent = totalLiter > 0.0001f ? (int)((curLiter / totalLiter) * 100.0f) : 0;
  percent = constrain(percent, 0, 100);
  return true;
}

bool isWithinScheduleNow() {
  if (!scheduleMasterEnabled) return false;
  int nowMin = currentMinuteOfDay();
  if (nowMin < 0) return false;

  for (int i = 0; i < scheduleCount; i++) {
    if (!schedules[i].enabled) continue;
    
    int startMin = schedules[i].startHour * 60 + schedules[i].startMinute;
    int stopMin = schedules[i].stopHour * 60 + schedules[i].stopMinute;
    if (startMin == stopMin) continue;

    if (startMin < stopMin) {
      if (nowMin >= startMin && nowMin < stopMin) return true;
    } else {
      if (nowMin >= startMin || nowMin < stopMin) return true;
    }
  }
  return false;
}

void publishMeta(bool force = false) {
  if (!mqtt.connected()) return;
  if (WiFi.status() != WL_CONNECTED) return;

  String currentIp = WiFi.localIP().toString();
  if (!force && currentIp == lastPublishedIp) return;

  StaticJsonDocument<256> doc;
  doc["deviceId"] = deviceId;
  doc["ip"] = currentIp;

  char out[256];
  size_t n = serializeJson(doc, out, sizeof(out));
  mqtt.publish(T_META.c_str(), (const uint8_t*)out, n, true);
  lastPublishedIp = currentIp;
}

void fillHistoryJson(JsonArray& arr) {
  for (int i = 0; i < historyCount; i++) {
    JsonObject o = arr.createNestedObject();
    o["start"] = historyItems[i].start;
    o["stop"] = historyItems[i].stop;
    o["runMin"] = historyItems[i].runMin;
    o["runSec"] = historyItems[i].runSec;
    o["mode"] = historyItems[i].mode;
  }
}

void publishHistory() {
  if (!mqtt.connected()) return;

  StaticJsonDocument<1536> doc;
  doc["deviceId"] = deviceId;
  JsonArray arr = doc.createNestedArray("items");
  fillHistoryJson(arr);

  char out[1536];
  size_t n = serializeJson(doc, out, sizeof(out));
  mqtt.publish(T_HISTORY.c_str(), (const uint8_t*)out, n, true);
}

void publishStatus(bool onlineFlag, int percent, float currentLiter, const char* note = "") {
  if (!mqtt.connected()) return;

  StaticJsonDocument<896> doc;
  doc["deviceId"] = deviceId;
  doc["online"] = onlineFlag;
  doc["mode"] = note && note[0] ? note : "off";
  doc["motor"] = pumpIsOn() ? "ON" : "OFF";
  doc["percent"] = percent;
  doc["liters"] = (int)currentLiter;
  doc["capacityLiters"] = (int)totalCapacityLiters();
  doc["todayRunMin"] = todayRunMin;
  doc["safeOffPercent"] = cutOutPercent;
  doc["offlineAutoEnabled"] = offlineAutoEnabled;
  doc["cutInPercent"] = cutInPercent;
  doc["cutOutPercent"] = cutOutPercent;
  doc["scheduleMasterEnabled"] = scheduleMasterEnabled;
  doc["scheduleEnabled"] = scheduleEnabled;
  doc["scheduleStartHour"] = scheduleStartHour;
  doc["scheduleStartMinute"] = scheduleStartMinute;
  doc["scheduleStopHour"] = scheduleStopHour;
  doc["scheduleStopMinute"] = scheduleStopMinute;
  doc["tankType"] = isRoundTank ? "round" : "rectangular";
  doc["sensorOk"] = sensorOk;
  doc["sensorFailCount"] = sensorFailCount;
  doc["setupComplete"] = isSetupComplete();
  doc["wifiConfigured"] = wifiConfigured;
  doc["mqttLocked"] = mqttLocked;

  if (isRoundTank) {
    doc["radius"] = tankR;
    doc["height"] = tankH;
  } else {
    doc["length"] = tankL;
    doc["width"] = tankW;
    doc["height"] = tankH;
  }

  char out[896];
  size_t n = serializeJson(doc, out, sizeof(out));
  mqtt.publish(T_STATUS.c_str(), (const uint8_t*)out, n, true);
}

void publishSensor(int percent, float currentLiter) {
  if (!mqtt.connected()) return;
  StaticJsonDocument<256> doc;
  doc["deviceId"] = deviceId;
  doc["percent"] = percent;
  doc["liters"] = (int)currentLiter;
  doc["capacityLiters"] = (int)totalCapacityLiters();

  char out[256];
  size_t n = serializeJson(doc, out, sizeof(out));
  mqtt.publish(T_SENSOR.c_str(), (const uint8_t*)out, n, false);
}

void publishCurrentStatusNow(const char* note = "") {
  float distanceCm = 0, waterHeightIn = 0, currentLiter = 0;
  int percent = lastValidPercent;
  bool ok = readUltrasonic(distanceCm, waterHeightIn, percent, currentLiter);
  ingestSensorReading(ok, ok ? percent : lastValidPercent, ok ? currentLiter : lastValidLiter);
  publishStatus(true, displayPercent, displayLiter, note);
}

void handleTankConfigNewFormat(StaticJsonDocument<1024>& doc) {
  String type = doc["type"] | "";
  type.trim();
  type.toLowerCase();

  float radius = doc["radius"] | 0.0;
  float length = doc["length"] | 0.0;
  float width = doc["width"] | 0.0;
  float height = doc["height"] | 0.0;

  if (type == "round") {
    if (radius > 0 && height > 0) {
      isRoundTank = true;
      tankR = radius;
      tankH = height;
      saveConfig();
    }
  } else if (type == "rectangular" || type == "rect") {
    if (length > 0 && width > 0 && height > 0) {
      isRoundTank = false;
      tankL = length;
      tankW = width;
      tankH = height;
      saveConfig();
    }
  }
}

void applySetupConfig(StaticJsonDocument<1024>& doc) {
  if (doc.containsKey("setup")) {
    JsonObject st = doc["setup"];
    offlineAutoEnabled = st["offlineAutoEnabled"] | offlineAutoEnabled;
    cutInPercent = st["cutInPercent"] | cutInPercent;
    cutOutPercent = st["cutOutPercent"] | cutOutPercent;

    cutInPercent = constrain(cutInPercent, 0, 100);
    cutOutPercent = constrain(cutOutPercent, 0, 100);

    if (cutInPercent >= cutOutPercent) {
      cutInPercent = 30;
      cutOutPercent = 90;
    }
    saveConfig();
  }

  if (doc.containsKey("schedule")) {
    JsonObject sch = doc["schedule"];
    if (sch.containsKey("schedulesActive")) {
      scheduleMasterEnabled = sch["schedulesActive"] | scheduleMasterEnabled;
    } else if (sch.containsKey("enabled")) {
      scheduleMasterEnabled = sch["enabled"] | scheduleMasterEnabled;
    }
    scheduleStartHour = sch["startHour"] | scheduleStartHour;
    scheduleStartMinute = sch["startMinute"] | scheduleStartMinute;
    scheduleStopHour = sch["stopHour"] | scheduleStopHour;
    scheduleStopMinute = sch["stopMinute"] | scheduleStopMinute;

    scheduleStartHour = constrain(scheduleStartHour, 0, 23);
    scheduleStopHour = constrain(scheduleStopHour, 0, 23);
    scheduleStartMinute = constrain(scheduleStartMinute, 0, 59);
    scheduleStopMinute = constrain(scheduleStopMinute, 0, 59);

    if (scheduleCount < 1) scheduleCount = 1;
    schedules[0].startHour = scheduleStartHour;
    schedules[0].startMinute = scheduleStartMinute;
    schedules[0].stopHour = scheduleStopHour;
    schedules[0].stopMinute = scheduleStopMinute;
    if (sch.containsKey("enabled")) {
      schedules[0].enabled = sch["enabled"] | false;
    }
    syncScheduleEnabledFlag();
    saveConfig();
  }

  if (doc.containsKey("schedules")) {
    applySchedulesPayload(doc.as<JsonObject>());
  }
}

void applySchedulesPayload(JsonObject root) {
  if (root.containsKey("schedulesActive")) {
    scheduleMasterEnabled = root["schedulesActive"] | scheduleMasterEnabled;
  }

  JsonArray arr = root["schedules"].as<JsonArray>();
  if (arr.isNull()) {
    scheduleCount = 0;
  } else {
    scheduleCount = min((int)arr.size(), MAX_SCHEDULES);
    for (int i = 0; i < scheduleCount; i++) {
      JsonObject sch = arr[i];
      schedules[i].enabled = sch["enabled"] | false;
      schedules[i].startHour = constrain(sch["startHour"] | 0, 0, 23);
      schedules[i].startMinute = constrain(sch["startMinute"] | 0, 0, 59);
      schedules[i].stopHour = constrain(sch["stopHour"] | 0, 0, 23);
      schedules[i].stopMinute = constrain(sch["stopMinute"] | 0, 0, 59);
    }
  }

  for (int i = scheduleCount; i < MAX_SCHEDULES; i++) {
    schedules[i].enabled = false;
    schedules[i].startHour = 0;
    schedules[i].startMinute = 0;
    schedules[i].stopHour = 0;
    schedules[i].stopMinute = 0;
  }

  syncScheduleEnabledFlag();
  saveConfig();
}

/******** OTA UPDATE FUNCTIONS ********/
bool compareVersions(String v1, String v2) {
  // Returns true if v1 > v2
  // Example: "1.0.5" > "1.0.4" = true
  int dot1_1 = v1.indexOf('.');
  int dot1_2 = v1.indexOf('.', dot1_1 + 1);
  int dot2_1 = v2.indexOf('.');
  int dot2_2 = v2.indexOf('.', dot2_1 + 1);

  int major1 = v1.substring(0, dot1_1).toInt();
  int major2 = v2.substring(0, dot2_1).toInt();
  if (major1 != major2) return major1 > major2;

  int minor1 = v1.substring(dot1_1 + 1, dot1_2).toInt();
  int minor2 = v2.substring(dot2_1 + 1, dot2_2).toInt();
  if (minor1 != minor2) return minor1 > minor2;

  int patch1 = v1.substring(dot1_2 + 1).toInt();
  int patch2 = v2.substring(dot2_2 + 1).toInt();
  return patch1 > patch2;
}

void publishOtaStatus(const String& status, int progress = 0) {
  StaticJsonDocument<256> doc;
  doc["status"] = status;
  doc["currentVersion"] = currentFirmwareVersion;
  doc["latestVersion"] = latestFirmwareVersion;
  doc["progress"] = progress;
  
  String out;
  serializeJson(doc, out);
  mqtt.publish(T_UPDATE_STATUS.c_str(), (const uint8_t*)out.c_str(), out.length(), true);
}

// Fetch latest firmware info directly from Firebase Realtime Database
// Returns true if a newer version was found and firmwareDownloadUrl updated
bool fetchLatestFromFirebase() {
  if (!WiFi.isConnected()) return false;
  if (FIREBASE_DB_URL.length() < 10) return false;

  String url = FIREBASE_DB_URL;
  if (FIREBASE_AUTH_TOKEN.length() > 0) {
    if (!url.endsWith(".json")) url += ".json";
    url += "?auth=" + FIREBASE_AUTH_TOKEN;
  }

  HTTPClient http;
  http.begin(url);
  int code = http.GET();
  if (code != 200) {
    Serial.println("[OTA-FB] Firebase fetch failed: " + String(code));
    http.end();
    return false;
  }

  String payload = http.getString();
  http.end();

  StaticJsonDocument<512> doc;
  DeserializationError err = deserializeJson(doc, payload);
  if (err) {
    Serial.println("[OTA-FB] JSON parse failed");
    return false;
  }

  const char* ver = doc["version"] | "";
  const char* urlf = doc["url"] | "";
  if (strlen(ver) == 0 || strlen(urlf) == 0) return false;

  String v = String(ver);
  String u = String(urlf);
  latestFirmwareVersion = v;
  firmwareDownloadUrl = u;

  if (compareVersions(latestFirmwareVersion, currentFirmwareVersion)) {
    Serial.println("[OTA-FB] New version available: " + latestFirmwareVersion);
    publishOtaStatus("update_available");
    return true;
  }

  publishOtaStatus("already_latest");
  return false;
}

bool performOtaUpdate(const String& downloadUrl) {
  if (!WiFi.isConnected()) {
    Serial.println("[OTA] WiFi not connected");
    return false;
  }

  Serial.println("[OTA] Starting firmware update from: " + downloadUrl);
  otaUpdateInProgress = true;
  otaUpdateProgress = 0;

  HTTPClient http;
  http.begin(downloadUrl);
  int httpCode = http.GET();

  if (httpCode != 200) {
    Serial.println("[OTA] Download failed with code: " + String(httpCode));
    publishOtaStatus("download_failed");
    otaUpdateInProgress = false;
    http.end();
    return false;
  }

  int contentLength = http.getSize();
  Serial.println("[OTA] File size: " + String(contentLength));

  if (!Update.begin(contentLength)) {
    Serial.println("[OTA] Update.begin() failed");
    publishOtaStatus("update_failed");
    otaUpdateInProgress = false;
    http.end();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  uint8_t buff[256] = {0};
  int written = 0;
  int lastProgressPublish = 0;

  while (stream->available() && written < contentLength) {
    int len = stream->readBytes(buff, sizeof(buff));
    if (len <= 0) break;

    if (Update.write(buff, len) != len) {
      Serial.println("[OTA] Write failed");
      publishOtaStatus("write_failed");
      otaUpdateInProgress = false;
      http.end();
      return false;
    }

    written += len;
    otaUpdateProgress = (written * 100) / contentLength;
    
    // Publish progress every 10%
    if (otaUpdateProgress - lastProgressPublish >= 10) {
      publishOtaStatus("downloading", otaUpdateProgress);
      lastProgressPublish = otaUpdateProgress;
    }
  }

  http.end();

  if (!Update.end()) {
    Serial.println("[OTA] Update.end() failed: " + String(Update.getError()));
    publishOtaStatus("finalize_failed");
    otaUpdateInProgress = false;
    return false;
  }

  if (Update.isFinished()) {
    Serial.println("[OTA] Update finished successfully!");
    currentFirmwareVersion = latestFirmwareVersion;
    pref.putString("FW_VERSION", currentFirmwareVersion);
    publishOtaStatus("update_complete");
    otaUpdateInProgress = false;
    
    lcdPrint2Lines("FW Updated!", "Rebooting...");
    delay(2000);
    ESP.restart();
    return true;
  } else {
    Serial.println("[OTA] Update not finished");
    publishOtaStatus("incomplete");
    otaUpdateInProgress = false;
    return false;
  }
}

void checkForOtaUpdate() {
  if (otaUpdateInProgress) return;
  if (!isSetupComplete() || !mqtt.connected()) return;

  unsigned long now = millis();
  if (lastOtaCheckMs != 0 && (now - lastOtaCheckMs) < OTA_CHECK_INTERVAL_MS) {
    return;
  }

  lastOtaCheckMs = now;
  Serial.println("[OTA] Checking for firmware updates...");

  // First try fetching from Firebase Realtime Database (optional)
  if (fetchLatestFromFirebase()) {
    // fetchLatestFromFirebase will publish status if update available
    return;
  }

  // If Firebase not configured or fetch failed, fall back to requesting via MQTT
  mqtt.publish(("water/admin/cmd/get_latest_version").c_str(), 
               (const uint8_t*)deviceId.c_str(), deviceId.length(), false);
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  String t = String(topic);
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();

  StaticJsonDocument<1024> doc;
  DeserializationError err = deserializeJson(doc, msg);

  if (t == T_CMD_MOTOR || t.endsWith("/cmd/motor")) {
    String st;
    if (!err && doc.containsKey("state")) st = (const char*)doc["state"];
    else st = msg;

    st.trim();
    st.toUpperCase();

    float distanceCm = 0, waterHeightIn = 0, currentLiter = 0;
    int percent = lastValidPercent;
    bool readOk = readUltrasonic(distanceCm, waterHeightIn, percent, currentLiter);
    ingestSensorReading(readOk, readOk ? percent : lastValidPercent, readOk ? currentLiter : lastValidLiter);

    if (st == "ON") {
      if (!isSetupComplete()) {
        Serial.println("[MOTOR] ON rejected: setup incomplete");
        publishCurrentStatusNow("setup_pending");
        return;
      }

      if (rejectMotorOnAtSafeOff()) {
        publishCurrentStatusNow("safe_off_cutout");
        return;
      }

      userPumpHoldOff = false;
      manualPump = true;
      pref.putBool("MANUAL", manualPump);
      forcePumpState(true);
      publishCurrentStatusNow("manual");
      return;
    }

    if (st == "OFF") {
      requestManualOff();
      forcePumpState(false);
      publishCurrentStatusNow("user_off");
      return;
    }
  }

  if (t == T_CFG_TANK || t.endsWith("/cfg/tank")) {
    if (err) return;
    handleTankConfigNewFormat(doc);
    publishCurrentStatusNow("tank_updated");
    return;
  }

  if (t == T_CFG_AUTO || t.endsWith("/cfg/auto")) {
    if (err) return;
    applySetupConfig(doc);
    publishCurrentStatusNow("auto_cfg_updated");
    return;
  }

  if (t == T_CFG_SCHEDULE || t.endsWith("/cfg/schedule")) {
    if (err) return;
    applySetupConfig(doc);
    publishCurrentStatusNow("schedule_cfg_updated");
    return;
  }

  if (t.endsWith("/cfg/schedules")) {
    if (err) return;
    applySchedulesPayload(doc.as<JsonObject>());
    publishCurrentStatusNow("schedules_cfg_updated");
    return;
  }

  if (t == T_CMD_CONFIG || t.endsWith("/cmd/config")) {
    if (err) return;

    if (doc.containsKey("mqttHost") ||
        doc.containsKey("mqttPort") ||
        doc.containsKey("mqttUser") ||
        doc.containsKey("mqttPass") ||
        doc.containsKey("deviceId")) {
      Serial.println("[MQTT] credential update rejected");
      return;
    }

    if (doc.containsKey("type")) handleTankConfigNewFormat(doc);
    applySetupConfig(doc);
    publishCurrentStatusNow("config_updated");
    return;
  }

  // OTA Update handler
  if (t == T_CMD_UPDATE || t.endsWith("/cmd/update")) {
    if (err) return;
    
    if (!doc.containsKey("action")) return;
    String action = (const char*)doc["action"];
    action.toUpperCase();

    if (action == "CHECK") {
      // Trigger version check
      if (doc.containsKey("latestVersion") && doc.containsKey("url")) {
        latestFirmwareVersion = (const char*)doc["latestVersion"];
        String newUrl = (const char*)doc["url"];
        
        if (compareVersions(latestFirmwareVersion, currentFirmwareVersion)) {
          Serial.println("[OTA] New version available: " + latestFirmwareVersion);
          firmwareDownloadUrl = newUrl;
          publishOtaStatus("update_available");
        } else {
          Serial.println("[OTA] Already on latest version: " + currentFirmwareVersion);
          publishOtaStatus("already_latest");
        }
      }
      return;
    }

    if (action == "INSTALL" && !firmwareDownloadUrl.isEmpty()) {
      // Start OTA update
      performOtaUpdate(firmwareDownloadUrl);
      return;
    }

    if (action == "MANUAL") {
      // Direct update with URL
      if (doc.containsKey("url")) {
        firmwareDownloadUrl = (const char*)doc["url"];
        latestFirmwareVersion = doc.containsKey("version") 
            ? (const char*)doc["version"] 
            : currentFirmwareVersion;
        performOtaUpdate(firmwareDownloadUrl);
      }
      return;
    }
  }
}

/******** SENSOR FILTERING ********/
void updateSensorReadingBuffer(int percent) {
  lastSensorReadings[lastSensorReadingIndex] = percent;
  lastSensorReadingIndex = (lastSensorReadingIndex + 1) % SENSOR_BUFFER_SIZE;
  if (lastSensorReadingIndex == 0) sensorBufferFilled = true;
}

int getMedianSensorReading() {
  int count = sensorBufferFilled ? SENSOR_BUFFER_SIZE : lastSensorReadingIndex;
  if (count == 0) return lastValidPercent;

  int tmp[SENSOR_BUFFER_SIZE];
  for (int i = 0; i < count; i++) tmp[i] = lastSensorReadings[i];
  sortIntArray(tmp, count);
  return tmp[count / 2];
}

void updateDisplayValues(int targetPercent) {
  targetPercent = constrain(targetPercent, 0, 100);
  float cap = totalCapacityLiters();

  if (!displayInitialized) {
    displayPercent = targetPercent;
    displayLiter = cap * targetPercent / 100.0f;
    displayInitialized = true;
    return;
  }

  int diff = targetPercent - displayPercent;
  if (abs(diff) <= DISPLAY_PERCENT_MAX_STEP) {
    displayPercent = targetPercent;
  } else {
    displayPercent += (diff > 0) ? DISPLAY_PERCENT_MAX_STEP : -DISPLAY_PERCENT_MAX_STEP;
  }
  displayLiter = cap * displayPercent / 100.0f;
}

void ingestSensorReading(bool readOk, int rawPercent, float rawLiter) {
  if (readOk) {
    sensorFailCount = 0;
    lastValidPercent = rawPercent;
    lastValidLiter = rawLiter;
    sensorOk = true;
    updateSensorReadingBuffer(rawPercent);
  } else {
    sensorFailCount++;
    sensorOk = sensorFailCount < 3;
    updateSensorReadingBuffer(lastValidPercent);
  }
  updateDisplayValues(getMedianSensorReading());
}

void applyMotorStateDebounced(bool wantOn) {
  bool currentState = pumpIsOn();
  bool needsChange = (wantOn != currentState);
  
  if (!needsChange) {
    // State matches desired, reset debounce
    lastMotorStateChangeMs = 0;
    lastMotorStateApplied = wantOn;
    return;
  }
  
  // State change needed
  unsigned long now = millis();
  if (lastMotorStateChangeMs == 0) {
    // First time seeing this change request
    lastMotorStateChangeMs = now;
    return; // Wait for debounce period
  }
  
  // Check if debounce period has elapsed
  if (now - lastMotorStateChangeMs >= MOTOR_STATE_DEBOUNCE_MS) {
    // Apply the state change
    if (wantOn) pumpON();
    else pumpOFF();
    lastMotorStateApplied = wantOn;
    lastMotorStateChangeMs = 0; // Reset debounce
  }
}

const char* applyControlLogic(int percent, bool sensorHealthy) {
  if (!isSetupComplete()) {
    blockPumpUntilSetupComplete();
    return "setup_pending";
  }

  if (!sensorHealthy) {
    bool scheduleOn = false;
    if (scheduleMasterEnabled && timeReady()) scheduleOn = isWithinScheduleNow();

    if (manualPump && !userPumpHoldOff) {
      pumpON();
      return "manual";
    }
    if (scheduleOn && !userPumpHoldOff) {
      pumpON();
      return "schedule";
    }

    pumpOFF();
    return "sensor_fail";
  }

  if (isAtSafeOffLevel(percent)) {
    if (pumpIsOn()) pumpOFF();
    manualPump = false;
    pref.putBool("MANUAL", manualPump);
    autoDemand = false;
    autoModeLowStartMs = 0;
    autoModeHighStartMs = 0;
    return "safe_off_cutout";
  }

  if (offlineAutoEnabled && !userPumpHoldOff) {
    if (percent <= cutInPercent) {
      // Below cut-in: turn on only after stable low reading
      autoModeHighStartMs = 0;
      if (autoModeLowStartMs == 0) {
        autoModeLowStartMs = millis();
      }
      if (millis() - autoModeLowStartMs >= AUTO_MODE_STABLE_MS) {
        autoDemand = true;
      }
    } else {
      // Between cut-in and cut-out: keep autoDemand (cut-out safe-off handled above)
      autoModeLowStartMs = 0;
      autoModeHighStartMs = 0;
    }
  } else {
    autoDemand = false;
    autoModeLowStartMs = 0;
    autoModeHighStartMs = 0;
  }

  bool scheduleOn = false;
  if (scheduleMasterEnabled && timeReady()) scheduleOn = isWithinScheduleNow();

  bool wantOn = false;
  const char* note = "off";

  if (userPumpHoldOff) {
    wantOn = false;
    note = "user_off";
  } else if (manualPump) {
    wantOn = true;
    note = "manual";
  } else if (scheduleOn) {
    wantOn = true;
    note = "schedule";
  } else if (offlineAutoEnabled && autoDemand) {
    wantOn = true;
    note = "auto";
  }

  if (manualPump) {
    forcePumpState(wantOn);
  } else {
    applyMotorStateDebounced(wantOn);
  }

  return note;
}

void updateDailyRuntimeAndHistory(const char* currentMode) {
  int dk = currentDateKeyYYYYMMDD();
  if (dk != 0 && dk != todayKey) {
    todayKey = dk;
    todayRunMin = 0;
    pref.putInt("DKEY", todayKey);
    pref.putInt("DRUN", todayRunMin);
  }

  bool nowOn = pumpIsOn();

  if (!lastPumpState && nowOn) {
    pumpStartText = getDateTimeTextNow();
    pumpStartMode = (currentMode && currentMode[0]) ? String(currentMode) : "unknown";
    pumpStartMillis = millis();
    if (timeReady()) time(&pumpStartEpoch);
    else pumpStartEpoch = 0;
  }

  if (lastPumpState && !nowOn) {
    int sec = 0;
    if (pumpStartEpoch > 0 && timeReady()) {
      time_t endEpoch;
      time(&endEpoch);
      long diffSec = (long)difftime(endEpoch, pumpStartEpoch);
      if (diffSec < 0) diffSec = 0;
      sec = (int)diffSec;
    } else if (pumpStartMillis > 0) {
      sec = (int)((millis() - pumpStartMillis) / 1000UL);
    }

    if (sec > 0) {
      const int mins = (sec + 59) / 60;
      todayRunMin += mins;
      pref.putInt("DKEY", todayKey);
      pref.putInt("DRUN", todayRunMin);
    }

    String stopText = getDateTimeTextNow();
    if (pumpStartText.isEmpty()) pumpStartText = "unknown";
    if (stopText.isEmpty()) stopText = "unknown";
    if (pumpStartMode.isEmpty()) pumpStartMode = "unknown";

    // Log runs >= 1 second (short manual tests included)
    if (sec >= 1) {
      addHistoryItem(pumpStartText, stopText, sec, pumpStartMode);
      publishHistory();
    }

    pumpStartEpoch = 0;
    pumpStartMillis = 0;
    pumpStartText = "";
    pumpStartMode = "";
  }

  lastPumpState = nowOn;
}

// Line1: Tank:123L 45%   Line2: Motor:ON/OFF + WiFiFail|MqttFail|W Setup (16 chars each)
String lcdFormatTankLine(int percent, float currentLiter) {
  String l1 = "Tank:" + String((int)currentLiter) + "L " + String(percent) + "%";
  if (l1.length() > 16) {
    l1 = "T:" + String((int)currentLiter) + "L " + String(percent) + "%";
  }
  return l1.substring(0, 16);
}

String lcdConnectionHint() {
  if (!wifiConfigured) return "W Setup";
  if (portalMode && WiFi.status() != WL_CONNECTED) return "W Setup";
  if (!mqttLocked) return "W Setup";
  if (WiFi.status() != WL_CONNECTED) return "WiFiFail";
  if (mqttLocked && !mqtt.connected()) return "MqttFail";
  return "";
}

String lcdFormatMotorLine(bool motorOn, const String& hint) {
  String core = motorOn ? "ON" : "OFF";
  if (hint.isEmpty()) {
    String l2 = "Motor:" + core;
    return l2.substring(0, 16);
  }

  String l2 = "Motor:" + core + " " + hint;
  if (l2.length() <= 16) return l2;

  l2 = "M:" + core + " " + hint;
  return l2.substring(0, 16);
}

void lcdRender(int percent, float currentLiter) {
  const String hint = lcdConnectionHint();
  const String l1 = lcdFormatTankLine(percent, currentLiter);
  const String l2 = lcdFormatMotorLine(pumpIsOn(), hint);
  lcdPrint2Lines(l1, l2);
}

/******** HTML ********/
String wifiPage() {
  return R"rawliteral(
<!doctype html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>WiFi Setup</title>
<style>
body{font-family:Arial;background:#f3f5f7;padding:16px}
.card{max-width:600px;margin:auto;background:#fff;padding:16px;border-radius:12px;box-shadow:0 2px 8px rgba(0,0,0,.08)}
input,button,select{width:100%;padding:12px;margin-top:8px;margin-bottom:12px;border-radius:8px;border:1px solid #ccc;box-sizing:border-box}
button{background:#1677ff;color:#fff;border:none;font-weight:bold}
</style>
</head>
<body>
<div class="card">
<h2>Water Controller WiFi Setup</h2>
<form method="POST" action="/savewifi">
<input name="ssid" placeholder="WiFi Name (SSID)" required>
<input name="pass" placeholder="WiFi Password">
<button type="submit">Save WiFi</button>
</form>
<p><a href="/scanwifi">Scan WiFi JSON</a></p>
<p><a href="/resetwifi">Reset WiFi</a></p>
</div>
</body>
</html>
)rawliteral";
}

void handleRoot() {
  if (WiFi.status() != WL_CONNECTED) {
    server.send(200, "text/html", wifiPage());
    return;
  }

  String html = "<!doctype html><html><body>"
                "<h3>Water Controller Online</h3>"
                "<p>Local IP: " + WiFi.localIP().toString() + "</p>"
                "<p>MQTT: " + String(mqttLocked ? "Configured" : "Not configured") + "</p>"
                "<p><a href='/status'>Status JSON</a></p>"
                "<p><a href='/resetwifi'>Reset WiFi</a></p>"
                "</body></html>";
  server.send(200, "text/html", html);
}

void handleSaveWiFi() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");

  if (ssid.isEmpty()) {
    server.send(400, "text/html", "<h3>SSID invalid</h3>");
    return;
  }

  pref.putString("wifi_ssid", ssid);
  pref.putString("wifi_pass", pass);

  server.send(200, "text/html", "<h3>WiFi saved. Restarting...</h3>");
  delay(1200);
  ESP.restart();
}

void handleResetWiFi() {
  pref.putString("wifi_ssid", "");
  pref.putString("wifi_pass", "");

  wifiConfigured = false;
  wasConnectedOnce = false;
  firstConnectTryStart = 0;
  reconnectStart = 0;

  server.send(200, "text/html", "<h3>WiFi cleared. Restarting...</h3>");
  delay(1200);
  ESP.restart();
}

void handleScanWiFi() {
  int n = WiFi.scanNetworks();
  StaticJsonDocument<1024> doc;
  JsonArray arr = doc.createNestedArray("networks");

  for (int i = 0; i < n; i++) {
    JsonObject o = arr.createNestedObject();
    o["ssid"] = WiFi.SSID(i);
    o["rssi"] = WiFi.RSSI(i);
    o["secure"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleSaveMqtt() {
  if (mqttLocked) {
    server.send(403, "application/json", "{\"ok\":false,\"msg\":\"mqtt_locked\"}");
    return;
  }

  StaticJsonDocument<512> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"bad_json\"}");
    return;
  }

  String host = doc["mqttHost"] | "";
  int port = doc["mqttPort"] | 8883;
  String user = doc["mqttUser"] | "";
  String pass = doc["mqttPass"] | "";
  String dev  = doc["deviceId"] | "";

  if (host.isEmpty() || user.isEmpty() || pass.isEmpty() || dev.isEmpty()) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"invalid_mqtt\"}");
    return;
  }

  mqttHost = host;
  mqttPort = port;
  mqttUser = user;
  mqttPass = pass;
  deviceId = dev;
  mqttLocked = true;

  saveConfig();
  rebuildTopics();

  server.send(200, "application/json", "{\"ok\":true,\"msg\":\"mqtt_saved_locked\"}");
  delay(1200);
  ESP.restart();
}

void handleSaveTank() {
  StaticJsonDocument<512> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"bad_json\"}");
    return;
  }

  String type = doc["type"] | "";
  type.trim();
  type.toLowerCase();

  if (type == "round") {
    float radius = doc["radius"] | 0.0;
    float height = doc["height"] | 0.0;
    if (radius <= 0 || height <= 0) {
      server.send(400, "application/json", "{\"ok\":false,\"msg\":\"invalid_round\"}");
      return;
    }
    isRoundTank = true;
    tankR = radius;
    tankH = height;
  } else {
    float length = doc["length"] | 0.0;
    float width = doc["width"] | 0.0;
    float height = doc["height"] | 0.0;
    if (length <= 0 || width <= 0 || height <= 0) {
      server.send(400, "application/json", "{\"ok\":false,\"msg\":\"invalid_rect\"}");
      return;
    }
    isRoundTank = false;
    tankL = length;
    tankW = width;
    tankH = height;
  }

  saveConfig();
  server.send(200, "application/json", "{\"ok\":true,\"msg\":\"tank_saved\"}");
}

void handleSaveSetup() {
  StaticJsonDocument<256> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"bad_json\"}");
    return;
  }

  offlineAutoEnabled = doc["offlineAutoEnabled"] | offlineAutoEnabled;
  cutInPercent = doc["cutInPercent"] | cutInPercent;
  cutOutPercent = doc["cutOutPercent"] | cutOutPercent;

  cutInPercent = constrain(cutInPercent, 0, 100);
  cutOutPercent = constrain(cutOutPercent, 0, 100);

  if (cutInPercent >= cutOutPercent) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"cutin_must_be_less\"}");
    return;
  }

  saveConfig();
  server.send(200, "application/json", "{\"ok\":true,\"msg\":\"setup_saved\"}");
}

void handleSaveSchedule() {
  StaticJsonDocument<256> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"bad_json\"}");
    return;
  }

  if (doc.containsKey("schedulesActive")) {
    scheduleMasterEnabled = doc["schedulesActive"] | scheduleMasterEnabled;
  } else if (doc.containsKey("enabled")) {
    scheduleMasterEnabled = doc["enabled"] | scheduleMasterEnabled;
  } else if (doc.containsKey("scheduleEnabled")) {
    scheduleMasterEnabled = doc["scheduleEnabled"] | scheduleMasterEnabled;
  }

  if (doc.containsKey("startHour")) scheduleStartHour = doc["startHour"];
  else if (doc.containsKey("scheduleStartHour")) scheduleStartHour = doc["scheduleStartHour"];
  if (doc.containsKey("startMinute")) scheduleStartMinute = doc["startMinute"];
  else if (doc.containsKey("scheduleStartMinute")) scheduleStartMinute = doc["scheduleStartMinute"];
  if (doc.containsKey("stopHour")) scheduleStopHour = doc["stopHour"];
  else if (doc.containsKey("scheduleStopHour")) scheduleStopHour = doc["scheduleStopHour"];
  if (doc.containsKey("stopMinute")) scheduleStopMinute = doc["stopMinute"];
  else if (doc.containsKey("scheduleStopMinute")) scheduleStopMinute = doc["scheduleStopMinute"];

  scheduleStartHour = constrain(scheduleStartHour, 0, 23);
  scheduleStopHour = constrain(scheduleStopHour, 0, 23);
  scheduleStartMinute = constrain(scheduleStartMinute, 0, 59);
  scheduleStopMinute = constrain(scheduleStopMinute, 0, 59);

  if (scheduleCount < 1) scheduleCount = 1;
  schedules[0].startHour = scheduleStartHour;
  schedules[0].startMinute = scheduleStartMinute;
  schedules[0].stopHour = scheduleStopHour;
  schedules[0].stopMinute = scheduleStopMinute;
  if (doc.containsKey("enabled")) {
    schedules[0].enabled = doc["enabled"] | false;
  }

  syncScheduleEnabledFlag();
  saveConfig();
  server.send(200, "application/json", "{\"ok\":true,\"msg\":\"schedule_saved\"}");
}

void handleSaveSchedules() {
  StaticJsonDocument<768> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "application/json", "{\"ok\":false,\"msg\":\"bad_json\"}");
    return;
  }

  applySchedulesPayload(doc.as<JsonObject>());
  server.send(200, "application/json", "{\"ok\":true,\"msg\":\"schedules_saved\"}");
}

void handlePump() {
  StaticJsonDocument<128> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    String uri = server.uri();
    if (uri.endsWith("/on")) {
      if (!isSetupComplete()) {
        server.send(403, "application/json", "{\"ok\":false,\"msg\":\"setup_incomplete\"}");
        return;
      }
      if (rejectMotorOnAtSafeOff()) {
        server.send(403, "application/json", "{\"ok\":false,\"msg\":\"safe_off_cutout\"}");
        return;
      }
      userPumpHoldOff = false;
      manualPump = true;
      pref.putBool("MANUAL", manualPump);
      forcePumpState(true);
      server.send(200, "application/json", "{\"ok\":true,\"motor\":\"ON\"}");
      return;
    }
    if (uri.endsWith("/off")) {
      requestManualOff();
      server.send(200, "application/json", "{\"ok\":true,\"motor\":\"OFF\"}");
      return;
    }

    server.send(400, "application/json", "{\"ok\":false}");
    return;
  }

  String state = doc["state"] | "";
  state.trim();
  state.toUpperCase();

  float distanceCm = 0, waterHeightIn = 0, currentLiter = 0;
  int percent = lastValidPercent;
  bool readOk = readUltrasonic(distanceCm, waterHeightIn, percent, currentLiter);
  ingestSensorReading(readOk, readOk ? percent : lastValidPercent, readOk ? currentLiter : lastValidLiter);

  if (state == "ON") {
    if (!isSetupComplete()) {
      server.send(403, "application/json", "{\"ok\":false,\"msg\":\"setup_incomplete\"}");
      return;
    }

    if (rejectMotorOnAtSafeOff()) {
      server.send(403, "application/json", "{\"ok\":false,\"msg\":\"safe_off_cutout\"}");
      return;
    }

    userPumpHoldOff = false;
    manualPump = true;
    pref.putBool("MANUAL", manualPump);
    forcePumpState(true);
    server.send(200, "application/json", "{\"ok\":true,\"motor\":\"ON\"}");
    return;
  }

  if (state == "OFF") {
    requestManualOff();
    server.send(200, "application/json", "{\"ok\":true,\"motor\":\"OFF\"}");
    return;
  }

  server.send(400, "application/json", "{\"ok\":false,\"msg\":\"bad_state\"}");
}

void handleStatus() {
  float distanceCm = 0, waterHeightIn = 0, currentLiter = 0;
  int percent = lastValidPercent;
  bool ok = readUltrasonic(distanceCm, waterHeightIn, percent, currentLiter);
  ingestSensorReading(ok, ok ? percent : lastValidPercent, ok ? currentLiter : lastValidLiter);
  percent = displayPercent;
  currentLiter = displayLiter;

  StaticJsonDocument<768> doc;
  doc["deviceId"] = deviceId;
  doc["ip"] = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  doc["wifiConnected"] = WiFi.status() == WL_CONNECTED;
  doc["portalMode"] = portalMode;
  doc["mqttLocked"] = mqttLocked;
  doc["mqttConnected"] = mqtt.connected();
  doc["percent"] = percent;
  doc["liters"] = (int)currentLiter;
  doc["capacityLiters"] = (int)totalCapacityLiters();
  doc["motor"] = pumpIsOn() ? "ON" : "OFF";
  doc["tankType"] = isRoundTank ? "round" : "rectangular";
  doc["todayRunMin"] = todayRunMin;
  doc["offlineAutoEnabled"] = offlineAutoEnabled;
  doc["cutInPercent"] = cutInPercent;
  doc["cutOutPercent"] = cutOutPercent;
  doc["scheduleMasterEnabled"] = scheduleMasterEnabled;
  doc["scheduleEnabled"] = scheduleEnabled;
  doc["scheduleStartHour"] = scheduleStartHour;
  doc["scheduleStartMinute"] = scheduleStartMinute;
  doc["scheduleStopHour"] = scheduleStopHour;
  doc["scheduleStopMinute"] = scheduleStopMinute;
  doc["sensorOk"] = sensorOk;
  doc["setupComplete"] = isSetupComplete();
  doc["wifiConfigured"] = wifiConfigured;

  if (isRoundTank) {
    doc["radius"] = tankR;
    doc["height"] = tankH;
  } else {
    doc["length"] = tankL;
    doc["width"] = tankW;
    doc["height"] = tankH;
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleHistory() {
  StaticJsonDocument<1536> doc;
  doc["deviceId"] = deviceId;
  JsonArray arr = doc.createNestedArray("items");
  fillHistoryJson(arr);

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void registerRoutes() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/generate_204", HTTP_GET, handleRoot);
  server.on("/fwlink", HTTP_GET, handleRoot);
  server.on("/hotspot-detect.html", HTTP_GET, handleRoot);
  server.on("/ncsi.txt", HTTP_GET, handleRoot);
  server.on("/connecttest.txt", HTTP_GET, handleRoot);

  server.on("/savewifi", HTTP_POST, handleSaveWiFi);
  server.on("/resetwifi", HTTP_GET, handleResetWiFi);
  server.on("/scanwifi", HTTP_GET, handleScanWiFi);

  server.on("/save_mqtt", HTTP_POST, handleSaveMqtt);
  server.on("/save_tank", HTTP_POST, handleSaveTank);
  server.on("/save_setup", HTTP_POST, handleSaveSetup);
  server.on("/save_schedule", HTTP_POST, handleSaveSchedule);
  server.on("/save_schedules", HTTP_POST, handleSaveSchedules);

  server.on("/pump", HTTP_POST, handlePump);
  server.on("/pump/on", HTTP_GET, handlePump);
  server.on("/pump/off", HTTP_GET, handlePump);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/history", HTTP_GET, handleHistory);

  server.onNotFound(handleRoot);
}

void ensureServerStarted() {
  static bool started = false;
  if (started) return;
  registerRoutes();
  server.begin();
  started = true;
  Serial.println("[WEB] server started");
}

void startPortal() {
  if (portalMode) return;

  portalMode = true;

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(IPAddress(192,168,4,1), IPAddress(192,168,4,1), IPAddress(255,255,255,0));
  WiFi.softAP(AP_SSID, AP_PASS);

  IPAddress ip = WiFi.softAPIP();
  Serial.print("[PORTAL] AP IP: ");
  Serial.println(ip);

  lcdPrint2Lines("Setup WiFi", ip.toString());

  dnsServer.start(DNS_PORT, "*", ip);
  ensureServerStarted();
}

void stopPortalIfSafe() {
  if (!portalMode) return;
  if (WiFi.status() != WL_CONNECTED) return;
  if (!mqttLocked) return;

  Serial.println("[PORTAL] Closing AP");
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  portalMode = false;
}

void beginSavedWiFi() {
  String ssid = pref.getString("wifi_ssid", "");
  String pass = pref.getString("wifi_pass", "");

  if (ssid.isEmpty()) {
    wifiConfigured = false;
    return;
  }

  wifiConfigured = true;
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
  firstConnectTryStart = millis();
}

void tryWiFiReconnect() {
  if (!wifiConfigured) return;
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastWiFiTry < 20000) return;
  lastWiFiTry = now;

  String ssid = pref.getString("wifi_ssid", "");
  String pass = pref.getString("wifi_pass", "");

  Serial.println("[WIFI] reconnect...");
  WiFi.disconnect(false, false);
  WiFi.mode(portalMode ? WIFI_AP_STA : WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
}

void handleWiFiStateLogic() {
  if (!wifiConfigured) return;

  if (WiFi.status() == WL_CONNECTED) {
    if (!wasConnectedOnce) Serial.println("[WIFI] First successful connect");
    wasConnectedOnce = true;
    reconnectStart = 0;
    ensureServerStarted();
    stopPortalIfSafe();
    return;
  }

  unsigned long now = millis();

  if (!wasConnectedOnce) {
    if (firstConnectTryStart == 0) firstConnectTryStart = now;
    if (now - firstConnectTryStart >= 30000) {
      Serial.println("[WIFI] First connect fail > 30s -> Portal");
      startPortal();
    }
    return;
  }

  if (reconnectStart == 0) reconnectStart = now;
  if (now - reconnectStart >= 120000UL) {
    Serial.println("[WIFI] Reconnect fail > 2m -> Portal");
    startPortal();
  }
}

void mqttReconnect() {
  if (!mqttLocked) return;
  if (mqtt.connected()) return;
  if (WiFi.status() != WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastMqttTry < 10000) return;
  lastMqttTry = now;

  if (MQTT_TLS_INSECURE) tlsClient.setInsecure();
  tlsClient.setTimeout(2);
  mqtt.setServer(mqttHost.c_str(), mqttPort);

  uint64_t chipid = ESP.getEfuseMac();
  String clientId = "esp32-" + deviceId + "-" + String((uint32_t)(chipid >> 32), HEX);

  StaticJsonDocument<128> willDoc;
  willDoc["deviceId"] = deviceId;
  willDoc["online"] = false;
  char willMsg[128];
  serializeJson(willDoc, willMsg, sizeof(willMsg));

  bool ok = mqtt.connect(
    clientId.c_str(),
    mqttUser.c_str(),
    mqttPass.c_str(),
    T_STATUS.c_str(),
    1,
    true,
    willMsg
  );

  if (ok) {
    mqtt.subscribe(T_CMD_MOTOR.c_str(), 1);
    mqtt.subscribe(T_CMD_CONFIG.c_str(), 1);
    mqtt.subscribe(T_CFG_TANK.c_str(), 1);
    mqtt.subscribe(T_CFG_AUTO.c_str(), 1);
    mqtt.subscribe(T_CFG_SCHEDULE.c_str(), 1);
    mqtt.subscribe(("water/" + deviceId + "/#").c_str(), 1);

    publishCurrentStatusNow("boot");
    publishHistory();
    publishMeta(true);
    stopPortalIfSafe();
  } else {
    mqtt.disconnect();
  }
}

/******** BLE SETUP HELPERS ********/
void bleNotify(const String& msg) {
  Serial.print("[BLE] ");
  Serial.println(msg);
  if (bleTxChar) {
    bleTxChar->setValue(msg.c_str());
    bleTxChar->notify();
  }
}

bool applyBleSetupJson(const String& jsonText) {
  StaticJsonDocument<1024> doc;
  DeserializationError err = deserializeJson(doc, jsonText);
  if (err) return false;

  String cmd = doc["cmd"] | "wifi";
  cmd.trim();
  cmd.toLowerCase();

  if (cmd == "ping") {
    bleNotify("pong");
    return true;
  }

  // App requests nearby WiFi list (ESP scan — works when phone scan is empty)
  if (cmd == "wifi_scan" || cmd == "scan_wifi") {
    bleNotify("WiFi scanning...");
    WiFi.mode(WIFI_STA);
    delay(120);
    int n = WiFi.scanNetworks(false, true);
    StaticJsonDocument<1536> doc;
    JsonArray arr = doc.createNestedArray("networks");

    for (int i = 0; i < n; i++) {
      String ssid = WiFi.SSID(i);
      ssid.trim();
      if (ssid.isEmpty()) continue;

      bool exists = false;
      for (JsonVariant v : arr) {
        if (v.as<String>() == ssid) {
          exists = true;
          break;
        }
      }
      if (!exists) arr.add(ssid);
      if (arr.size() >= 18) break;
    }

    WiFi.scanDelete();

    String out;
    serializeJson(doc, out);
    String msg = String("WIFI_LIST:") + out;
    if (msg.length() <= 480) {
      bleNotify(msg);
    } else {
      bleNotify("WIFI_LIST:{\"networks\":[]}");
    }
    return true;
  }

  // Step-1: WiFi setup via BLE
  if (cmd == "wifi" || cmd == "setup") {
    String ssid = doc["ssid"] | "";
    String wifiPass = doc["pass"] | "";
    ssid.trim();

    if (ssid.isEmpty()) {
      bleNotify("WiFi SSID missing");
      return true;
    }

    pref.putString("wifi_ssid", ssid);
    pref.putString("wifi_pass", wifiPass);
    wifiConfigured = true;

    // Do NOT accept MQTT in WiFi payload (your flow is WiFi first, then MQTT)
    saveConfig();

    bleNotify("WiFi info received. Connecting...");
    lcdPrint2Lines("WiFi Connect", "Please wait");

    WiFi.disconnect(true, true);
    delay(300);
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), wifiPass.c_str());

    unsigned long startMs = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startMs < 30000UL) {
      delay(500);
      Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
      wifiConfigured = true;
      wasConnectedOnce = true;
      firstConnectTryStart = 0;
      reconnectStart = 0;
      ensureServerStarted();

      String ip = WiFi.localIP().toString();
      lcdPrint2Lines("WiFi Connect", "Successful");
      bleNotify("WIFI_OK:" + ip);
    } else {
      lcdPrint2Lines("WiFi Failed", "Open Portal");
      bleNotify("WIFI_FAIL: Check SSID/pass (2.4GHz)");
      startPortal();
    }
    return true;
  }

  // Step-2: MQTT setup via BLE (after WiFi OK)
  if (cmd == "mqtt") {
    String host = doc["mqttHost"] | "";
    int port = doc["mqttPort"] | 8883;
    String user = doc["mqttUser"] | "";
    String mpass = doc["mqttPass"] | "";
    String dev = doc["deviceId"] | "";
    host.trim();
    user.trim();
    mpass.trim();
    dev.trim();

    if (host.isEmpty() || user.isEmpty() || mpass.isEmpty() || dev.isEmpty()) {
      bleNotify("MQTT info missing");
      return true;
    }

    mqttHost = host;
    mqttPort = port;
    mqttUser = user;
    mqttPass = mpass;
    deviceId = dev;
    mqttLocked = true;
    saveConfig();
    rebuildTopics();
    blockPumpUntilSetupComplete();

    bleNotify("MQTT saved");
    lcdPrint2Lines("MQTT Saved", "Connecting...");

    // Try immediate connect if WiFi is ready (loop will also retry)
    mqttReconnect();
    return true;
  }

  bleNotify("Unknown cmd");
  return true;
}

class SetupRxCallbacks : public NimBLECharacteristicCallbacks {
  // NimBLE-Arduino callback signature differs across versions.
  // Implement both variants so this sketch compiles on old/new NimBLE.
  void onWrite(NimBLECharacteristic* pCharacteristic) {
    handleWrite(pCharacteristic);
  }

#if defined(NIMBLE_VERSION) || defined(NIMBLE_CPP) || defined(CONFIG_BT_NIMBLE_ENABLED)
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) {
    (void)connInfo;
    handleWrite(pCharacteristic);
  }
#endif

  void handleWrite(NimBLECharacteristic* pCharacteristic) {
    std::string value = pCharacteristic->getValue();
    if (value.empty()) return;

    String part;
    part.reserve(value.size() + 1);
    for (size_t i = 0; i < value.size(); i++) part += (char)value[i];

    bleRxBuffer += part;
    bleRxBuffer.trim();

    if (bleRxBuffer.length() > 1400) {
      bleRxBuffer = "";
      bleNotify("Payload too large");
      return;
    }

    if (!bleRxBuffer.startsWith("{")) {
      bleRxBuffer = "";
      bleNotify("Bad payload");
      return;
    }

    if (applyBleSetupJson(bleRxBuffer)) {
      bleRxBuffer = "";
    }
  }
};

void startBleSetup() {
  NimBLEDevice::init(BLE_DEVICE_NAME);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  NimBLEServer* serverBle = NimBLEDevice::createServer();
  NimBLEService* service = serverBle->createService(BLE_SERVICE_UUID);

  NimBLECharacteristic* rx = service->createCharacteristic(
    BLE_RX_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  rx->setCallbacks(new SetupRxCallbacks());

  bleTxChar = service->createCharacteristic(
    BLE_TX_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );
  bleTxChar->setValue("WaterPump BLE Ready");

  service->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_SERVICE_UUID);
  adv->setName(BLE_DEVICE_NAME);
  adv->start();
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pumpOFF();

  lcd.begin(16, 2);
  lcdPrint2Lines("Booting...", "");

  loadConfig();
  if (!isSetupComplete()) {
    blockPumpUntilSetupComplete();
    pref.putBool("MANUAL", false);
  }
  mqtt.setCallback(onMqttMessage);
  mqtt.setKeepAlive(15);
  mqtt.setSocketTimeout(2);
  mqtt.setBufferSize(2048);

  startBleSetup();
  beginSavedWiFi();

  lcdPrint2Lines("Tank:0L 0%", wifiConfigured ? "Motor:OFF ..." : "Motor:OFF W Setup");
}

void loop() {
  handleWiFiStateLogic();
  tryWiFiReconnect();

  if (portalMode) {
    dnsServer.processNextRequest();
  }
  server.handleClient();

  if (WiFi.status() == WL_CONNECTED && !ntpStarted) {
    setupTimeNTP();
  }

  unsigned long now = millis();

  float distanceCm = 0, waterHeightIn = 0, currentLiter = 0;
  int percent = lastValidPercent;

  bool readOk = readUltrasonic(distanceCm, waterHeightIn, percent, currentLiter);
  ingestSensorReading(readOk, readOk ? percent : lastValidPercent, readOk ? currentLiter : lastValidLiter);

  const char* note = applyControlLogic(displayPercent, sensorOk);
  updateDailyRuntimeAndHistory(note);
  lcdRender(displayPercent, displayLiter);

  if (WiFi.status() == WL_CONNECTED) {
    mqttReconnect();
    mqtt.loop();
  }

  bool mqttOK = mqtt.connected();

  // Check for OTA updates every 24 hours
  if (mqttOK) {
    checkForOtaUpdate();
  }

  if (mqttLocked && mqttOK && (now - lastSensorMs >= 30000)) {
    lastSensorMs = now;
    publishSensor(displayPercent, displayLiter);
  }

  if (mqttLocked && mqttOK && (now - lastStatusMs >= 5000)) {
    lastStatusMs = now;
    publishStatus(true, displayPercent, displayLiter, note[0] ? note : "heartbeat");
  }

  if (mqttLocked && mqttOK && (now - lastMetaPublishMs >= 10000)) {
    lastMetaPublishMs = now;
    publishMeta(false);
  }

  delay(200);
}

