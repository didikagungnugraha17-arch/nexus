#include <Arduino.h>
#include <cstring>
#include <vector>
#include <WiFi.h>
#include <WiFiManager.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <RTClib.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MLX90614.h>

// ============================================================================
// 1. KONFIGURASI JARINGAN, ENDPOINT CLOUD, & PIN HARDWARE ACUAN
// ============================================================================
static const char* AP_SETUP_SSID = "NEXUS_BOT_SETUP";
static const char* AP_SETUP_PASS = "12080517";

// Endpoint MCC Juri (Dosen) - Sesuaikan path tim jika perlu (mis. team15 atau team27)
static const char* FIREBASE_MCC_URL =
  "https://robotapi-693ab-default-rtdb.asia-southeast1.firebasedatabase.app/missions/team27.json";
static const float BATAS_SUHU_C = 45.0f;

// Konfigurasi Hotspot Dosen (Pola HotspotDosen.h)
static const float BATAS_SUHU_HOTSPOT_C = 45.0f;
static const unsigned long JEDA_KIRIM_HOTSPOT_MS = 2000UL;

// Broker & Topik MQTT (Sinkron 100% dengan index.html)
static const char* BROKER_HOST         = "broker.emqx.io";
static const uint16_t BROKER_PORT      = 1883;
static const char* MQTT_TOPIC_COMMAND  = "nexus/nx-94b2/cmd";
static const char* MQTT_TOPIC_STATE    = "nexus/nx-94b2/telemetry";
static const char* MQTT_AUTH_TOKEN     = "123456789";

// Pin Sistem & Baterai
constexpr uint8_t PIN_RESET_WIFI = 15;
constexpr uint8_t PIN_BAT_ADC    = 34;

// Pin Servo (Capit & Lengan Naik-Turun)
constexpr uint8_t PIN_SERVO_CAPIT      = 18;
constexpr uint8_t PIN_SERVO_NAIK_TURUN = 23;

// Pin Driver Motor L298N (Kiri = IN1/IN2/ENA | Kanan = IN3/IN4/ENB)
constexpr uint8_t IN1 = 26;
constexpr uint8_t IN2 = 27;
constexpr uint8_t ENA = 25;
constexpr uint8_t IN3 = 32;
constexpr uint8_t IN4 = 33;
constexpr uint8_t ENB = 14;

// Pin I2C Tunggal (OLED 0x3C, RTC DS3231 0x68, MLX90614 0x5A)
constexpr uint8_t PIN_SDA = 21;
constexpr uint8_t PIN_SCL = 22;

// Pin SPI MicroSD (VSPI)
constexpr uint8_t SD_CS   = 5;
constexpr uint8_t SD_SCK  = 13;
constexpr uint8_t SD_MISO = 19;
constexpr uint8_t SD_MOSI = 4;

// Konfigurasi OLED & Batas Sudut Servo
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C

constexpr int SUDUT_MIN          = 15;
constexpr int SUDUT_MAX          = 165;
constexpr int CAPIT_BUKA_SUDUT   = 140;
constexpr int CAPIT_TUTUP_SUDUT  = 35;
constexpr int DEFAULT_SERVO_STEP = 3;

// Parameter Kendali Gerak & Timer
constexpr unsigned long MIN_DRIVE_BURST_MS = 80UL;
constexpr int MIN_TAP_PWM_DRIVE          = 110;
constexpr int MIN_TAP_PWM_TURN           = 100;

constexpr unsigned long CMD_WATCHDOG_MS    = 1800UL;
constexpr unsigned long SENSOR_PERIOD_MS   = 1000UL;
constexpr unsigned long OLED_PERIOD_MS     = 1200UL;
constexpr unsigned long LOG_SAVE_PERIOD_MS = 5000UL;
constexpr unsigned long STATE_PUBLISH_MS   = 1000UL;
constexpr unsigned long STATUS_PRINT_MS    = 5000UL;

// Set 1 saat pertama kali sinkronisasi jam dari laptop, lalu ubah ke 0 agar RTC tidak reset saat reboot
constexpr uint8_t SYNC_RTC_FROM_LAPTOP = 1;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  constexpr uint8_t CH_MOTOR_L = ENA;
  constexpr uint8_t CH_MOTOR_R = ENB;
  inline void initMotorPwm() {
    ledcAttach(ENA, 1000, 8);
    ledcAttach(ENB, 1000, 8);
  }
#else
  constexpr uint8_t CH_MOTOR_L = 4;
  constexpr uint8_t CH_MOTOR_R = 5;
  inline void initMotorPwm() {
    ledcSetup(CH_MOTOR_L, 1000, 8);
    ledcAttachPin(ENA, CH_MOTOR_L);
    ledcSetup(CH_MOTOR_R, 1000, 8);
    ledcAttachPin(ENB, CH_MOTOR_R);
  }
#endif

// ============================================================================
// 2. OBJEK PERANGKAT KERAS & STATUS GLOBAL
// ============================================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_MLX90614 irTempSensor;
RTC_DS3231 clockModule;
SPIClass sdSPI(VSPI);

Servo servoCapit;
Servo servoNaikTurun;

WiFiManager captivePortal;
WiFiClient tcpMqttSocket;
PubSubClient mqttLink(tcpMqttSocket);
WebServer logHttpServer(8080);

portMUX_TYPE driveMux = portMUX_INITIALIZER_UNLOCKED;

struct DriveCommandState {
  int motionCode = 0;       // 0: STOP, 1: ATAS, 2: BAWAH, 3: KIRI, 4: KANAN
  int armDir = 0;           // 0: diam, 1: NAIK, -1: TURUN
  int gripDir = 0;          // 0: diam, 1: BUKA, -1: TUTUP
  int gripForcePct = 50;
  bool gripForceUpdated = false;
  int speedPwm = 180;
  int servoStep = DEFAULT_SERVO_STEP;
  unsigned long updatedAtMs = 0;
  bool safetyLocked = false;
};

struct SystemRuntimeState {
  bool oledReady = false;
  bool rtcReady = false;
  bool rtcFallbackTime = false;
  bool mlxReady = false;
  bool sdReady = false;
  bool netConnected = false;
  bool tempValid = false;
  bool titikPanas = false;
  volatile bool portalRequested = false;

  String activeCsvPath = "";
  unsigned long sampleCounter = 0;

  float objectTempC = NAN;
  float ambientTempC = NAN;
  char dateText[12] = "2026-12-03";
  char timeText[10] = "00:00:00";

  bool hotspotDilaporkan = false;
  unsigned long lastHotspotRetryMs = 0;
  String lastMisiTerkirim = "";
  String pendingMccEvent = "";
  unsigned long lastMqttAttemptMs = 0;
};

DriveCommandState driveCmd;
SystemRuntimeState sysState;

volatile int sudutCapit = 90;
volatile int sudutNaikTurun = 90;
bool gripForceInitialized = false;

unsigned long _lastKirimHotspotDosenMs = 0;
bool _statusHotspotTerakhir = false;

// ============================================================================
// 3. UTILITAS FAILSAFE & PARSER PERINTAH
// ============================================================================
void engageSafetyStop() {
  portENTER_CRITICAL(&driveMux);
  driveCmd.motionCode = 0;
  driveCmd.armDir = 0;
  driveCmd.gripDir = 0;
  driveCmd.safetyLocked = true;
  portEXIT_CRITICAL(&driveMux);
}

void clearCommandOnReconnect() {
  portENTER_CRITICAL(&driveMux);
  driveCmd.motionCode = 0;
  driveCmd.armDir = 0;
  driveCmd.gripDir = 0;
  driveCmd.updatedAtMs = millis();
  driveCmd.safetyLocked = false;
  portEXIT_CRITICAL(&driveMux);
}

int decodeMotion(const char* raw) {
  if (!raw) return 0;
  if (strcasecmp(raw, "ATAS") == 0 || strcasecmp(raw, "maju") == 0 || strcmp(raw, "1") == 0) return 1;
  if (strcasecmp(raw, "BAWAH") == 0 || strcasecmp(raw, "mundur") == 0 || strcmp(raw, "2") == 0) return 2;
  if (strcasecmp(raw, "KIRI") == 0 || strcasecmp(raw, "kiri") == 0 || strcmp(raw, "3") == 0) return 3;
  if (strcasecmp(raw, "KANAN") == 0 || strcasecmp(raw, "kanan") == 0 || strcmp(raw, "4") == 0) return 4;
  return 0;
}

int decodeHoldValue(JsonVariant val, const char* posWord, const char* negWord) {
  if (val.is<int>()) {
    int v = val.as<int>();
    if (v > 0) return 1;
    if (v < 0) return -1;
    return 0;
  }
  const char* raw = val | "";
  if (strcasecmp(raw, posWord) == 0 || strcmp(raw, "1") == 0) return 1;
  if (strcasecmp(raw, negWord) == 0 || strcmp(raw, "2") == 0 || strcmp(raw, "-1") == 0) return -1;
  return 0;
}

// ============================================================================
// 4. TELEMETRI MQTT, KONTROL MASUK, & WIFIMANAGER
// ============================================================================
bool publishTelemetryPacket() {
  if (WiFi.status() != WL_CONNECTED || !mqttLink.connected()) {
    return false;
  }

  int rawAdc = analogRead(PIN_BAT_ADC);
  float batV = (rawAdc > 1200) ? ((rawAdc / 4095.0f) * 3.3f * 2.0f) : 8.10f;
  int batPct = constrain(map((int)(batV * 100), 640, 840, 0, 100), 0, 100);

  String rtcFull = String(sysState.dateText) + " " + String(sysState.timeText);

  JsonDocument payloadDoc;
  payloadDoc["online"]       = true;
  payloadDoc["uptime"]       = millis();
  payloadDoc["ip"]           = WiFi.localIP().toString();
  payloadDoc["rssi"]         = WiFi.RSSI();
  payloadDoc["date"]         = sysState.dateText;
  payloadDoc["time"]         = sysState.timeText;
  payloadDoc["rtc"]          = rtcFull;
  payloadDoc["mlx_ok"]       = sysState.mlxReady;
  payloadDoc["rtc_ok"]       = sysState.rtcReady;
  payloadDoc["sd_ok"]        = sysState.sdReady;
  payloadDoc["hot_spot"]     = sysState.titikPanas;
  payloadDoc["obj"]          = isnan(sysState.objectTempC) ? 0.0f : round(sysState.objectTempC * 100.0f) / 100.0f;
  payloadDoc["amb"]          = isnan(sysState.ambientTempC) ? 0.0f : round(sysState.ambientTempC * 100.0f) / 100.0f;
  payloadDoc["bat_v"]        = round(batV * 100.0f) / 100.0f;
  payloadDoc["bat_pct"]      = batPct;
  payloadDoc["low_bat"]      = (batPct < 15);
  payloadDoc["sd_rows"]      = sysState.sampleCounter;
  payloadDoc["log"]          = sysState.activeCsvPath;
  payloadDoc["arm_angle"]    = sudutNaikTurun;
  payloadDoc["grip_force"]   = driveCmd.gripForcePct;
  payloadDoc["grip_state"]   = (sudutCapit <= 90) ? "CLOSE" : "OPEN";

  char outBuf[512];
  size_t outLen = serializeJson(payloadDoc, outBuf);
  return mqttLink.publish(MQTT_TOPIC_STATE, outBuf, outLen);
}

void handleMqttIncoming(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, MQTT_TOPIC_COMMAND) != 0) return;

  JsonDocument cmdDoc;
  if (deserializeJson(cmdDoc, payload, len)) return;

  const char* token = cmdDoc["key"] | "";
  if (strcmp(token, MQTT_AUTH_TOKEN) != 0) {
    Serial.println("[MQTT] Akses ditolak: token tidak cocok");
    return;
  }

  const char* modeAction = cmdDoc["action"] | "";
  if (strcmp(modeAction, "wifi_setup") == 0) {
    engageSafetyStop();
    sysState.portalRequested = true;
    Serial.println("[MQTT] Membuka portal konfigurasi WiFi");
    return;
  }

  portENTER_CRITICAL(&driveMux);
  int mCode = cmdDoc.containsKey("dir")
                ? decodeMotion(cmdDoc["dir"] | "STOP")
                : driveCmd.motionCode;

  int aDir = cmdDoc.containsKey("arm_hold")
               ? decodeHoldValue(cmdDoc["arm_hold"], "naik", "turun")
               : (cmdDoc.containsKey("arm") ? decodeHoldValue(cmdDoc["arm"], "naik", "turun") : driveCmd.armDir);

  int gDir = cmdDoc.containsKey("grip_hold")
               ? decodeHoldValue(cmdDoc["grip_hold"], "buka", "tutup")
               : (cmdDoc.containsKey("capit") ? decodeHoldValue(cmdDoc["capit"], "buka", "tutup") : driveCmd.gripDir);

  int pwmVal = cmdDoc.containsKey("speed")
                 ? constrain((int)(cmdDoc["speed"] | 180), 0, 255)
                 : (cmdDoc.containsKey("pwm") ? constrain((int)(cmdDoc["pwm"] | 180), 0, 255) : driveCmd.speedPwm);

  int stepVal = cmdDoc.containsKey("step")
                  ? constrain((int)(cmdDoc["step"] | DEFAULT_SERVO_STEP), 1, 15)
                  : driveCmd.servoStep;

  bool hasGripForce = !cmdDoc["grip_force"].isNull();
  int newGripForce = hasGripForce ? constrain((int)cmdDoc["grip_force"], 0, 100) : driveCmd.gripForcePct;

  driveCmd.motionCode = mCode;
  driveCmd.armDir = aDir;
  driveCmd.gripDir = gDir;
  driveCmd.speedPwm = pwmVal;
  driveCmd.servoStep = stepVal;

  if (hasGripForce) {
    if (!gripForceInitialized) {
      driveCmd.gripForcePct = newGripForce;
      gripForceInitialized = true;
    } else if (newGripForce != driveCmd.gripForcePct) {
      driveCmd.gripForcePct = newGripForce;
      if (gDir == 0) {
        driveCmd.gripForceUpdated = true;
      }
    }
  }

  driveCmd.updatedAtMs = millis();
  driveCmd.safetyLocked = false;
  portEXIT_CRITICAL(&driveMux);

  if (!cmdDoc["mcc_event"].isNull()) {
    String cmdMisi = cmdDoc["mcc_event"].as<String>();
    if (cmdMisi.length() > 0) {
      sysState.lastMisiTerkirim = cmdMisi;
      sysState.pendingMccEvent = cmdMisi;
    }
  }
}

void setupNetworkManager() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  captivePortal.setConfigPortalTimeout(180);

  bool ok = (AP_SETUP_PASS && strlen(AP_SETUP_PASS) >= 8)
                ? captivePortal.autoConnect(AP_SETUP_SSID, AP_SETUP_PASS)
                : captivePortal.autoConnect(AP_SETUP_SSID);

  if (!ok) {
    ESP.restart();
  }

  WiFi.setSleep(false);
  sysState.netConnected = (WiFi.status() == WL_CONNECTED);
  Serial.println("Terhubung ke jaringan | IP: " + WiFi.localIP().toString());
}

bool runReconfigPortal() {
  sysState.portalRequested = false;
  engageSafetyStop();

  if (mqttLink.connected()) {
    mqttLink.disconnect();
  }

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  captivePortal.setConfigPortalTimeout(180);

  Serial.printf("[WIFI] Portal aktif: %s\n", AP_SETUP_SSID);
  bool connectedNew = (AP_SETUP_PASS && strlen(AP_SETUP_PASS) >= 8)
                          ? captivePortal.startConfigPortal(AP_SETUP_SSID, AP_SETUP_PASS)
                          : captivePortal.startConfigPortal(AP_SETUP_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  sysState.netConnected = (WiFi.status() == WL_CONNECTED);

  if (connectedNew && sysState.netConnected) {
    sysState.lastMqttAttemptMs = 0;
    Serial.println("Jaringan baru aktif | IP: " + WiFi.localIP().toString());
    return true;
  }

  Serial.println("[WIFI] Portal ditutup tanpa koneksi baru");
  return false;
}

void setupMqttClient() {
  tcpMqttSocket.setNoDelay(true);
  mqttLink.setServer(BROKER_HOST, BROKER_PORT);
  mqttLink.setBufferSize(1024);
  mqttLink.setKeepAlive(10);
  mqttLink.setSocketTimeout(1);
  mqttLink.setCallback(handleMqttIncoming);
  clearCommandOnReconnect();
}

void maintainMqttConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    sysState.netConnected = false;
    if (!driveCmd.safetyLocked) {
      engageSafetyStop();
    }
    return;
  }
  sysState.netConnected = true;

  if (!mqttLink.connected()) {
    if (!driveCmd.safetyLocked) {
      engageSafetyStop();
    }
    unsigned long now = millis();
    if (now - sysState.lastMqttAttemptMs >= 1500UL) {
      sysState.lastMqttAttemptMs = now;
      String clientName = "nexus-node-" + String((uint32_t)ESP.getEfuseMac(), HEX);
      if (mqttLink.connect(clientName.c_str())) {
        tcpMqttSocket.setNoDelay(true);
        clearCommandOnReconnect();
        mqttLink.subscribe(MQTT_TOPIC_COMMAND, 0);
        Serial.println("[MQTT] Broker terhubung & kontrol dinetralkan | IP: " + WiFi.localIP().toString());
        publishTelemetryPacket();
      }
    }
    return;
  }

  mqttLink.loop();
}

// ============================================================================
// 5. NOTIFIKASI MCC JURI FIREBASE (POLA HOTSPOTDOSEN.H - SUHU >= 45 C)
// ============================================================================
bool kirimPatchHotspotDosen(bool aktif) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[DOSEN-FB] WiFi belum terhubung, lewati kirim hotspot");
    return false;
  }

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  http.setTimeout(3000);
  http.begin(client, FIREBASE_MCC_URL);
  http.addHeader("Content-Type", "application/json");

  String payload = aktif ? "{\"hotspot\":true}" : "{\"hotspot\":false}";
  int httpResponseCode = http.PATCH(payload);

  bool ok = false;
  if (httpResponseCode > 0) {
    Serial.printf("[DOSEN-FB] HTTP %d (%s)\n", httpResponseCode, payload.c_str());
    ok = (httpResponseCode >= 200 && httpResponseCode < 300);
  } else {
    Serial.printf("[DOSEN-FB] Gagal kirim: %s (%d)\n",
                  http.errorToString(httpResponseCode).c_str(), httpResponseCode);
  }

  http.end();
  return ok;
}

void prosesHotspotDosen(float suhuObjek, bool sensorValid) {
  if (!sensorValid || isnan(suhuObjek)) return;

  bool kondisiHotspot = (suhuObjek >= BATAS_SUHU_HOTSPOT_C);
  unsigned long sekarang = millis();

  if (kondisiHotspot) {
    if (!_statusHotspotTerakhir || (sekarang - _lastKirimHotspotDosenMs >= JEDA_KIRIM_HOTSPOT_MS)) {
      _lastKirimHotspotDosenMs = sekarang;
      if (kirimPatchHotspotDosen(true)) {
        _statusHotspotTerakhir = true;
        sysState.hotspotDilaporkan = true;
      }
    }
  } else {
    if (_statusHotspotTerakhir && (sekarang - _lastKirimHotspotDosenMs >= 2000UL)) {
      _lastKirimHotspotDosenMs = sekarang;
      if (kirimPatchHotspotDosen(false)) {
        _statusHotspotTerakhir = false;
        sysState.hotspotDilaporkan = false;
      }
    }
  }
}

void updateHotspotAlert() {
  prosesHotspotDosen(sysState.objectTempC, sysState.tempValid);
}

// ============================================================================
// 6. TAMPILAN OLED (SESUAI PROGRAM ACUAN), SENSOR MLX90614, & RTC DS3231
// ============================================================================
void tampilMonitoringOled() {
  if (!sysState.oledReady) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.print("BATAS AMAN: <45C ");
  display.print(sysState.sdReady ? "[SD]" : "[NO-SD]");
  display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

  display.setCursor(0, 14);
  display.print("OBJ:");
  display.setTextSize(2);
  display.setCursor(26, 12);
  if (sysState.mlxReady && sysState.tempValid && !isnan(sysState.objectTempC)) {
    display.print(sysState.objectTempC, 1);
    display.print("C");
  } else {
    display.print("ERR");
  }

  display.setTextSize(1);
  display.setCursor(92, 13);
  display.print("AMB");
  display.setCursor(92, 22);
  if (sysState.mlxReady && sysState.tempValid && !isnan(sysState.ambientTempC)) {
    display.print(sysState.ambientTempC, 1);
  } else {
    display.print("--");
  }

  if (sysState.titikPanas) {
    display.fillRect(0, 30, 128, 11, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(3, 32);
    display.print("TITIK PANAS TERDETEKSI");
    display.setTextColor(SSD1306_WHITE);
  } else {
    display.drawRect(0, 30, 128, 11, SSD1306_WHITE);
    display.setCursor(16, 32);
    display.print("SUHU AMAN (<45 C)");
  }

  display.setCursor(0, 45);
  display.print("TGL: ");
  display.println(sysState.dateText);
  display.setCursor(0, 55);
  display.print("JAM: ");
  display.println(sysState.timeText);

  display.display();
}

void initIrSensor() {
  sysState.mlxReady = irTempSensor.begin(0x5A, &Wire);
  Serial.println(sysState.mlxReady ? "MLX90614 SIAP" : "MLX90614 TIDAK TERDETEKSI");
}

bool readIrTemperature() {
  Wire.beginTransmission(0x5A);
  bool mlxAck = (Wire.endTransmission() == 0);
  if (!mlxAck) {
    sysState.mlxReady = false;
    sysState.tempValid = false;
    sysState.objectTempC = NAN;
    sysState.ambientTempC = NAN;
    sysState.titikPanas = false;
    return false;
  }

  if (!sysState.mlxReady) {
    sysState.mlxReady = irTempSensor.begin(0x5A, &Wire);
  }

  float ambC = irTempSensor.readAmbientTempC();
  float objC = irTempSensor.readObjectTempC();

  bool valid = !isnan(ambC) && !isnan(objC) &&
               objC > -70.0f && objC < 380.0f &&
               ambC > -40.0f && ambC < 125.0f;

  if (!valid) {
    sysState.mlxReady = false;
    sysState.tempValid = false;
    sysState.objectTempC = NAN;
    sysState.ambientTempC = NAN;
    sysState.titikPanas = false;
    return false;
  }

  sysState.mlxReady = true;
  sysState.tempValid = true;
  sysState.objectTempC = objC;
  sysState.ambientTempC = ambC;
  sysState.titikPanas = (objC >= BATAS_SUHU_C);

  return true;
}

void initClockRtc() {
  if (clockModule.begin(&Wire)) {
    sysState.rtcReady = true;
    Serial.println("RTC DS3231 SIAP");

    if (SYNC_RTC_FROM_LAPTOP || clockModule.lostPower()) {
      clockModule.adjust(DateTime(F(__DATE__), F(__TIME__)));
      sysState.rtcFallbackTime = true;
      Serial.println("RTC disetel ke waktu kompilasi");
    }
  } else {
    sysState.rtcReady = false;
    Serial.println("RTC DS3231 GAGAL");
  }
}

bool refreshClockTime() {
  Wire.beginTransmission(0x68);
  bool rtcAck = (Wire.endTransmission() == 0);
  if (!rtcAck) {
    sysState.rtcReady = false;
    return false;
  }

  if (!sysState.rtcReady) {
    sysState.rtcReady = clockModule.begin(&Wire);
  }

  DateTime nowDt = clockModule.now();
  if (!nowDt.isValid() || nowDt.year() < 2020 || nowDt.year() > 2100) {
    sysState.rtcReady = false;
    return false;
  }

  sysState.rtcReady = true;
  snprintf(sysState.dateText, sizeof(sysState.dateText), "%04d-%02d-%02d",
           nowDt.year(), nowDt.month(), nowDt.day());
  snprintf(sysState.timeText, sizeof(sysState.timeText), "%02d:%02d:%02d",
           nowDt.hour(), nowDt.minute(), nowDt.second());
  return true;
}

// ============================================================================
// 7. PENYIMPANAN MICROSD (VSPI PIN ACUAN) & WEB SERVER LOG (PORT 8080)
// ============================================================================
void initSdStorage() {
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (SD.begin(SD_CS, sdSPI, 8000000)) {
    sysState.sdReady = true;
    Serial.println("MICROSD SIAP");
  } else {
    sysState.sdReady = false;
    Serial.println("MICROSD GAGAL");
  }
}

void createNextLogFile() {
  if (!sysState.sdReady) return;

  String candidate;
  int idx = 1;
  do {
    candidate = "/log" + String(idx) + ".csv";
    idx++;
  } while (SD.exists(candidate.c_str()));

  File f = SD.open(candidate.c_str(), FILE_WRITE);
  if (f) {
    f.println("No,Tanggal,Waktu,Suhu_Objek_C,Suhu_Sekitar_C,Status_Suhu,Status_Kirim");
    f.close();
    sysState.activeCsvPath = candidate;
    sysState.sampleCounter = 0;
    Serial.println("Berkas log baru: " + sysState.activeCsvPath);
  } else {
    sysState.sdReady = false;
  }
}

bool verifySdHealthy() {
  if (!sysState.sdReady) {
    if (!SD.begin(SD_CS, sdSPI, 8000000)) {
      return false;
    }
    sysState.sdReady = true;
    Serial.println("MICROSD TERDETEKSI KEMBALI");
  }

  if (sysState.activeCsvPath.length() == 0) {
    return false;
  }

  File probe = SD.open(sysState.activeCsvPath.c_str(), FILE_APPEND);
  if (probe) {
    probe.close();
    return true;
  }

  sysState.sdReady = false;
  return false;
}

void appendSampleToSd(const char* deliveryStatus) {
  if (!sysState.sdReady || sysState.activeCsvPath.length() == 0) return;

  File f = SD.open(sysState.activeCsvPath.c_str(), FILE_APPEND);
  if (f) {
    unsigned long nextId = sysState.sampleCounter + 1;
    f.printf("%lu,%s,%s,%.2f,%.2f,%s,%s\n",
             nextId,
             sysState.dateText,
             sysState.timeText,
             isnan(sysState.objectTempC) ? -1.0f : sysState.objectTempC,
             isnan(sysState.ambientTempC) ? -1.0f : sysState.ambientTempC,
             sysState.titikPanas ? "PANAS" : "AMAN",
             deliveryStatus);
    f.flush();
    f.close();
    sysState.sampleCounter = nextId;
  } else {
    sysState.sdReady = false;
  }
}

void applyCorsHeaders() {
  logHttpServer.sendHeader("Access-Control-Allow-Origin", "*");
  logHttpServer.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  logHttpServer.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

String normalizeSdPath(String rawName) {
  rawName.trim();
  if (!rawName.startsWith("/")) {
    rawName = "/" + rawName;
  }
  return rawName;
}

void handleApiListFiles() {
  applyCorsHeaders();
  if (!sysState.sdReady) {
    logHttpServer.send(503, "application/json; charset=utf-8", "{\"error\":\"MicroSD belum siap.\"}");
    return;
  }

  File rootDir = SD.open("/");
  if (!rootDir || !rootDir.isDirectory()) {
    logHttpServer.send(500, "application/json; charset=utf-8", "{\"error\":\"Gagal membuka direktori SD.\"}");
    return;
  }

  JsonDocument listDoc;
  listDoc["active"] = sysState.activeCsvPath;
  JsonArray filesArr = listDoc["files"].to<JsonArray>();

  File entry = rootDir.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      String fname = String(entry.name());
      if (!fname.startsWith("/")) fname = "/" + fname;
      if (fname.endsWith(".csv") || fname.endsWith(".CSV")) {
        JsonObject obj = filesArr.add<JsonObject>();
        obj["name"] = fname;
        obj["size"] = (uint32_t)entry.size();
      }
    }
    entry = rootDir.openNextFile();
  }

  String jsonStr;
  serializeJson(listDoc, jsonStr);
  logHttpServer.send(200, "application/json; charset=utf-8", jsonStr);
}

void handleApiReadFile() {
  applyCorsHeaders();
  if (!sysState.sdReady) {
    logHttpServer.send(503, "text/plain; charset=utf-8", "MicroSD belum siap.");
    return;
  }
  if (!logHttpServer.hasArg("file")) {
    logHttpServer.send(400, "text/plain; charset=utf-8", "Parameter 'file' wajib ada.");
    return;
  }

  String targetPath = normalizeSdPath(logHttpServer.arg("file"));
  File f = SD.open(targetPath, FILE_READ);
  if (!f || f.isDirectory()) {
    logHttpServer.send(404, "text/plain; charset=utf-8", "Berkas tidak ditemukan: " + targetPath);
    return;
  }

  logHttpServer.setContentLength(f.size());
  logHttpServer.send(200, "text/plain; charset=utf-8", "");
  uint8_t chunk[256];
  while (f.available()) {
    size_t readBytes = f.read(chunk, sizeof(chunk));
    logHttpServer.sendContent((const char*)chunk, readBytes);
  }
  f.close();
}

void handleApiDeleteFiles() {
  applyCorsHeaders();
  if (!sysState.sdReady) {
    logHttpServer.send(503, "text/plain; charset=utf-8", "MicroSD belum siap.");
    return;
  }

  std::vector<String> queueDelete;
  int argCount = logHttpServer.args();
  for (int i = 0; i < argCount; i++) {
    if (logHttpServer.argName(i) == "file") {
      String p = normalizeSdPath(logHttpServer.arg(i));
      if (p.length() > 1) {
        bool duplicate = false;
        for (const String &item : queueDelete) {
          if (item == p) {
            duplicate = true;
            break;
          }
        }
        if (!duplicate) queueDelete.push_back(p);
      }
    }
  }

  if (queueDelete.empty()) {
    logHttpServer.send(400, "text/plain; charset=utf-8", "Minimal satu parameter 'file' wajib ada.");
    return;
  }

  int removedCount = 0;
  int failedCount = 0;
  String details = "";

  for (const String &p : queueDelete) {
    if (!SD.exists(p.c_str())) {
      failedCount++;
      details += "- Tidak ditemukan: " + p + "\n";
      continue;
    }
    if (SD.remove(p.c_str())) {
      removedCount++;
      details += "- Terhapus: " + p + "\n";
      if (sysState.activeCsvPath == p) {
        sysState.activeCsvPath = "";
        sysState.sampleCounter = 0;
      }
    } else {
      failedCount++;
      details += "- Gagal hapus: " + p + "\n";
    }
  }

  int code = (removedCount > 0) ? 200 : 500;
  String summary = "Selesai: " + String(removedCount) + " terhapus, " + String(failedCount) + " gagal.\n" + details;
  logHttpServer.send(code, "text/plain; charset=utf-8", summary);
}

void startLogWebServer() {
  logHttpServer.on("/daftar", handleApiListFiles);
  logHttpServer.on("/lihat", handleApiReadFile);
  logHttpServer.on("/hapus", HTTP_ANY, handleApiDeleteFiles);
  logHttpServer.onNotFound([]() {
    applyCorsHeaders();
    if (logHttpServer.method() == HTTP_OPTIONS) {
      logHttpServer.send(204);
      return;
    }
    logHttpServer.send(404, "text/plain; charset=utf-8", "Tidak ditemukan.");
  });
  logHttpServer.begin();
  Serial.println("[LOG_WEB] Server berjalan di port 8080");
}

void pollLogWebServer() {
  if (WiFi.status() == WL_CONNECTED) {
    logHttpServer.handleClient();
  }
}

// ============================================================================
// 8. AKTUATOR MOTOR L298N & SERVO HOLDING TORQUE (TASK CORE 1)
// ============================================================================
int activeDriveSpeed = 180;
int activeTurnSpeed = 160;
bool capitAttached = false;
bool armAttached = false;

void gerakkanArmServo(int targetSudut) {
  targetSudut = constrain(targetSudut, SUDUT_MIN, SUDUT_MAX);
  if (!armAttached) {
    servoNaikTurun.setPeriodHertz(50);
    servoNaikTurun.attach(PIN_SERVO_NAIK_TURUN, 500, 2400);
    armAttached = true;
  }
  sudutNaikTurun = targetSudut;
  servoNaikTurun.write(sudutNaikTurun);
}

void gerakkanCapitServo(int targetSudut) {
  targetSudut = constrain(targetSudut, CAPIT_TUTUP_SUDUT, CAPIT_BUKA_SUDUT);
  if (!capitAttached) {
    servoCapit.setPeriodHertz(50);
    servoCapit.attach(PIN_SERVO_CAPIT, 500, 2400);
    capitAttached = true;
  }
  sudutCapit = targetSudut;
  servoCapit.write(sudutCapit);
}

void writeWheelDuty(int leftPwm, int rightPwm) {
  ledcWrite(CH_MOTOR_L, constrain(leftPwm, 0, 255));
  ledcWrite(CH_MOTOR_R, constrain(rightPwm, 0, 255));
}

void stopWheels() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  writeWheelDuty(0, 0);
}

void driveForward() { // ATAS
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  writeWheelDuty(activeDriveSpeed, activeDriveSpeed);
}

void driveBackward() { // BAWAH
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  writeWheelDuty(activeDriveSpeed, activeDriveSpeed);
}

void turnLeft() { // KIRI
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  writeWheelDuty(activeTurnSpeed, activeTurnSpeed);
}

void turnRight() { // KANAN
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  writeWheelDuty(activeTurnSpeed, activeTurnSpeed);
}

void stepActuatorControl() {
  int mCode, aDir, gDir, reqPwm, stepDeg, gripForce;
  bool forceUpdated;
  unsigned long lastUpdate;
  bool locked;

  portENTER_CRITICAL(&driveMux);
  mCode = driveCmd.motionCode;
  aDir = driveCmd.armDir;
  gDir = driveCmd.gripDir;
  reqPwm = driveCmd.speedPwm;
  stepDeg = driveCmd.servoStep;
  gripForce = driveCmd.gripForcePct;
  forceUpdated = driveCmd.gripForceUpdated;
  driveCmd.gripForceUpdated = false;
  lastUpdate = driveCmd.updatedAtMs;
  locked = driveCmd.safetyLocked;
  portEXIT_CRITICAL(&driveMux);

  unsigned long now = millis();
  if (!locked && (now - lastUpdate > CMD_WATCHDOG_MS)) {
    engageSafetyStop();
    mCode = 0;
    aDir = 0;
    gDir = 0;
    locked = true;
    Serial.println("[FAILSAFE] Watchdog habis -> aktuator dihentikan");
  }

  int baseTurnPwm = (reqPwm < 110) ? reqPwm : min(reqPwm, 220);

  static int latchedMotion = 0;
  static unsigned long motionStartMs = 0;
  static bool shortTapMode = false;

  if (mCode != 0) {
    if (mCode != latchedMotion) {
      latchedMotion = mCode;
      motionStartMs = now;
      shortTapMode = false;
    }
  } else {
    if (latchedMotion != 0 && (now - motionStartMs < MIN_DRIVE_BURST_MS)) {
      shortTapMode = true;
    } else {
      latchedMotion = 0;
      shortTapMode = false;
    }
  }

  if (shortTapMode) {
    activeDriveSpeed = min(reqPwm, MIN_TAP_PWM_DRIVE);
    activeTurnSpeed = min(baseTurnPwm, MIN_TAP_PWM_TURN);
  } else {
    activeDriveSpeed = reqPwm;
    activeTurnSpeed = baseTurnPwm;
  }

  static int appliedMotion = -1;
  static int appliedPwm = -1;
  if (latchedMotion != appliedMotion || activeDriveSpeed != appliedPwm) {
    appliedMotion = latchedMotion;
    appliedPwm = activeDriveSpeed;
    switch (latchedMotion) {
      case 1: driveForward();  break;
      case 2: driveBackward(); break;
      case 3: turnLeft();      break;
      case 4: turnRight();     break;
      default: stopWheels();   break;
    }
  }

  // Update & Tahan Posisi Servo Aktif (Tidak pernah di-detach agar torsi penahan tetap mengunci lengan)
  static unsigned long lastServoTick = 0;
  if (now - lastServoTick >= 20UL) {
    lastServoTick = now;

    // 1. Lengan Naik / Turun + Tahan Sudut
    if (aDir != 0) {
      int nextArm = constrain(sudutNaikTurun - (aDir * stepDeg), SUDUT_MIN, SUDUT_MAX);
      gerakkanArmServo(nextArm);
    } else {
      gerakkanArmServo(sudutNaikTurun);
    }

    // 2. Capit Buka / Tutup + Tahan Sudut
    if (gDir > 0) {
      int nextGrip = max(CAPIT_TUTUP_SUDUT, sudutCapit - 4);
      gerakkanCapitServo(nextGrip);
    } else if (gDir < 0) {
      int targetClose = map(constrain(gripForce, 0, 100), 0, 100, CAPIT_TUTUP_SUDUT, CAPIT_BUKA_SUDUT);
      int nextGrip = sudutCapit;
      if (sudutCapit < targetClose) nextGrip = min(targetClose, sudutCapit + 4);
      else if (sudutCapit > targetClose) nextGrip = max(targetClose, sudutCapit - 4);
      gerakkanCapitServo(nextGrip);
    } else if (forceUpdated) {
      int targetSudut = map(gripForce, 0, 100, CAPIT_TUTUP_SUDUT, CAPIT_BUKA_SUDUT);
      gerakkanCapitServo(targetSudut);
    } else {
      gerakkanCapitServo(sudutCapit);
    }
  }

  delay(15);
}

void actuatorCoreTask(void* pvParam) {
  (void)pvParam;
  for (;;) {
    stepActuatorControl();
  }
}

void initActuatorHardware() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);

  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  // Langsung kunci posisi awal lengan & capit agar tegang sejak booting
  gerakkanArmServo(sudutNaikTurun);
  gerakkanCapitServo(sudutCapit);

  initMotorPwm();
  stopWheels();

  xTaskCreatePinnedToCore(actuatorCoreTask, "actuatorTask", 6144, nullptr, 1, nullptr, 1);
  Serial.println("Aktuator siap pada Core 1 (Servo Holding Torque Aktif)");
}

// ============================================================================
// 9. TUGAS PERIODIK & ENTRY POINT UTAMA
// ============================================================================
void runSensorAndClockCycle() {
  refreshClockTime();
  readIrTemperature();
}

void runTelemetryAndSdCycle() {
  bool sdOk = verifySdHealthy();
  if (!sdOk && sysState.sdReady && sysState.activeCsvPath.length() == 0) {
    createNextLogFile();
    sdOk = sysState.sdReady && (sysState.activeCsvPath.length() > 0);
  }

  bool sentOnline = publishTelemetryPacket();

  if (sdOk) {
    const char* statusMsg = sentOnline ? "Terkirim ke Server" : "Belum terkirim - offline";
    appendSampleToSd(statusMsg);
  }
}

void monitorCommandWatchdog() {
  bool activeAction = false;
  unsigned long ageMs = 0;

  portENTER_CRITICAL(&driveMux);
  activeAction = (driveCmd.motionCode != 0 || driveCmd.armDir != 0 || driveCmd.gripDir != 0);
  ageMs = millis() - driveCmd.updatedAtMs;
  portEXIT_CRITICAL(&driveMux);

  if (activeAction && ageMs > CMD_WATCHDOG_MS) {
    engageSafetyStop();
    Serial.println("[FAILSAFE] Perintah kedaluwarsa -> netral");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RESET_WIFI, INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  sysState.oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  initClockRtc();
  initIrSensor();
  initSdStorage();

  if (sysState.sdReady) {
    createNextLogFile();
  }

  if (sysState.oledReady) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 15);
    display.println("TEAM NEXUS BOOTING...");
    display.setCursor(0, 30);
    display.println("Connect AP:");
    display.println(AP_SETUP_SSID);
    display.display();
  }

  initActuatorHardware();
  setupNetworkManager();
  setupMqttClient();
  startLogWebServer();

  Serial.println("SISTEM TEAM NEXUS SIAP (FULL + HOTSPOT DOSEN 45C)");
}

void loop() {
  static unsigned long prevSensorMs = 0;
  static unsigned long prevOledMs = 0;
  static unsigned long prevLogSaveMs = 0;
  static unsigned long prevTelemetryMs = 0;
  static unsigned long prevDiagPrintMs = 0;
  static unsigned long bootMs = millis();

  if (sysState.portalRequested) {
    if (runReconfigPortal()) {
      maintainMqttConnection();
      publishTelemetryPacket();
    }
  }

  maintainMqttConnection();
  pollLogWebServer();
  monitorCommandWatchdog();

  unsigned long nowMs = millis();

  if (nowMs - prevSensorMs >= SENSOR_PERIOD_MS) {
    prevSensorMs = nowMs;
    runSensorAndClockCycle();
  }

  if ((nowMs - bootMs >= 3000UL) && (nowMs - prevOledMs >= OLED_PERIOD_MS)) {
    prevOledMs = nowMs;
    tampilMonitoringOled();
  }

  maintainMqttConnection();

  if (nowMs - prevLogSaveMs >= LOG_SAVE_PERIOD_MS) {
    prevLogSaveMs = nowMs;
    runTelemetryAndSdCycle();
    prevTelemetryMs = nowMs;
  } else if (nowMs - prevTelemetryMs >= STATE_PUBLISH_MS) {
    prevTelemetryMs = nowMs;
    publishTelemetryPacket();
  }

  maintainMqttConnection();
  prosesHotspotDosen(sysState.objectTempC, sysState.tempValid);

  if (nowMs - prevDiagPrintMs >= STATUS_PRINT_MS) {
    prevDiagPrintMs = nowMs;
    Serial.printf("[INFO] IP: %s | Failsafe: %s | Heap: %u\n",
                  (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString().c_str() : "OFFLINE",
                  driveCmd.safetyLocked ? "AKTIF" : "AMAN",
                  (unsigned int)ESP.getFreeHeap());
  }

  delay(2);
}
```[cite: 1, 2, 11]
