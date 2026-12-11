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

// Endpoint MCC Juri (Dosen)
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
TaskHandle_t actuatorTaskHandle = nullptr;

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
// 9. SETUP & LOOP UTAMA (CORE 0: JARINGAN, SENSOR, OLED, LOGGING)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== BOOTING NEXUS ROVER CONTROLLER ===");

  pinMode(PIN_RESET_WIFI, INPUT_PULLUP);
  pinMode(PIN_BAT_ADC, INPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  initMotorPwm();
  stopWheels();

  // Alokasi timer PWM khusus servo agar tidak bentrok dengan motor L298N
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  gerakkanArmServo(sudutNaikTurun);
  gerakkanCapitServo(sudutCapit);

  // Inisialisasi Bus I2C (OLED, MLX90614, DS3231)
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    sysState.oledReady = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(10, 24);
    display.println("NEXUS SYSTEM BOOT");
    display.display();
  }

  initIrSensor();
  initClockRtc();
  refreshClockTime();

  // Inisialisasi MicroSD & Berkas CSV Baru
  initSdStorage();
  if (sysState.sdReady) {
    createNextLogFile();
  }

  // Jalankan Task Aktuator Real-Time di Core 1
  startActuatorCore1Task();

  // Cek tombol fisik reset WiFi saat boot
  if (digitalRead(PIN_RESET_WIFI) == LOW) {
    delay(1500);
    if (digitalRead(PIN_RESET_WIFI) == LOW) {
      Serial.println("[WIFI] Reset kredensial tersimpan...");
      captivePortal.resetSettings();
    }
  }

  setupNetworkManager();
  setupMqttClient();
  startLogWebServer();

  tampilMonitoringOled();
  Serial.println("=== SISTEM SIAP BEROPERASI ===");
}

void loop() {
  static unsigned long lastSensorMs = 0;
  static unsigned long lastOledMs = 0;
  static unsigned long lastLogSaveMs = 0;
  static unsigned long lastTelemetryMs = 0;
  static unsigned long lastStatusPrintMs = 0;

  unsigned long now = millis();

  // Cek permintaan portal konfigurasi ulang WiFi (via MQTT atau tombol fisik)
  if (sysState.portalRequested || digitalRead(PIN_RESET_WIFI) == LOW) {
    runReconfigPortal();
  }

  // Kelola koneksi MQTT & HTTP Log Server
  maintainMqttConnection();
  pollLogWebServer();

  // 1. Pembacaan Sensor MLX90614, RTC & Pengecekan Hotspot Firebase
  if (now - lastSensorMs >= SENSOR_PERIOD_MS) {
    lastSensorMs = now;
    refreshClockTime();
    readIrTemperature();
    updateHotspotAlert();
  }

  // 2. Pembaruan Layar OLED
  if (now - lastOledMs >= OLED_PERIOD_MS) {
    lastOledMs = now;
    tampilMonitoringOled();
  }

  // 3. Pengiriman Telemetri MQTT ke Dashboard
  if (now - lastTelemetryMs >= STATE_PUBLISH_MS) {
    lastTelemetryMs = now;
    publishTelemetryPacket();
  }

  // 4. Penyimpanan Log CSV ke MicroSD
  if (now - lastLogSaveMs >= LOG_SAVE_PERIOD_MS) {
    lastLogSaveMs = now;
    if (verifySdHealthy()) {
      if (sysState.activeCsvPath.length() == 0) {
        createNextLogFile();
      }
      const char* statusKirim = sysState.hotspotDilaporkan ? "MCC_SENT" : (mqttLink.connected() ? "MQTT_OK" : "OFFLINE");
      appendSampleToSd(statusKirim);
    }
  }

  // 5. Ringkasan Diagnostik Serial Monitor
  if (now - lastStatusPrintMs >= STATUS_PRINT_MS) {
    lastStatusPrintMs = now;
    Serial.printf("[SYS] WiFi:%s | MQTT:%s | Obj:%.1fC | SD:%lu baris\n",
                  sysState.netConnected ? "OK" : "DOWN",
                  mqttLink.connected() ? "OK" : "DOWN",
                  sysState.objectTempC,
                  sysState.sampleCounter);
  }

  delay(2);
}
