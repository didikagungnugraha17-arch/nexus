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
