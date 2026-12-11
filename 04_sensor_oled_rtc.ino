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
