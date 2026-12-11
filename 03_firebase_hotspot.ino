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
