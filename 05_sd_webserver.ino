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
