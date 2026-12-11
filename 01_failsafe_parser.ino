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
