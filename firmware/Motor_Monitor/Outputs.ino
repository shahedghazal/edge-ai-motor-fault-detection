// =====================================================================OUTPUTS=====================================================================

// Copy the current state for the LoRa thread
void publishStatus(const Window& w) {
  uint8_t progress = 0;
  uint16_t remaining = 0;
  if (mode == MODE_LEARNING) {
    uint32_t elapsed = (millis() - calStartMs) / 1000;
    progress = (uint8_t)min((uint32_t)100, elapsed * 100 / CALIBRATION_SECONDS);
    remaining = (elapsed < CALIBRATION_SECONDS) ? CALIBRATION_SECONDS - elapsed : 0;
  } else if (mode == MODE_MONITORING) {
    progress = 100;
  }
  dataMutex.lock();
  shared.mode = mode;
  shared.selectedMask = selectedProfileMask;

shared.storedMask = storedProfileMask;
shared.ackCmd = lastAckCmd;
shared.ackArg = lastAckArg;
shared.ackStatus = lastAckStatus;
shared.ackSeq = lastAckSeq;

  shared.profileId = (mode == MODE_LEARNING) ? calProfileId : (profileLoaded ? activeProfile.profileId : 0);
  shared.health = health;
  shared.alerts = activeAlerts | calibrationFlags;
  shared.alertsAccum |= activeAlerts;
  shared.sensorFlags = w.sensorFlags;
  shared.progress = progress;
  shared.remainingS = remaining;
  shared.clusters = profileLoaded ? activeProfile.numClusters : 0;
  shared.eventCount = eventCount;
  shared.vibRms = w.f[0];
  shared.vibP2p = w.f[1];
  shared.tempC = w.f[2];
  shared.tempRate = w.f[3];
  shared.sound = w.f[4];
  shared.score = (mode == MODE_MONITORING) ? currentScore : 0;
  if (shared.score > shared.maxScore) shared.maxScore = shared.score;
  if (health > shared.worstHealth) shared.worstHealth = health;
  dataMutex.unlock();
}

// Status lines: [OK] / [WARNING] / [CRITICAL]
void printShortReport(const Window& w) {
  static uint32_t lastPrintMs = 0;
  uint32_t now = millis();
  if (mode == MODE_LEARNING) {
    static uint32_t lastMinute = 0xFFFFFFFF;
    uint32_t minute = (now - calStartMs) / 60000UL;
    if (minute != lastMinute) {               // once per training minute
      lastMinute = minute;
      lastPrintMs = now;
      logMsg("[LEARNING] %lu of %lu min done - keep the motor running normally",
             (unsigned long)minute, (unsigned long)(CALIBRATION_SECONDS / 60));
    }
    return;
  }
  if (mode != MODE_MONITORING || !profileLoaded) return;
  char v[NUM_FEATURES][12], n[NUM_FEATURES][12], sc[12];
  const int decimals[NUM_FEATURES] = { 4, 4, 2, 2, 1, 2 };
  for (int j = 0; j < NUM_FEATURES; j++) { f2s(w.f[j], decimals[j], v[j]); f2s(activeProfile.featureMean[j], decimals[j], n[j]); }
  f2s(currentScore, 2, sc);
  if (health == HEALTH_NORMAL) {
    if (OK_MESSAGE_EVERY_S > 0 && now - lastPrintMs >= OK_MESSAGE_EVERY_S * 1000UL) {
      lastPrintMs = now;
      logMsg("[OK] NORMAL | vib %s g | freq %s Hz | temp %s C | sound %s | score %s", v[0], v[5], v[2], v[4], sc);
    }
    return;
  }
  char cause[40] = "";
  if (activeAlerts & ALERT_VIBRATION)   strcat(cause, "VIBRATION ");
  if (activeAlerts & ALERT_TEMPERATURE) strcat(cause, "TEMPERATURE ");
  if (activeAlerts & ALERT_SOUND)       strcat(cause, "SOUND ");
  if (cause[0] == 0) strcpy(cause, "? ");
  logMsg("[%s] %s| vib %s g (normal %s) | p2p %s g (normal %s) | freq %s Hz (normal %s) | temp %s C (normal %s) | sound %s (normal %s) | score %s",
         HEALTH_NAMES[health], cause, v[0], n[0], v[1], n[1], v[5], n[5], v[2], n[2], v[4], n[4], sc);
  lastPrintMs = now;
}

// DATA line: one CSV line per second
void printDataLine(const Window& w) {
  if (!Serial) return;   // no USB connected: skip
  printMutex.lock();
  Serial.print("DATA,"); Serial.print(millis());
  Serial.print(','); Serial.print(mode);
  Serial.print(','); Serial.print(mode == MODE_LEARNING ? calProfileId : (profileLoaded ? activeProfile.profileId : 0));
  Serial.print(','); Serial.print(w.f[0], 4);
  Serial.print(','); Serial.print(w.f[1], 4);
  Serial.print(','); Serial.print(w.f[2], 2);
  Serial.print(','); Serial.print(w.f[3], 2);
  Serial.print(','); Serial.print(w.f[4], 1);
  Serial.print(','); Serial.print(currentScore, 3);
  Serial.print(','); Serial.print(health);
  Serial.print(','); Serial.print(activeAlerts | calibrationFlags);
  Serial.print(','); Serial.print(w.sensorFlags);
  Serial.print(','); Serial.print(mode == MODE_LEARNING ? (int)((millis() - calStartMs) / 1000) : -1);
  Serial.print(','); Serial.print(w.f[5], 2);     // dominant frequency (Hz)
  // nearest cluster and feature deviations
  if (mode == MODE_MONITORING && profileLoaded && diagCluster >= 0 && diagCluster < activeProfile.numClusters) {
    Serial.print(",cluster,"); Serial.print(diagCluster);
    Serial.print(",dev");
    for (int j = 0; j < NUM_FEATURES; j++) {
      Serial.print(',');
      Serial.print((diagZ[j] - activeProfile.centroids[diagCluster][j]) / sqrtf(activeProfile.variances[diagCluster][j]), 2);
    }
    Serial.print(",level,"); Serial.print(diagLevel);
    Serial.print(",dist,");  Serial.print(diagDistance, 3);
    Serial.print(",thr,");   Serial.print(activeProfile.threshold, 3);
    Serial.print(",abn,");   Serial.print(abnormalStreak);
    Serial.print(",calm,");  Serial.print(calmStreak);
    Serial.print(",gmmscore,");  Serial.print(diagGmmScore, 3);    // GMM alone
    Serial.print(",bandscore,"); Serial.print(diagBandScore, 3);   // band check alone (0 when off)
    Serial.print(",worstband,"); Serial.print(diagBandWorst);      // 0=5-10 1=10-20 2=20-28 3=28-40 4=40-56 5=56-80 6=80-113 7=113-160 8=160-320 9=320-400 Hz
  }
  Serial.print(",gapus,");  Serial.print(diagMaxGapUs);
  Serial.print(",late,");   Serial.print(diagLateSamples);
  Serial.print(",loopms,"); Serial.print(diagLoopMs);
  Serial.print(",bands");                       // RMS (g) per band, smoothed
  for (int b = 0; b < NUM_BANDS; b++) { Serial.print(','); Serial.print(w.band[b], 4); }
  Serial.println();
  printMutex.unlock();
}

// Portenta on-board RGB LED (LOW = on)
void setLed(bool r, bool g, bool b) {
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}

// Status LED
void updateLed(const Window& w, uint32_t windowNumber) {
  bool blink = windowNumber % 2;
  bool sensorError = w.sensorFlags & (SENSOR_ACCEL_ERROR | SENSOR_TEMP_ERROR | SENSOR_MIC_ERROR);
  if (sensorError)                 setLed(blink, false, false);          // red blinking
  else if (mode == MODE_LEARNING)  setLed(false, false, blink);          // blue blinking
  else if (mode != MODE_MONITORING) setLed(false, false, true);          // blue
  else if (health == HEALTH_CRITICAL) setLed(true, false, false);        // red
  else if (health == HEALTH_WARNING)  setLed(true, true, false);         // yellow
  else                                setLed(false, true, false);        // green
}

// Logs sensor faults when they appear or clear
void checkSensorChanges(const Window& w) {
  uint8_t errors = w.sensorFlags & (SENSOR_ACCEL_ERROR | SENSOR_TEMP_ERROR | SENSOR_MIC_ERROR);
  if (errors == lastSensorFlags) return;
  char text[80];
  snprintf(text, sizeof(text), "sensor status: accel %s, temperature %s, microphone %s",
           (errors & SENSOR_ACCEL_ERROR) ? "FAULT" : "ok", (errors & SENSOR_TEMP_ERROR) ? "FAULT" : "ok",
           (errors & SENSOR_MIC_ERROR) ? "FAULT" : "ok");
  lastSensorFlags = errors;
  eventCount++;
  logEvent("SENSOR", text, w);
  urgentUplink = true;
}

