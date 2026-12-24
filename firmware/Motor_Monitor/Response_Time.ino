// =====================================================================RESPONSE-TIME TEST=====================================================================
// Commands: latstart, latstop, latreport, latstatus, latreset, lathelp

const uint8_t LAT_MAX_TRIALS = 32;

struct LatencyTrial {
  uint8_t mask;
  uint32_t startedMs;
  uint32_t observedWindows;
  bool rawDetected;
  bool finalDetected;
  uint32_t rawDelayMs;
  uint32_t finalDelayMs;
};

static LatencyTrial latHistory[LAT_MAX_TRIALS];
static uint8_t latCount = 0;
static LatencyTrial latCurrent = {};
static bool latActive = false;
static uint32_t latEpoch = 1;
static uint32_t latWindowEpoch = 0;
static uint8_t latWindowMask = 0;
static bool latWindowMonitoring = false;
static uint32_t latSkippedInvalid = 0;

// Before each window: note the active trial
void latencyBeginWindow() {
  if (latActive && (mode != MODE_MONITORING || !profileLoaded ||
                    selectedProfileMask != latCurrent.mask)) {
    latActive = false;
    ++latEpoch;
    logMsg("[LAT] Trial CANCELLED: monitoring stopped or profile selection changed. Not included in results.");
  }
  latWindowEpoch = latEpoch;
  latWindowMask = selectedProfileMask;
  latWindowMonitoring = (mode == MODE_MONITORING && profileLoaded);
}

// After each window: record the first detection
void latencyRecordWindow(const Window& w) {
  if (!latActive || latWindowEpoch != latEpoch) return;
  if (!latWindowMonitoring || mode != MODE_MONITORING || !profileLoaded ||
      latWindowMask != selectedProfileMask || selectedProfileMask != latCurrent.mask) {
    latActive = false;
    ++latEpoch;
    logMsg("[LAT] Trial CANCELLED: monitoring or selected profiles changed. Not included in results.");
    return;
  }
  if (!w.valid || !isfinite(currentScore)) {
    ++latSkippedInvalid;
    return;
  }
  ++latCurrent.observedWindows;
  const uint32_t elapsed = millis() - latCurrent.startedMs;

  if (!latCurrent.rawDetected && currentScore >= 1.0f) {
    latCurrent.rawDetected = true;
    latCurrent.rawDelayMs = elapsed;
    logMsg("[LAT] Raw GMM first anomaly: %lu ms after Serial marker", (unsigned long)elapsed);
  }
  if (!latCurrent.finalDetected && health != HEALTH_NORMAL) {
    latCurrent.finalDetected = true;
    latCurrent.finalDelayMs = elapsed;
    logMsg("[LAT] First final WARNING/CRITICAL: %lu ms after Serial marker", (unsigned long)elapsed);
  }
}

static void latencyPrintStatus() {
  logMsg("[LAT] %s | completed trials %u/%u | selected mask 0x%02X",
         latActive ? "RUNNING" : "IDLE", (unsigned)latCount, (unsigned)LAT_MAX_TRIALS,
         (unsigned)selectedProfileMask);
  if (latActive)
    logMsg("[LAT] Current trial %u | elapsed %lu ms | valid windows %lu | raw %s | final %s",
           (unsigned)(latCount + 1), (unsigned long)(millis() - latCurrent.startedMs),
           (unsigned long)latCurrent.observedWindows,
           latCurrent.rawDetected ? "DETECTED" : "pending",
           latCurrent.finalDetected ? "DETECTED" : "pending");
  logMsg("[LAT] Invalid sensor/score windows skipped since reset: %lu", (unsigned long)latSkippedInvalid);
}

static void latencyPrintAggregate(const char* label, bool raw) {
  uint32_t minimum = UINT32_MAX, maximum = 0;
  uint64_t sum = 0;
  uint32_t detected = 0, missed = 0;
  for (uint8_t i = 0; i < latCount; ++i) {
    const LatencyTrial& t = latHistory[i];
    if (t.observedWindows == 0) continue;
    const bool ok = raw ? t.rawDetected : t.finalDetected;
    const uint32_t delay = raw ? t.rawDelayMs : t.finalDelayMs;
    if (!ok) { ++missed; continue; }
    ++detected;
    sum += delay;
    if (delay < minimum) minimum = delay;
    if (delay > maximum) maximum = delay;
  }
  if (!detected) {
    logMsg("[LAT] %s: 0 detections, %lu misses; mean/min/max = N/A", label, (unsigned long)missed);
    return;
  }
  char avg[20];
  f2s((float)((double)sum / (1000.0 * detected)), 2, avg);
  logMsg("[LAT] %s: %lu detections, %lu misses | mean %s s | min %lu ms | max %lu ms",
         label, (unsigned long)detected, (unsigned long)missed,
         avg, (unsigned long)minimum, (unsigned long)maximum);
}

static void latencyPrintReport() {
  logMsg("================ RESPONSE-TIME EVALUATION ================");
  latencyPrintStatus();
  logMsg("[LAT] Trial   Profiles   Valid Windows   Raw GMM (ms)   Final Alert (ms)");
  for (uint8_t i = 0; i < latCount; ++i) {
    const LatencyTrial& t = latHistory[i];
    char raw[20], fin[20];
    if (t.observedWindows == 0) {
      strcpy(raw, "NO DATA"); strcpy(fin, "NO DATA");
    } else {
      if (t.rawDetected) snprintf(raw, sizeof raw, "%lu", (unsigned long)t.rawDelayMs);
      else strcpy(raw, "NOT DETECTED");
      if (t.finalDetected) snprintf(fin, sizeof fin, "%lu", (unsigned long)t.finalDelayMs);
      else strcpy(fin, "NOT DETECTED");
    }
    logMsg("[LAT] %5u   0x%02X      %5lu         %-12s   %s",
           (unsigned)(i + 1), (unsigned)t.mask, (unsigned long)t.observedWindows,
           raw, fin);
  }
  latencyPrintAggregate("Raw GMM", true);
  latencyPrintAggregate("Final alert", false);
  logMsg("[LAT] Miss = no alert within OBSERVED test period; mean excludes misses.");
  logMsg("[LAT] Times are from manual Serial marker, NOT verified physical fault onset.");
  logMsg("[LAT] Sensor acquisition is windowed (~1 s), so timings have window uncertainty.");
  if (latActive) logMsg("[LAT] Current trial is active and not included yet; type latstop.");
  logMsg("====================== END REPORT ========================");
}

bool latencyHandleSerialCommand(const char* line) {
  if (!strcmp(line, "latstart")) {
    if (latActive) { logMsg("[LAT] Trial already running. Type latstop first."); return true; }
    if (latCount >= LAT_MAX_TRIALS) { logMsg("[LAT] Trial storage full (%u). Use latreport, then latreset.", (unsigned)LAT_MAX_TRIALS); return true; }
    if (mode != MODE_MONITORING || !profileLoaded || selectedProfileMask == 0) {
      logMsg("[LAT] Start only after training, while a profile is actively MONITORING."); return true;
    }
    if (health != HEALTH_NORMAL || !isfinite(currentScore) || currentScore >= 1.0f) {
      logMsg("[LAT] Start rejected: last reading is already abnormal/invalid. Establish normal baseline first.");
      return true;
    }
    latCurrent = LatencyTrial{};
    latCurrent.mask = selectedProfileMask;
    latCurrent.startedMs = millis();
    latActive = true;
    ++latEpoch;
    logMsg("[LAT] TRIAL %u STARTED: marker time %lu ms (millis since boot). Selected mask 0x%02X.",
           (unsigned)(latCount + 1), (unsigned long)latCurrent.startedMs,
           (unsigned)latCurrent.mask);
    logMsg("[LAT] NOTE: this timestamp marks RECEIPT OF COMMAND, not exact physical fault onset.");
    return true;
  }
  if (!strcmp(line, "latstop")) {
    if (!latActive) { logMsg("[LAT] No active trial."); return true; }
    latActive = false;
    ++latEpoch;
    if (latCurrent.observedWindows == 0) {
      logMsg("[LAT] Trial not saved: no valid monitoring windows observed.");
    } else {
      latHistory[latCount++] = latCurrent;
      logMsg("[LAT] Trial %u saved: %lu valid windows | GMM %s | final %s",
             (unsigned)latCount, (unsigned long)latCurrent.observedWindows,
             latCurrent.rawDetected ? "DETECTED" : "MISSED",
             latCurrent.finalDetected ? "DETECTED" : "MISSED");
    }
    return true;
  }
  if (!strcmp(line, "latreset")) {
    latActive = false;
    latCount = 0;
    latCurrent = LatencyTrial{};
    latSkippedInvalid = 0;
    ++latEpoch;
    logMsg("[LAT] Timing trials cleared. No trained GMM profiles were changed.");
    return true;
  }
  if (!strcmp(line, "latreport")) { latencyPrintReport(); return true; }
  if (!strcmp(line, "latstatus")) { latencyPrintStatus(); return true; }
  if (!strcmp(line, "lathelp")) {
    logMsg("[LAT] latstart  - start a trial at the received Serial marker (motor should be normal before it)");
    logMsg("[LAT] latstop   - finish trial; save whether/when existing model detected a known fault");
    logMsg("[LAT] latreport - print per-trial detection times and mean/min/max");
    logMsg("[LAT] latstatus - show current timing trial");
    logMsg("[LAT] latreset  - clear only timing results (not profiles, not confusion matrix)");
    return true;
  }
  return false;
}
