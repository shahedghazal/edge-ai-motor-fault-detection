// =====================================================================COMMANDS=====================================================================

Window emptyWindow() { Window w; memset(&w, 0, sizeof(w)); w.f[2] = NAN; return w; }

// Start training the given profile (1-6)
void startCalibration(uint8_t id) {
  if (id < 1 || id > NUM_PROFILES) id = 1;
  calProfileId = id;
  calStartMs = millis();
  calCount = 0;
  calInvalid = 0;
  calibrationFlags = 0;
  profileLoaded = false;
  selectedProfileMask = 0;  // nothing is monitored while training
  resetMonitoringState();
  mode = MODE_LEARNING;
  char text[64];
  snprintf(text, sizeof(text), "learning started for profile %u (%lu s)", id, (unsigned long)CALIBRATION_SECONDS);
  logEvent("CALIBRATION", text, emptyWindow());
  urgentUplink = true;
}

// Monitor with one saved profile
bool loadProfile(uint8_t id) {
  if (id < 1 || id > NUM_PROFILES) {
    logMsg("[PROFILE] invalid profile %u", id);
    return false;
  }
  return selectProfiles((uint8_t)(1u << (id - 1)));
}

// Finish training and save the profile
void finishCalibration() {
  int expected = calCount + calInvalid;
  MotorProfile p;
  CalResult result = trainProfile(calCount, expected, calProfileId, p);
  if (calCount > 0) {   // training summary
    char t[12], a[12];
    logMsg("[TRAIN] fw %s pipeline %u profile %u: result %d, valid %d invalid %d kept %u k %u threshold %s, temp change %s C",
           FIRMWARE_VERSION, PIPELINE_VERSION, calProfileId, (int)result, calCount, calInvalid, p.windowsUsed,
           p.numClusters, f2s(p.threshold, 3, t), f2s(calData[calCount - 1][2] - calData[0][2], 2, a));
  }
  char text[100];
  if (result != CAL_OK) {

if (remoteTrainingActive) {
  lastAckStatus = 4;  // training failed
  remoteTrainingActive = false;
}

    calibrationFlags = ALERT_CAL_FAILED;
    mode = MODE_IDLE;
    snprintf(text, sizeof(text), "profile %u %s (%d valid / %d windows)", calProfileId,
             CAL_RESULT_NAMES[result], calCount, expected);
    logEvent("CALIBRATION", text, emptyWindow());
    logMsg("[LEARNING] FAILED - check the sensors; type 'learn' or use the dashboard to retry");
    // failed: keep the previous profiles
    uint8_t previous = readSelectedProfileMask();
    if (previous && selectProfiles(previous)) {
      calibrationFlags |= ALERT_CAL_FAILED;   // keep the failure visible
      logMsg("[LEARNING] previous profile selection 0x%02X is active again", previous);
    }
    urgentUplink = true;
    return;
  }

bool saved = saveProfile(p);

if (!saved) {
  logMsg("[PROFILE] WARNING: could not save profile to flash (kept in RAM only)");
}

storedProfileMask = profileInventoryMask();

if (remoteTrainingActive) {
  uint8_t bit = 1u << (p.profileId - 1);

  lastAckStatus =
    (saved && (storedProfileMask & bit)) ? 2 : 4;

  remoteTrainingActive = false;
}

  activeProfile = p;
  profileLoaded = true;
  calibrationFlags = p.calibrationAlerts;
  resetMonitoringState();
  mode = MODE_MONITORING;
  saveActiveProfileId(p.profileId);
  activateTrainedProfile(p);  // add to the selected profiles
  if (restoreMaskAfterBootLearning != 0) {
    uint8_t mask = restoreMaskAfterBootLearning;
    restoreMaskAfterBootLearning = 0;
    if (mask != selectedProfileMask && !selectProfiles(mask))
      logMsg("[PROFILE] could not restore saved mask 0x%02X; using newly trained profile %u", mask, p.profileId);
  }
  char t[12];
  snprintf(text, sizeof(text), "GMM profile %u learned: %u clusters, threshold %s, %u windows%s", p.profileId,
           p.numClusters, f2s(p.threshold, 2, t), p.windowsUsed,
           (p.calibrationAlerts & ALERT_CAL_WARNING) ? " (WARNING: motor off or not thermally stable?)" : "");
  logEvent("CALIBRATION", text, emptyWindow());
  // print learned normal values
  char a[8][12];
  logMsg("[LEARNED] normal vib %s +- %s g | freq %s +- %s Hz | temp %s +- %s C | sound %s +- %s",
         f2s(p.featureMean[0], 4, a[0]), f2s(p.featureStd[0], 4, a[1]), f2s(p.featureMean[5], 2, a[6]),
         f2s(p.featureStd[5], 2, a[7]), f2s(p.featureMean[2], 2, a[2]),
         f2s(p.featureStd[2], 2, a[3]), f2s(p.featureMean[4], 1, a[4]), f2s(p.featureStd[4], 1, a[5]));
  { char lim[12]; logMsg("[LEARNED] frequency-band check: limit %s spreads (check is %s)", f2s(p.bandLimit, 2, lim),
                         bandCheckEnabled ? "ON" : "OFF"); }
  printModel(p);   // full model
  urgentUplink = true;
}

void learningStep(const Window& w) {
  if (w.valid && calCount < MAX_CAL_WINDOWS) {
    memcpy(calData[calCount], w.f, sizeof(w.f));
    memcpy(calBands[calCount], w.band, sizeof(w.band));   // bands always learned
    calCount++;
  } else {
    calInvalid++;
  }
  if (millis() - calStartMs >= CALIBRATION_SECONDS * 1000UL) finishCalibration();
}

// Serial commands
void checkLearnCommand() {
  static char line[24];
  static int len = 0;
  while (Serial.available()) {
    char ch = tolower(Serial.read());
    if (ch == '\n' || ch == '\r') {
      line[len] = 0;
      if (strcmp(line, "learn") == 0) {
        logMsg("[INIT] Learning again for %lu minutes - keep the motor running NORMALLY.",
               (unsigned long)(CALIBRATION_SECONDS / 60));

remoteTrainingActive = false;

        startCalibration(1);
      } else if (strcmp(line, "profiles") == 0) {
        printProfiles();
      } else if (strcmp(line, "bandson") == 0) {          // "bands on"
        bandCheckEnabled = true;
        logMsg("[BANDS] frequency-band check ON (until restart; default = USE_BAND_CHECK in the code)");
      } else if (strcmp(line, "bandsoff") == 0) {         // "bands off"
        bandCheckEnabled = false;
        logMsg("[BANDS] frequency-band check OFF: monitoring decides exactly like version 1.1 (until restart)");
      } else if (strcmp(line, "bands") == 0) {
        logMsg("[BANDS] frequency-band check is %s (power-up default: %s)", bandCheckEnabled ? "ON" : "OFF",
               USE_BAND_CHECK ? "ON" : "OFF");
      } else if (strcmp(line, "model") == 0) {      // print the active model
        if (profileLoaded) printModel(activeProfile);
        else logMsg("[MODEL] no profile loaded yet - type learn first");
      } else if (len > 0) {
        if (!evaluationHandleSerialCommand(line)) latencyHandleSerialCommand(line); // test-tool commands
      }
      len = 0;
    } else if (ch != ' ' && len < (int)sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
}

// Dashboard commands (LoRaWAN downlink)

void requestCommandEx(
  uint8_t cmd,
  uint16_t arg,
  uint16_t seq
) {
  dataMutex.lock();

  bool busy = pendingCommand != CMD_NONE;

  if (!busy) {
    pendingCommand = cmd;
    pendingArg = arg;
    pendingSeq = seq;
  }

  dataMutex.unlock();

  if (busy) {
    logMsg("[LoRa] command busy; ignored");
  }
}

void requestCommand(uint8_t cmd, uint16_t arg) {
  requestCommandEx(cmd, arg, 0);
}

void executePendingCommand() {
  dataMutex.lock();

  uint8_t cmd = pendingCommand;
  uint16_t arg = pendingArg;
  uint16_t seq = pendingSeq;

  pendingCommand = CMD_NONE;

  dataMutex.unlock();

  if (cmd == CMD_NONE) return;

  // ignore repeated commands
  if (
    seq != 0 &&
    seq == lastAckSeq &&
    cmd == lastAckCmd &&
    arg == lastAckArg
  ) {
    urgentUplink = true;
    return;
  }

  if (seq != 0) {
    lastAckSeq = seq;
    lastAckCmd = cmd;
    lastAckArg = (uint8_t)arg;
    lastAckStatus = 3;  // rejected
  }

  bool success = false;

  switch (cmd) {

    case CMD_CALIBRATE:
      if (
        arg >= 1 &&
        arg <= NUM_PROFILES &&
        mode != MODE_LEARNING
      ) {
        startCalibration((uint8_t)arg);

        remoteTrainingActive = (seq != 0);

        if (seq != 0) {
          lastAckStatus = 1; // training started
        }
      }
      break;

    case CMD_LOAD_PROFILE:
      success = loadProfile((uint8_t)arg);
      break;

    case CMD_SELECT_PROFILES:
      success = selectProfiles(arg);
      break;

    case CMD_CANCEL_TRAIN:
      if (mode == MODE_LEARNING && calProfileId == arg && remoteTrainingActive) {
        remoteTrainingActive = false;
        calCount = 0;
        calInvalid = 0;
        calibrationFlags = 0;
        mode = MODE_IDLE;
        profileLoaded = false;
        selectedProfileMask = 0;
        restoreMaskAfterBootLearning = 0;
        resetMonitoringState();
        uint8_t previous = readSelectedProfileMask();
        if (previous) selectProfiles(previous);
        storedProfileMask = profileInventoryMask();
        logEvent("CALIBRATION", "remote training cancelled", emptyWindow());
        success = true;
      }
      break;

    case CMD_DELETE_PROFILE:
      success = deleteStoredProfile((uint8_t)arg);
      break;

    case CMD_STOP:
      mode = MODE_IDLE;
      profileLoaded = false;
      selectedProfileMask = 0;
      resetMonitoringState();
      logEvent("COMMAND", "stopped -> IDLE", emptyWindow());
      success = true;
      break;

    case CMD_SET_INTERVAL:
      if (arg >= 10 && arg <= 3600) {
        uplinkIntervalS = arg;
        success = true;
      }
      break;

    case CMD_REBOOT:
      logEvent("COMMAND", "reboot requested", emptyWindow());
      delay(200);
      NVIC_SystemReset();
      break;
  }

  if (seq != 0 && cmd != CMD_CALIBRATE) {
    lastAckStatus = success ? 2 : 3;
  }

  urgentUplink = true;
}


