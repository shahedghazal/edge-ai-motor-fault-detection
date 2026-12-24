// =====================================================================STORAGE=====================================================================

// Mount the QSPI flash file system
bool initStorage() {
  int err = userFs.mount(&userPartition);
  if (err) {
    logMsg("[STORAGE] mount failed (%d) - formatting user partition 4 ...", err);
    err = userFs.reformat(&userPartition);
  }
  if (err) logMsg("[STORAGE] ERROR %d: run File > Examples > STM32H747_System > QSPIFormat once", err);
  return err == 0;
}

void profilePath(uint8_t id, char* path) { sprintf(path, "/user/gmm_profile_%u.bin", id); }

uint8_t profileInventoryMask() {
  if (!storageOk) return 0;

  uint8_t mask = 0;

  for (uint8_t id = 1; id <= NUM_PROFILES; id++) {
    MotorProfile profile;

    if (readProfile(id, profile)) {
      mask |= (1u << (id - 1));
    }
  }

  return mask;
}


// Save a profile (temporary file, then rename)
bool saveProfile(const MotorProfile& p) {
  if (!storageOk) return false;
  char path[32], tmp[40];
  profilePath(p.profileId, path);
  snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  FILE* f = fopen(tmp, "wb");
  if (!f) return false;
  bool ok = fwrite(&p, sizeof(p), 1, f) == 1;
  ok = (fclose(f) == 0) && ok;
  if (!ok) { remove(tmp); return false; }
  return rename(tmp, path) == 0;   // atomic replace
}

bool readProfile(uint8_t id, MotorProfile& p) {
  if (!storageOk || id < 1 || id > NUM_PROFILES) return false;
  char path[32];
  profilePath(id, path);
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  bool ok = fread(&p, sizeof(p), 1, f) == 1;
  fclose(f);
  return ok && p.magic == PROFILE_MAGIC && p.profileId == id && p.numClusters >= 1 &&
         p.numClusters <= MAX_CLUSTERS && p.checksum == checksum32((const uint8_t*)&p, offsetof(MotorProfile, checksum));
}

void saveActiveProfileId(uint8_t id) {
  if (!storageOk) return;
  FILE* f = fopen("/user/gmm_active_profile.txt", "w");
  if (!f) return;
  fprintf(f, "%u\n", id);
  fclose(f);
}

uint8_t readActiveProfileId() {
  if (!storageOk) return 0;
  FILE* f = fopen("/user/gmm_active_profile.txt", "r");
  if (!f) return 0;
  unsigned id = 0;
  if (fscanf(f, "%u", &id) != 1) id = 0;
  fclose(f);
  return (id >= 1 && id <= NUM_PROFILES) ? id : 0;
}

// Saved profile selection
void saveSelectedProfileMask(uint8_t mask) {
  if (!storageOk || mask == 0 || (mask & ~0x3Fu) != 0) return;
  FILE* f = fopen("/user/gmm_selected_profiles.txt", "w");
  if (!f) { logMsg("[PROFILE] WARNING: selection not saved to flash"); return; }
  fprintf(f, "%u\n", (unsigned)mask);
  fclose(f);
}

uint8_t readSelectedProfileMask() {
  if (!storageOk) return 0;
  FILE* f = fopen("/user/gmm_selected_profiles.txt", "r");
  if (!f) return 0; // no saved selection
  unsigned mask = 0;
  bool ok = fscanf(f, "%u", &mask) == 1;
  fclose(f);
  return (ok && mask != 0 && (mask & ~0x3Fu) == 0) ? (uint8_t)mask : 0;
}

// microSD card log (optional, not started in setup)
bool initSdCard() {
  if (!USE_SD_CARD) return false;
  if (sdBlock.init() != 0) return false;         // no card answers
  sdBlock.deinit();
  if (sdFs.mount(&sdBlock) != 0) return false;   // not FAT32 (e.g. exFAT card > 32 GB)
  for (int i = 1; i <= 999; i++) {
    snprintf(sdDataPath, sizeof(sdDataPath), "/sd/motor_log_%03d.csv", i);
    FILE* f = fopen(sdDataPath, "r");
    if (f) { fclose(f); continue; }              // already used: try the next number
    f = fopen(sdDataPath, "w");
    if (!f) return false;
    fprintf(f, "time_s,mode,profile,vib_rms_g,vib_p2p_g,vib_freq_hz,temp_c,temp_rate_c_min,"
               "sound,score,health,alerts,sensor_flags\n");
    fclose(f);
    return true;
  }
  return false;                                  // 999 log files already on the card
}

// Stop SD logging after an error
void sdFailed(const char* what) {
  sdOk = false;
  logMsg("[SD] %s - SD logging stopped (card removed or full?). Monitoring continues.", what);
}

// Write buffered lines to the card
void sdWriteBuffer() {
  if (!sdOk || sdBufferLen == 0) return;
  FILE* f = fopen(sdDataPath, "a");
  if (!f) { sdFailed("cannot open the log file"); return; }
  bool ok = fwrite(sdBuffer, 1, sdBufferLen, f) == (size_t)sdBufferLen;
  fclose(f);
  sdBufferLen = 0;
  sdBufferedLines = 0;
  if (!ok) sdFailed("write failed");
}

// One CSV line per second
void sdLogData(const Window& w) {
  if (!sdOk) return;
  char v[NUM_FEATURES][12], sc[12];
  const int decimals[NUM_FEATURES] = { 4, 4, 2, 2, 1, 2 };
  for (int j = 0; j < NUM_FEATURES; j++) f2s(w.f[j], decimals[j], v[j]);
  int n = snprintf(sdBuffer + sdBufferLen, sizeof(sdBuffer) - sdBufferLen,
                   "%lu,%s,%u,%s,%s,%s,%s,%s,%s,%s,%s,%u,%u\n", (unsigned long)(millis() / 1000),
                   MODE_NAMES[mode], mode == MODE_LEARNING ? calProfileId : (profileLoaded ? activeProfile.profileId : 0),
                   v[0], v[1], v[5], v[2], v[3], v[4], f2s(currentScore, 3, sc), HEALTH_NAMES[health],
                   activeAlerts | calibrationFlags, w.sensorFlags);
  if (n > 0 && n < (int)(sizeof(sdBuffer) - sdBufferLen)) { sdBufferLen += n; sdBufferedLines++; }
  if (sdBufferedLines >= SD_WRITE_EVERY_S || sdBufferLen > (int)sizeof(sdBuffer) - 200) sdWriteBuffer();
}

// Copy of each event on the card
void sdLogEvent(const char* type, const char* text) {
  if (!sdOk) return;
  FILE* f = fopen("/sd/events.csv", "a");
  if (!f) { sdFailed("cannot open events.csv"); return; }
  fprintf(f, "%lu,%s,%s,\"%s\"\n", (unsigned long)(millis() / 1000), MODE_NAMES[mode], type, text);
  fclose(f);
}

// Event log (/user/events.csv)
void logEvent(const char* type, const char* text, const Window& w) {
  char b1[12], b2[12], b3[12], b4[12];
  logMsg("EVENT,%lu,%s,%s", (unsigned long)(millis() / 1000), type, text);
  sdLogEvent(type, text);
  if (!storageOk) return;
  FILE* f = fopen("/user/events.csv", "a");
  if (!f) return;
  fseek(f, 0, SEEK_END);
  if (ftell(f) > EVENT_LOG_MAX_BYTES) {          // full: keep one old file
    fclose(f);
    remove("/user/events_old.csv");
    rename("/user/events.csv", "/user/events_old.csv");
    f = fopen("/user/events.csv", "a");
    if (!f) return;
  }
  fprintf(f, "%lu,%u,%s,%s,%s,%s,%s,%s,\"%s\"\n", (unsigned long)(millis() / 1000),
          profileLoaded ? activeProfile.profileId : 0, MODE_NAMES[mode], type,
          f2s(w.f[0], 4, b1), f2s(w.f[2], 2, b2), f2s(w.f[4], 1, b3), f2s(currentScore, 2, b4), text);
  fclose(f);
}

// "profiles" command: list saved profiles
void printProfiles() {
  for (uint8_t id = 1; id <= NUM_PROFILES; id++) {
    MotorProfile p;
    if (readProfile(id, p)) {
      char t[12], m0[12], m2[12];
      logMsg("Profile %u: %u clusters, threshold %s, %u windows, mean vib %s g, mean temp %s C", id,
             p.numClusters, f2s(p.threshold, 2, t), p.windowsUsed, f2s(p.featureMean[0], 4, m0), f2s(p.featureMean[2], 1, m2));
    } else {
      logMsg("Profile %u: empty", id);
    }
  }
}

