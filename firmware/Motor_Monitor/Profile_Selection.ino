// =====================================================================PROFILE SELECTION=====================================================================

// Activate a trained profile
void activateTrainedProfile(const MotorProfile& p) {
  selectedProfiles[p.profileId - 1] = p;
  selectedProfileMask = (uint8_t)(1u << (p.profileId - 1));
  saveSelectedProfileMask(selectedProfileMask);
}

// Select profiles by bit mask (0b000011 = profiles 1 and 2)
bool selectProfiles(uint16_t requestedMask) {
  if (requestedMask == 0 || (requestedMask & ~0x3Fu) != 0) {
    logMsg("[PROFILE] invalid mask 0x%04X (use bits 0..5, at least one set)", requestedMask);
    return false;
  }
  if (mode == MODE_LEARNING) {
    logMsg("[PROFILE] selection deferred: currently learning profile %u", calProfileId);
    return false;
  }

  // check all profiles first
  static MotorProfile staged[NUM_PROFILES];
  uint8_t mask = (uint8_t)requestedMask;
  for (int i = 0; i < NUM_PROFILES; ++i) {
    if (!(mask & (1u << i))) continue;
    if (!readProfile(i + 1, staged[i])) {
      logMsg("[PROFILE] selection rejected: profile %u missing or invalid", i + 1);
      urgentUplink = true; // tell the dashboard
      return false;
    }
  }

  for (int i = 0; i < NUM_PROFILES; ++i)
    if (mask & (1u << i)) selectedProfiles[i] = staged[i];

  selectedProfileMask = mask;
  // start from the first selected profile
  int first = 0;
  while (!(mask & (1u << first))) ++first;
  activeProfile = selectedProfiles[first];
  profileLoaded = true;
  calibrationFlags = activeProfile.calibrationAlerts;
  resetMonitoringState();
  mode = MODE_MONITORING;
  saveActiveProfileId((uint8_t)(first + 1)); // fallback used at start-up
  saveSelectedProfileMask(mask);

  char desc[64];
  snprintf(desc, sizeof(desc), "selected profile mask 0x%02X (%u profile(s))",
           mask, (unsigned)__builtin_popcount((unsigned)mask));
  logMsg("[PROFILE] %s", desc);
  logEvent("PROFILE", desc, emptyWindow());
  urgentUplink = true;
  return true;
}

// Use the best-matching profile
void monitorSelectedProfiles(const Window& w) {
  // one profile: no comparison needed
  uint8_t mask = selectedProfileMask;
  if (mask == 0 || (mask & (uint8_t)(mask - 1)) == 0) {
    monitorStep(w);
    return;
  }

  float bestScore = INFINITY;
  int bestIdx = -1;
  int working = 3;
  if (w.sensorFlags & SENSOR_ACCEL_ERROR) working--;
  if (w.sensorFlags & SENSOR_TEMP_ERROR) working--;
  if (w.sensorFlags & SENSOR_MIC_ERROR) working--;
  // all sensors failed: monitorStep keeps the previous state
  if (working <= 0) { monitorStep(w); return; }

  for (int i = 0; i < NUM_PROFILES; ++i) {
    if (!(mask & (1u << i))) continue;
    const MotorProfile& p = selectedProfiles[i];

    // failed sensors are treated as normal
    float f[NUM_FEATURES];
    memcpy(f, w.f, sizeof(f));
    if (w.sensorFlags & SENSOR_ACCEL_ERROR) {
      f[0] = p.featureMean[0]; f[1] = p.featureMean[1]; f[5] = p.featureMean[5];
    }
    if (w.sensorFlags & SENSOR_TEMP_ERROR) {
      f[2] = p.featureMean[2]; f[3] = p.featureMean[3];
    }
    if (w.sensorFlags & SENSOR_MIC_ERROR) f[4] = p.featureMean[4];
    ignoreBackgroundSound(f, p, w.sensorFlags);   // same as monitorStep

    float z[NUM_FEATURES];
    normalizeFeatures(f, p, z);
    int nearest;
    float score = gmmDistance(z, p, nearest) / p.threshold;
    int worstBand;
    float bScore = bandScore(w, p, worstBand);       // same as monitorStep
    if (bScore > score) score = bScore;
    if (isfinite(score) && score < bestScore) {
      bestScore = score;
      bestIdx = i;
    }
  }

  if (bestIdx >= 0) {
    activeProfile = selectedProfiles[bestIdx];
    calibrationFlags = activeProfile.calibrationAlerts;
  }
  // persistence, health and alerts
  monitorStep(w);
}
