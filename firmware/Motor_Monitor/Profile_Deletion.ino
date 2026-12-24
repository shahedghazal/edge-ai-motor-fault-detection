// =====================================================================PROFILE DELETION=====================================================================

// Delete one saved profile
bool deleteStoredProfile(uint8_t id) {
  if (id < 1 || id > NUM_PROFILES) {
    logMsg("[PROFILE] delete rejected: invalid ID %u", (unsigned)id);
    return false;
  }
  if (mode == MODE_LEARNING) {
    logMsg("[PROFILE] delete rejected: learning in progress. Retry when learning finishes.");
    return false;
  }
  if (!storageOk) {
    logMsg("[PROFILE] delete rejected: flash storage unavailable");
    return false;
  }

  char path[32];
  profilePath(id, path);
  // file already missing = success; other errors = failure

  // selection only changes if it contained this profile
  uint8_t bit = (uint8_t)(1u << (id - 1));
  const bool wasSelected = (selectedProfileMask & bit) != 0;
  uint8_t remainingActive = (uint8_t)(selectedProfileMask & ~bit);
  uint8_t savedMask = readSelectedProfileMask();
  uint8_t remainingSaved = (uint8_t)(savedMask & ~bit);
  uint8_t lastId = readActiveProfileId();

  if (remove(path) != 0 && errno != ENOENT) {
    logMsg("[PROFILE] ERROR: could not delete profile %u from flash", (unsigned)id);
    return false;
  }

  // forget the copy in RAM
  memset(&selectedProfiles[id - 1], 0, sizeof(MotorProfile));

  if (wasSelected) {
    if (remainingActive != 0) {
      // reload the remaining selected profiles
      if (!selectProfiles(remainingActive)) {
        // reload failed: stop monitoring
        selectedProfileMask = 0;
        profileLoaded = false;
        mode = MODE_IDLE;
        calibrationFlags = 0;
        resetMonitoringState();
        remove("/user/gmm_selected_profiles.txt");
        remove("/user/gmm_active_profile.txt");
        logMsg("[PROFILE] remaining profiles unavailable; monitoring stopped");
      }
    } else {
      // no profiles left
      selectedProfileMask = 0;
      profileLoaded = false;
      mode = MODE_IDLE;
      calibrationFlags = 0;
      resetMonitoringState();
      remove("/user/gmm_selected_profiles.txt");
      remove("/user/gmm_active_profile.txt");
      logMsg("[PROFILE] no selected profiles left; monitoring stopped");
    }
  } else {
    // remove it from the saved selection
    if (remainingSaved != savedMask) {
      if (remainingSaved) saveSelectedProfileMask(remainingSaved);
      else remove("/user/gmm_selected_profiles.txt");
    }
    // update the start-up profile
    if (lastId == id) {
      uint8_t fallback = 0;
      for (uint8_t i = 1; i <= NUM_PROFILES; i++) {
        if (selectedProfileMask & (1u << (i - 1))) { fallback = i; break; }
      }
      if (fallback) saveActiveProfileId(fallback);
      else remove("/user/gmm_active_profile.txt");
    }
  }

  char detail[64];
  snprintf(detail, sizeof(detail), "profile %u deleted from flash", (unsigned)id);
  logMsg("[PROFILE] %s", detail);
  ++eventCount;
  logEvent("PROFILE", detail, emptyWindow());
  urgentUplink = true;

storedProfileMask = profileInventoryMask();

  return true;
}
