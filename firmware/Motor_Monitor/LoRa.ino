// =====================================================================LORAWAN=====================================================================
// Uplink packets: 0x90 measurements, 0x91 health, 0x92 training, 0x93 profiles/ACK, 0x94 uptime

const uint8_t COMPACT_MEASUREMENTS = 0x90;
const uint8_t COMPACT_HEALTH       = 0x91;
const uint8_t COMPACT_TRAINING     = 0x92;
const uint8_t COMPACT_PROFILES     = 0x93;
const uint8_t COMPACT_UPTIME       = 0x94;

const size_t MAX_UPLINK_BYTES = 16;

const uint32_t STATE_REFRESH_MS = 120000UL;
const uint32_t UPTIME_REFRESH_MS = 300000UL;
const uint32_t URGENT_MIN_INTERVAL_MS = 15000UL;

// =====================================================================TRANSMISSION STATE=====================================================================

static SharedStatus compactLastHealth;
static SharedStatus compactLastTraining;
static SharedStatus compactLastProfiles;

static bool compactHealthValid = false;
static bool compactTrainingValid = false;
static bool compactProfilesValid = false;
static bool compactMeasurementsValid = false;
static bool compactUptimeValid = false;

static uint32_t compactHealthMs = 0;
static uint32_t compactTrainingMs = 0;
static uint32_t compactProfilesMs = 0;
static uint32_t compactMeasurementsMs = 0;
static uint32_t compactUptimeMs = 0;

static uint8_t compactLastAlertMask = 0;

static uint8_t compactLastType = 0;

// =====================================================================RESET STATE AFTER JOINING=====================================================================

void resetCompactState() {

  compactHealthValid = false;
  compactTrainingValid = false;
  compactProfilesValid = false;
  compactMeasurementsValid = false;
  compactUptimeValid = false;

  compactHealthMs = 0;
  compactTrainingMs = 0;
  compactProfilesMs = 0;
  compactMeasurementsMs = 0;
  compactUptimeMs = 0;

  compactLastAlertMask = 0;
  compactLastType = 0;
}

// =====================================================================ALERT MASK=====================================================================

uint8_t compactAlertMask(const SharedStatus& s) {

  uint8_t flags = s.alerts | s.alertsAccum;

  if (linkLost) {
    flags |= ALERT_LINK_LOST;
  }

  return flags;
}

// =====================================================================CHANGE DETECTION=====================================================================

bool compactHealthChanged(const SharedStatus& s) {

  if (!compactHealthValid) {
    return true;
  }

  return
    s.profileId != compactLastHealth.profileId ||
    s.mode != compactLastHealth.mode ||
    s.health != compactLastHealth.health ||
    s.worstHealth != compactLastHealth.worstHealth ||
    compactAlertMask(s) != compactLastAlertMask ||
    s.sensorFlags != compactLastHealth.sensorFlags;
}

bool compactTrainingChanged(const SharedStatus& s) {

  if (!compactTrainingValid) {
    return true;
  }

  return
    s.progress != compactLastTraining.progress ||
    s.remainingS != compactLastTraining.remainingS ||
    s.clusters != compactLastTraining.clusters ||
    s.eventCount != compactLastTraining.eventCount;
}

bool compactProfilesChanged(const SharedStatus& s) {

  if (!compactProfilesValid) {
    return true;
  }

  return
    s.selectedMask != compactLastProfiles.selectedMask ||
    s.storedMask != compactLastProfiles.storedMask ||
    s.ackCmd != compactLastProfiles.ackCmd ||
    s.ackArg != compactLastProfiles.ackArg ||
    s.ackStatus != compactLastProfiles.ackStatus ||
    s.ackSeq != compactLastProfiles.ackSeq;
}

// =====================================================================PACKET SCHEDULER=====================================================================

uint8_t selectCompactType(
  const SharedStatus& s,
  bool urgent,
  uint32_t now
) {

  uint32_t intervalMs =
    uplinkIntervalS * 1000UL;

  // 1. health changed (including back to NORMAL)

  if (
    compactHealthValid &&
    s.health != compactLastHealth.health
  ) {
    return COMPACT_HEALTH;
  }

  // 2. new command acknowledgement

  if (
    compactProfilesValid &&
    compactProfilesChanged(s)
  ) {
    return COMPACT_PROFILES;
  }

  // 3. first send of each type after joining

  if (!compactMeasurementsValid) {
    return COMPACT_MEASUREMENTS;
  }

  if (!compactHealthValid) {
    return COMPACT_HEALTH;
  }

  if (!compactProfilesValid) {
    return COMPACT_PROFILES;
  }

  if (!compactTrainingValid) {
    return COMPACT_TRAINING;
  }

  if (!compactUptimeValid) {
    return COMPACT_UPTIME;
  }

  // 4. measurements at least every 2 intervals

  if (
    now - compactMeasurementsMs >=
    intervalMs * 2UL
  ) {
    return COMPACT_MEASUREMENTS;
  }

  // 5. otherwise the oldest overdue type

  uint8_t overdueType = 0;
  uint32_t greatestAge = 0;

  uint32_t healthAge =
    now - compactHealthMs;

  uint32_t trainingAge =
    now - compactTrainingMs;

  uint32_t profilesAge =
    now - compactProfilesMs;

  uint32_t uptimeAge =
    now - compactUptimeMs;

  if (healthAge >= STATE_REFRESH_MS) {

    overdueType = COMPACT_HEALTH;
    greatestAge = healthAge;
  }

  if (
    profilesAge >= STATE_REFRESH_MS &&
    profilesAge > greatestAge
  ) {

    overdueType = COMPACT_PROFILES;
    greatestAge = profilesAge;
  }

  if (
    trainingAge >= STATE_REFRESH_MS &&
    trainingAge > greatestAge
  ) {

    overdueType = COMPACT_TRAINING;
    greatestAge = trainingAge;
  }

  if (
    uptimeAge >= UPTIME_REFRESH_MS &&
    uptimeAge > greatestAge
  ) {

    overdueType = COMPACT_UPTIME;
    greatestAge = uptimeAge;
  }

  if (overdueType != 0) {
    return overdueType;
  }

  // new profile acknowledgement

  if (compactProfilesChanged(s)) {
    return COMPACT_PROFILES;
  }

  // health, alerts or mode changed

  if (compactHealthChanged(s)) {
    return COMPACT_HEALTH;
  }

  // training information changed

  if (compactTrainingChanged(s)) {
    return COMPACT_TRAINING;
  }

  // repeated acknowledgement

  if (urgent) {
    return COMPACT_PROFILES;
  }

  // regular score update

  if (
    healthAge >= intervalMs * 2UL
  ) {
    return COMPACT_HEALTH;
  }

  return COMPACT_MEASUREMENTS;
}

// =====================================================================BUILD PACKET=====================================================================

size_t buildCompactPacket(
  uint8_t* buf,
  const SharedStatus& s,
  uint8_t type
) {

  if (!buf) {
    return 0;
  }

  size_t expectedLength = 0;

  switch (type) {

    case COMPACT_MEASUREMENTS:
      expectedLength = 16;
      break;

    case COMPACT_HEALTH:
      expectedLength = 16;
      break;

    case COMPACT_TRAINING:
      expectedLength = 12;
      break;

    case COMPACT_PROFILES:
      expectedLength = 13;
      break;

    case COMPACT_UPTIME:
      expectedLength = 10;
      break;

    default:
      return 0;
  }

  if (expectedLength > MAX_UPLINK_BYTES) {
    return 0;
  }

  packetSeq++;

  uint32_t uptime = millis() / 1000UL;

  // common header: 5 bytes

  buf[0] = type;
  buf[1] = DEVICE_ID;

  put16(buf, 2, packetSeq);

  buf[4] = (uint8_t)(uptime & 0xFF);

  size_t n = 5;

  switch (type) {

    // Measurements: 16 bytes total

    case COMPACT_MEASUREMENTS:

      put16(
        buf, n,
        clampU16(s.vibRms * 1000)
      );
      n += 2;

      put16(
        buf, n,
        clampU16(s.vibP2p * 1000)
      );
      n += 2;

      put16(
        buf, n,
        (uint16_t)clampI16(
          isnan(s.tempC)
            ? NAN
            : s.tempC * 100
        )
      );
      n += 2;

      put16(
        buf, n,
        (uint16_t)clampI16(
          s.tempRate * 100
        )
      );
      n += 2;

      put16(
        buf, n,
        clampU16(s.sound * 10)
      );
      n += 2;

      break;

    // Health and GMM: 16 bytes total

    case COMPACT_HEALTH:

      put16(
        buf, n,
        clampU16(s.score * 100)
      );
      n += 2;

      put16(
        buf, n,
        clampU16(s.maxScore * 100)
      );
      n += 2;

      buf[n++] = s.profileId;
      buf[n++] = s.mode;
      buf[n++] = s.health;
      buf[n++] = s.worstHealth;
      buf[n++] = compactAlertMask(s);
      buf[n++] = s.sensorFlags;

      break;

    // Training: 12 bytes total

    case COMPACT_TRAINING:

      buf[n++] = s.progress;

      put16(buf, n, s.remainingS);
      n += 2;

      buf[n++] = s.clusters;

      put16(buf, n, s.eventCount);
      n += 2;

      break;

    // Profile inventory and ACK: 13 bytes

    case COMPACT_PROFILES:

      buf[n++] = s.selectedMask;
      buf[n++] = s.storedMask;

      buf[n++] = s.ackCmd;
      buf[n++] = s.ackArg;
      buf[n++] = s.ackStatus;

      put16(buf, n, s.ackSeq);
      n += 2;

      break;

    // Full uptime: 10 bytes total

    case COMPACT_UPTIME:

      put32(buf, n, uptime);
      n += 4;

      break;
  }

  if (
    n >= MAX_UPLINK_BYTES ||
    n + 1 != expectedLength
  ) {
    return 0;
  }

  buf[n] = crc8(buf, n);

  return n + 1;
}

// =====================================================================RECORD SUCCESSFUL LOCAL TRANSMISSION=====================================================================

void recordCompactSent(
  const SharedStatus& s,
  uint8_t type,
  uint32_t now
) {

  compactLastType = type;

  switch (type) {

    case COMPACT_MEASUREMENTS:

      compactMeasurementsValid = true;
      compactMeasurementsMs = now;

      break;

    case COMPACT_HEALTH:

      compactLastHealth = s;
      compactHealthValid = true;
      compactHealthMs = now;

      compactLastAlertMask =
        compactAlertMask(s);

      break;

    case COMPACT_TRAINING:

      compactLastTraining = s;
      compactTrainingValid = true;
      compactTrainingMs = now;

      break;

    case COMPACT_PROFILES:

      compactLastProfiles = s;
      compactProfilesValid = true;
      compactProfilesMs = now;

      break;

    case COMPACT_UPTIME:

      compactUptimeValid = true;
      compactUptimeMs = now;

      break;
  }
}

// =====================================================================RESTORE DATA AFTER FAILED TRANSMISSION=====================================================================

void restoreCompactData(
  const SharedStatus& s,
  uint8_t type,
  bool wasUrgent
) {

  dataMutex.lock();

  if (type == COMPACT_HEALTH) {

    if (s.maxScore > shared.maxScore) {
      shared.maxScore = s.maxScore;
    }

    shared.alertsAccum |=
      s.alertsAccum | s.alerts;

    if (s.worstHealth > shared.worstHealth) {
      shared.worstHealth = s.worstHealth;
    }
  }

  if (wasUrgent) {
    urgentUplink = true;
  }

  dataMutex.unlock();
}

// =====================================================================DOWNLINK COMMANDS=====================================================================

void handleDownlink(
  const uint8_t* data,
  size_t len
) {

  if (!data || len == 0) {
    return;
  }

  // format: A5 COMMAND ARGUMENT SEQ_HIGH SEQ_LOW

  if (len == 5 && data[0] == 0xA5) {

    uint8_t cmd = data[1];
    uint8_t arg = data[2];

    uint16_t seq =
      ((uint16_t)data[3] << 8) |
      data[4];

    if (seq == 0) {
      return;
    }

    if (
      cmd != CMD_CALIBRATE &&
      cmd != CMD_SELECT_PROFILES &&
      cmd != CMD_DELETE_PROFILE &&
      cmd != CMD_CANCEL_TRAIN
    ) {

      logMsg(
        "[LoRa] unsupported profile command"
      );

      return;
    }

    if (
      (cmd == CMD_CALIBRATE ||
       cmd == CMD_DELETE_PROFILE ||
       cmd == CMD_CANCEL_TRAIN) &&
      (arg < 1 || arg > NUM_PROFILES)
    ) {

      logMsg("[LoRa] invalid profile ID");

      return;
    }

    if (
      cmd == CMD_SELECT_PROFILES &&
      (arg == 0 || (arg & ~0x3Fu))
    ) {

      logMsg("[LoRa] invalid monitoring mask");

      return;
    }

    logMsg(
      "[LoRa] command %u arg %u seq %u",
      cmd,
      arg,
      seq
    );

    requestCommandEx(cmd, arg, seq);

    return;
  }

  // short format: COMMAND ARGUMENT (2 or 3 bytes, no sequence number)

  if (len != 2 && len != 3) {
    return;
  }

  uint8_t cmd = data[0];

  uint16_t arg = (len == 2)
    ? data[1]
    : ((uint16_t)data[1] << 8) | data[2];

  if (
    cmd == CMD_SELECT_PROFILES &&
    (arg == 0 || (arg & ~0x3Fu))
  ) {
    return;
  }

  if (
    (cmd == CMD_CALIBRATE ||
     cmd == CMD_LOAD_PROFILE ||
     cmd == CMD_DELETE_PROFILE) &&
    (arg < 1 || arg > NUM_PROFILES)
  ) {
    return;
  }

  if (
    cmd >= CMD_CALIBRATE &&
    cmd <= CMD_DELETE_PROFILE
  ) {
    requestCommand(cmd, arg);
  }
}

// =====================================================================LORAWAN BACKGROUND THREAD=====================================================================

void loraTask() {

  loraState = LORA_OFF;

  if (!modem.begin(EU868)) {

    loraState = LORA_RADIO_ERROR;

    logMsg(
      "[LoRa] ERROR: Vision Shield modem did not start"
    );

    logMsg(
      "[LoRa] Check Vision Shield and MKRWAN library"
    );

    return;
  }

  logMsg(
    "[LoRa] modem: %s",
    modem.version().c_str()
  );

  String actualEui = modem.deviceEUI();

  logMsg(
    "[LoRa] modem DevEUI: %s",
    actualEui.c_str()
  );

  uint32_t retryMs = 15000;
  uint32_t lastUplinkMs = 0;

  int consecutiveSendFailures = 0;

  bool firstUplink = true;
  bool joined = false;

  modem.minPollInterval(60);

  while (true) {

    // 1. Join network

    if (!joined) {

      loraState = LORA_JOINING;

      logMsg(
        "[LoRa] joining ChirpStack EU868..."
      );

      int connected = modem.joinOTAA(
        String(LORA_JOIN_EUI),
        String(LORA_APP_KEY),
        String(LORA_DEV_EUI),
        60000
      );

      if (connected) {

        joined = true;
        loraState = LORA_JOINED;

        if (linkLost) {

          dataMutex.lock();

          shared.alertsAccum |= ALERT_LINK_LOST;

          dataMutex.unlock();

          linkEventPending = true;
        }

        linkLost = false;

        consecutiveSendFailures = 0;

        retryMs = 15000;
        firstUplink = true;

        resetCompactState();

        modem.setADR(true);
        modem.setPort(UPLINK_FPORT);

        logMsg(
          "[LoRa] joined. DevAddr %s",
          modem.getDevAddr().c_str()
        );

      } else {

        logMsg(
          "[LoRa] join failed; retry in %lu s",
          (unsigned long)(retryMs / 1000)
        );

        delay(retryMs);

        retryMs = min(
          retryMs * 2,
          (uint32_t)300000
        );

        continue;
      }
    }

    // 2. Wait for next transmission

    uint32_t now = millis();

    uint32_t elapsed =
      now - lastUplinkMs;

    uint32_t normalInterval =
      uplinkIntervalS * 1000UL;

    uint32_t urgentInterval =
      min(
        normalInterval,
        URGENT_MIN_INTERVAL_MS
      );

    bool due =
      firstUplink ||
      elapsed >= normalInterval ||
      (
        urgentUplink &&
        consecutiveSendFailures == 0 &&
        elapsed >= urgentInterval
      );

    if (!due) {

      delay(200);

      continue;
    }

    // 3. Snapshot monitoring data

    dataMutex.lock();

    bool wasUrgent = urgentUplink;

    urgentUplink = false;

    SharedStatus s = shared;

    uint8_t packetType =
      selectCompactType(
        s,
        wasUrgent,
        now
      );

    // reset accumulators after a health packet

    if (packetType == COMPACT_HEALTH) {

      shared.maxScore = shared.score;
      shared.worstHealth = shared.health;
      shared.alertsAccum = 0;
    }

    dataMutex.unlock();

    // 4. Build packet

    uint8_t up[MAX_UPLINK_BYTES];

    size_t payloadLen =
      buildCompactPacket(
        up,
        s,
        packetType
      );

    if (
      payloadLen == 0 ||
      payloadLen > MAX_UPLINK_BYTES
    ) {

      logMsg("[LoRa] invalid compact payload");

      restoreCompactData(
        s,
        packetType,
        wasUrgent
      );

      lastUplinkMs = millis();
      firstUplink = false;

      delay(200);

      continue;
    }

    // 5. Transmit actual packet length

    modem.setPort(UPLINK_FPORT);

    modem.beginPacket();

    modem.write(up, payloadLen);

    logMsg(
      "TX,%u,%lu",
      packetSeq,
      (unsigned long)millis()
    );

    int sent = modem.endPacket(false);

    lastUplinkMs = millis();
    firstUplink = false;

    if (sent > 0) {

      recordCompactSent(
        s,
        packetType,
        lastUplinkMs
      );

      consecutiveSendFailures = 0;

      // keep an urgent send pending

      if (wasUrgent) {

  dataMutex.lock();

  bool healthPending =
    !compactHealthValid ||
    shared.health != compactLastHealth.health ||
    shared.mode != compactLastHealth.mode;

  bool profilePending =
    compactProfilesChanged(shared);

  if (
    healthPending ||
    profilePending ||
    (
      packetType != COMPACT_PROFILES &&
      packetType != COMPACT_HEALTH
    )
  ) {
    urgentUplink = true;
  }

  dataMutex.unlock();
}


      logMsg(
        "[LoRa] uplink sent (%u bytes, type 0x%02X)",
        (unsigned)payloadLen,
        (unsigned)packetType
      );

    } else {

      restoreCompactData(
        s,
        packetType,
        wasUrgent
      );

      consecutiveSendFailures++;

      logMsg(
        "[LoRa] uplink failed (result %d, %d consecutive)",
        sent,
        consecutiveSendFailures
      );

      if (
        consecutiveSendFailures >=
        LINK_LOST_AFTER
      ) {

        if (!linkLost) {

          linkLost = true;
          linkEventPending = true;
        }

        joined = false;
        loraState = LORA_JOINING;
      }
    }

    // 6. Receive optional downlink

    delay(1000);

    if (modem.available()) {

      uint8_t down[32];
      size_t downLen = 0;

      while (
        modem.available() &&
        downLen < sizeof(down)
      ) {

        int c = modem.read();

        if (c >= 0) {

          down[downLen++] = (uint8_t)c;
        }
      }

      uint8_t downPort =
        modem.getDownlinkPort();

      logMsg(
        "[LoRa] downlink: port %u, %u bytes",
        downPort,
        (unsigned)downLen
      );

      if (
        downPort == DOWNLINK_FPORT &&
        downLen > 0
      ) {

        handleDownlink(
          down,
          downLen
        );
      }
    }
  }
}