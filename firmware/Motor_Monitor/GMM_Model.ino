// =====================================================================GMM MODEL=====================================================================

// =====================================================================TRAINING=====================================================================

void normalizeFeatures(const float* raw, const MotorProfile& p, float* z) {
  for (int j = 0; j < NUM_FEATURES; j++) z[j] = (raw[j] - p.featureMean[j]) / p.featureStd[j];
}

float squaredDistance(const float* a, const float* b) {
  float s = 0;
  for (int j = 0; j < NUM_FEATURES; j++) { float d = a[j] - b[j]; s += d * d; }
  return s;
}

// Closest cluster centre (bestSq = squared distance)
int nearestCentroid(const float* z, const float centroids[][NUM_FEATURES], int k, float& bestSq) {
  int best = 0;
  bestSq = squaredDistance(z, centroids[0]);
  for (int c = 1; c < k; c++) {
    float d = squaredDistance(z, centroids[c]);
    if (d < bestSq) { bestSq = d; best = c; }
  }
  return best;
}

// K-Means (starting point for the GMM)
float runKMeans(int n, int k, float centroids[][NUM_FEATURES], int counts[]) {
  int first = 0;
  float bestNorm = 1e30f;
  for (int i = 0; i < n; i++) {
    float s = 0;
    for (int j = 0; j < NUM_FEATURES; j++) s += normData[i][j] * normData[i][j];
    if (s < bestNorm) { bestNorm = s; first = i; }
  }
  memcpy(centroids[0], normData[first], sizeof(float) * NUM_FEATURES);
  for (int c = 1; c < k; c++) {
    int farthest = 0;
    float farthestDist = -1;
    for (int i = 0; i < n; i++) {
      float d;
      nearestCentroid(normData[i], centroids, c, d);
      if (d > farthestDist) { farthestDist = d; farthest = i; }
    }
    memcpy(centroids[c], normData[farthest], sizeof(float) * NUM_FEATURES);
  }

  for (int i = 0; i < n; i++) clusterOf[i] = -1;
  for (int iter = 0; iter < KMEANS_MAX_ITER; iter++) {
    // assign each point to its nearest centre
    bool changed = false;
    for (int i = 0; i < n; i++) {
      float d;
      int c = nearestCentroid(normData[i], centroids, k, d);
      if (c != clusterOf[i]) { clusterOf[i] = c; changed = true; }
    }
    // move each centre to the average of its points
    float sums[MAX_CLUSTERS][NUM_FEATURES];
    memset(sums, 0, sizeof(sums));
    for (int c = 0; c < k; c++) counts[c] = 0;
    for (int i = 0; i < n; i++) {
      counts[clusterOf[i]]++;
      for (int j = 0; j < NUM_FEATURES; j++) sums[clusterOf[i]][j] += normData[i][j];
    }
    for (int c = 0; c < k; c++) {
      if (counts[c] == 0) continue;   // empty cluster: keep centre
      for (int j = 0; j < NUM_FEATURES; j++) centroids[c][j] = sums[c][j] / counts[c];
    }
    if (!changed) break;
  }

  float wcss = 0;
  for (int i = 0; i < n; i++) wcss += squaredDistance(normData[i], centroids[clusterOf[i]]);
  return wcss;
}

// Gaussian Mixture Model (diagonal covariance)

void gmmLogConsts(int k, const float var[][NUM_FEATURES], const float w[], float logConst[]) {
  for (int c = 0; c < k; c++) {
    double s = 0;
    for (int j = 0; j < NUM_FEATURES; j++) s += log(2.0 * M_PI * var[c][j]);
    logConst[c] = (float)(log(max(w[c], 1e-6f)) - 0.5 * s);
  }
}

// log p(z) and the best-matching cluster
double gmmLogLik(const float* z, int k, const float mu[][NUM_FEATURES], const float var[][NUM_FEATURES],
                 const float logConst[], double logp[], int& best) {
  double top = -1e300;
  best = 0;
  for (int c = 0; c < k; c++) {
    double s = 0;
    for (int j = 0; j < NUM_FEATURES; j++) { double d = z[j] - mu[c][j]; s += d * d / var[c][j]; }
    logp[c] = logConst[c] - 0.5 * s;
    if (logp[c] > top) { top = logp[c]; best = c; }
  }
  double sum = 0;
  for (int c = 0; c < k; c++) sum += exp(logp[c] - top);
  return top + log(sum);
}

// Fit a k-cluster GMM with EM
double fitGmm(int n, int k, float mu[][NUM_FEATURES], float var[][NUM_FEATURES], float w[], float& minWeight) {
  int counts[MAX_CLUSTERS];
  runKMeans(n, k, mu, counts);                       // starting centres
  for (int c = 0; c < k; c++) {                      // starting variances and weights
    double sq[NUM_FEATURES] = { 0 };
    for (int i = 0; i < n; i++)
      if (clusterOf[i] == c)
        for (int j = 0; j < NUM_FEATURES; j++) { double d = normData[i][j] - mu[c][j]; sq[j] += d * d; }
    for (int j = 0; j < NUM_FEATURES; j++) var[c][j] = max((float)(counts[c] ? sq[j] / counts[c] : 1.0), GMM_MIN_VAR_F[j]);
    w[c] = max((float)counts[c] / n, 1e-3f);
  }

  double ll = -1e300, prevLL = -1e300;
  for (int iter = 0; iter < GMM_MAX_ITER; iter++) {
    // E-step: how much each point belongs to each cluster
    float logConst[MAX_CLUSTERS];
    gmmLogConsts(k, var, w, logConst);
    double R[MAX_CLUSTERS] = { 0 }, S1[MAX_CLUSTERS][NUM_FEATURES] = { { 0 } }, S2[MAX_CLUSTERS][NUM_FEATURES] = { { 0 } };
    ll = 0;
    for (int i = 0; i < n; i++) {
      double logp[MAX_CLUSTERS];
      int best;
      double total = gmmLogLik(normData[i], k, mu, var, logConst, logp, best);
      ll += total;
      for (int c = 0; c < k; c++) {
        double r = exp(logp[c] - total);
        R[c] += r;
        for (int j = 0; j < NUM_FEATURES; j++) { S1[c][j] += r * normData[i][j]; S2[c][j] += r * normData[i][j] * normData[i][j]; }
      }
    }
    // M-step: update weights, centres, variances
    for (int c = 0; c < k; c++) {
      if (R[c] < 1e-6) continue;                     // empty cluster: keep values
      w[c] = (float)(R[c] / n);
      for (int j = 0; j < NUM_FEATURES; j++) {
        double m = S1[c][j] / R[c];
        mu[c][j] = (float)m;
        var[c][j] = max((float)(S2[c][j] / R[c] - m * m), GMM_MIN_VAR_F[j]);
      }
    }
    if (iter > 0 && ll - prevLL < 1e-4 * n) break;   // converged
    prevLL = ll;
  }
  minWeight = 1;
  for (int c = 0; c < k; c++) minWeight = min(minWeight, w[c]);
  return ll;
}

// Anomaly distance of z
float gmmDistance(const float* z, const MotorProfile& p, int& best) {
  double logp[MAX_CLUSTERS];
  double nll = -gmmLogLik(z, p.numClusters, p.centroids, p.variances, p.logConst, logp, best);
  double d2 = 2.0 * (nll - p.nllOffset);
  return d2 > 0 ? (float)sqrt(d2) : 0.0f;
}

// Frequency-band check: largest band deviation
float bandZmax(const float* band, const MotorProfile& p, int& worst) {
  float zmax = 0;
  worst = 0;
  for (int b = 0; b < NUM_BANDS; b++) {
    float z = fabsf(logf(max(band[b], BAND_LEVEL_FLOOR_G)) - p.bandMean[b]) / p.bandSd[b];
    if (z > zmax) { zmax = z; worst = b; }
  }
  return zmax;
}

// Band score (1.0 = at the limit, 0 when off)
float bandScore(const Window& w, const MotorProfile& p, int& worst) {
  worst = -1;
  if (!bandCheckEnabled || !USE_VIBRATION || (w.sensorFlags & SENSOR_ACCEL_ERROR) || !(p.bandLimit > 0)) return 0;
  return bandZmax(w.band, p, worst) / p.bandLimit;
}

int compareFloats(const void* a, const void* b) {
  float fa = *(const float*)a, fb = *(const float*)b;
  return (fa > fb) - (fa < fb);
}


// Train a profile from the collected windows
CalResult trainProfile(int n, int expectedWindows, uint8_t profileId, MotorProfile& p) {
  memset(&p, 0, sizeof(p));
  p.magic = PROFILE_MAGIC;
  p.profileId = profileId;
  if (n < 20 || n < expectedWindows * MIN_VALID_FRACTION) return CAL_FAIL_TOO_FEW_VALID;

  // Step 1: remove outliers
  static float colBuf[MAX_CAL_WINDOWS];
  static bool  rejected[MAX_CAL_WINDOWS];
  for (int i = 0; i < n; i++) rejected[i] = false;
  for (int j = 0; j < NUM_FEATURES; j++) {
    for (int i = 0; i < n; i++) colBuf[i] = calData[i][j];
    qsort(colBuf, n, sizeof(float), compareFloats);
    float med = colBuf[n / 2];
    for (int i = 0; i < n; i++) colBuf[i] = fabsf(calData[i][j] - med);
    qsort(colBuf, n, sizeof(float), compareFloats);
    float rsd = 1.4826f * colBuf[n / 2];                 // MAD -> std units
    rsd = max(rsd, STD_FLOOR_ABS[j]);
    rsd = max(rsd, STD_FLOOR_REL[j] * fabsf(med));
    for (int i = 0; i < n; i++) if (fabsf(calData[i][j] - med) > OUTLIER_Z * rsd) rejected[i] = true;
  }
  int kept = 0;
  for (int i = 0; i < n; i++) if (!rejected[i]) kept++;
  if (kept < n * 0.80f) return CAL_FAIL_UNSTABLE;

  // Step 2: mean / spread, then normalise
  for (int j = 0; j < NUM_FEATURES; j++) {
    double s = 0, ss = 0;
    for (int i = 0; i < n; i++) if (!rejected[i]) { s += calData[i][j]; ss += (double)calData[i][j] * calData[i][j]; }
    double mean = s / kept;
    double var = ss / kept - mean * mean;
    float sd = (var > 0) ? (float)sqrt(var) : 0;
    sd = max(sd, STD_FLOOR_ABS[j]);
    sd = max(sd, STD_FLOOR_REL[j] * fabsf((float)mean));
    p.featureMean[j] = (float)mean;
    p.featureStd[j] = sd;
  }
  { int m = 0; for (int i = 0; i < n; i++) if (!rejected[i]) normalizeFeatures(calData[i], p, normData[m++]); }

  // Step 3: try 1-4 clusters, keep the lowest BIC
  double bestBic = 1e300;
  for (int k = 1; k <= MAX_CLUSTERS; k++) {
    float mu[MAX_CLUSTERS][NUM_FEATURES] = {}, var[MAX_CLUSTERS][NUM_FEATURES] = {}, w[MAX_CLUSTERS] = {}, minW;
    double ll = fitGmm(kept, k, mu, var, w, minW);
    int params = k * 2 * NUM_FEATURES + (k - 1);
    double bic = -2.0 * ll + params * log((double)kept);
    { char b1[12], b2[16]; logMsg("[TRAIN] k=%d minWeight %s BIC %s%s", k, f2s(minW, 3, b1), f2s((float)bic, 1, b2),
                                  (k > 1 && minW < MIN_CLUSTER_FRACTION) ? " (rejected: cluster < 5%)" : ""); }
    if (k > 1 && minW < MIN_CLUSTER_FRACTION) continue;
    if (bic < bestBic) {
      bestBic = bic;
      p.numClusters = k;
      memcpy(p.centroids, mu, sizeof(mu));
      memcpy(p.variances, var, sizeof(var));
      gmmLogConsts(k, var, w, p.logConst);
    }
  }
  p.nllOffset = 1e30f;
  for (int c = 0; c < p.numClusters; c++) p.nllOffset = min(p.nllOffset, -p.logConst[c]);

  // Step 4: anomaly threshold
  for (int i = 0; i < kept; i++) {
    int best;
    distBuf[i] = gmmDistance(normData[i], p, best);
  }
  qsort(distBuf, kept, sizeof(float), compareFloats);
  int idx = (int)ceilf(THRESHOLD_PERCENTILE * kept) - 1;
  if (idx < 0) idx = 0;
  if (idx >= kept) idx = kept - 1;
  p.threshold = max(distBuf[idx] * THRESHOLD_MARGIN, MIN_THRESHOLD);
  p.windowsUsed = kept;

  // Step 5: frequency-band limits
  if (USE_VIBRATION) {
    for (int b = 0; b < NUM_BANDS; b++) {
      int m = 0;
      for (int i = 0; i < n; i++) if (!rejected[i]) colBuf[m++] = logf(max(calBands[i][b], BAND_LEVEL_FLOOR_G));
      qsort(colBuf, m, sizeof(float), compareFloats);
      float med = colBuf[m / 2];
      for (int i = 0; i < m; i++) colBuf[i] = fabsf(colBuf[i] - med);
      qsort(colBuf, m, sizeof(float), compareFloats);
      p.bandMean[b] = med;
      p.bandSd[b] = max(1.4826f * colBuf[m / 2], BAND_SD_FLOOR);
    }
    int m = 0, worst;
    for (int i = 0; i < n; i++) if (!rejected[i]) distBuf[m++] = bandZmax(calBands[i], p, worst);
    qsort(distBuf, m, sizeof(float), compareFloats);
    int bi = (int)ceilf(BAND_PERCENTILE * m) - 1;
    if (bi < 0) bi = 0;
    if (bi >= m) bi = m - 1;
    p.bandLimit = max(distBuf[bi], BAND_MIN_LIMIT);
  }

  // Step 6: training warnings
  if (USE_VIBRATION && p.featureMean[0] < MOTOR_OFF_VIB_G) p.calibrationAlerts |= ALERT_CAL_WARNING;   // motor off?
  float recentRate = 0;
  int recent = min(n, 60);
  for (int i = n - recent; i < n; i++) recentRate += calData[i][3];
  if (fabsf(recentRate / recent) > TEMP_UNSTABLE_C_MIN) p.calibrationAlerts |= ALERT_CAL_WARNING;   // still warming up

  p.checksum = checksum32((const uint8_t*)&p, offsetof(MotorProfile, checksum));
  return CAL_OK;
}

// =====================================================================MONITORING=====================================================================

void resetMonitoringState() {
  currentScore = 0;
  health = HEALTH_NORMAL;
  activeAlerts = 0;
  levelCount = 0;
  levelHead = 0;
  abnormalStreak = 0;
  calmStreak = 0;
}

// Background-noise filter: sound only counts if vibration also changed
void ignoreBackgroundSound(float* f, const MotorProfile& p, uint8_t sensorFlags) {
  if (!MICROPHONE_INSTALLED || !USE_VIBRATION) return;
  if (sensorFlags & (SENSOR_ACCEL_ERROR | SENSOR_MIC_ERROR)) return;   // cannot compare
  float vibZ = max(fabsf(f[0] - p.featureMean[0]) / p.featureStd[0],
                   fabsf(f[1] - p.featureMean[1]) / p.featureStd[1]);
  if (vibZ < SOUND_NEEDS_VIB_Z) f[4] = p.featureMean[4];
}

void monitorStep(const Window& w) {
  // failed sensors are treated as normal
  float f[NUM_FEATURES];
  memcpy(f, w.f, sizeof(f));
  int working = 3;
  if (w.sensorFlags & SENSOR_ACCEL_ERROR) { f[0] = activeProfile.featureMean[0]; f[1] = activeProfile.featureMean[1]; f[5] = activeProfile.featureMean[5]; working--; }
  if (w.sensorFlags & SENSOR_TEMP_ERROR)  { f[2] = activeProfile.featureMean[2]; f[3] = activeProfile.featureMean[3]; working--; }
  if (w.sensorFlags & SENSOR_MIC_ERROR)   { f[4] = activeProfile.featureMean[4]; working--; }
  if (working == 0) return;   // no sensor left: keep last health
  ignoreBackgroundSound(f, activeProfile, w.sensorFlags);   // ignore background sound

  // 1) normalise
  float z[NUM_FEATURES];
  normalizeFeatures(f, activeProfile, z);

  // 2) GMM score (1.0 = edge of normal)
  int c;
  currentScore = gmmDistance(z, activeProfile, c) / activeProfile.threshold;
  // 3) final score = max(GMM score, band score)
  const float gmmScore = currentScore;
  int worstBand;
  const float bScore = bandScore(w, activeProfile, worstBand);
  if (bScore > currentScore) currentScore = bScore;
  uint8_t level = (currentScore >= CRITICAL_SCORE) ? 2 : (currentScore >= 1.0f ? 1 : 0);
  memcpy(diagZ, z, sizeof(z)); diagCluster = c; diagLevel = level;          // diagnostics
  diagDistance = gmmScore * activeProfile.threshold;
  diagGmmScore = gmmScore; diagBandScore = bScore; diagBandWorst = worstBand;

  // 4) persistence (2 of the last 3 windows)
  levelHistory[levelHead] = level;
  levelHead = (levelHead + 1) % PERSIST_WINDOWS;
  if (levelCount < PERSIST_WINDOWS) levelCount++;
  int atLeastWarning = 0, critical = 0;
  for (int i = 0; i < levelCount; i++) {
    if (levelHistory[i] >= 1) atLeastWarning++;
    if (levelHistory[i] >= 2) critical++;
  }
  Health newHealth = HEALTH_NORMAL;
  if (critical >= PERSIST_REQUIRED) newHealth = HEALTH_CRITICAL;
  else if (atLeastWarning >= PERSIST_REQUIRED) newHealth = HEALTH_WARNING;
  // recovery after 3 calm windows
  uint8_t calmBelow = (activeAlerts & ALERT_PERSISTENT) ? 1 : health;
  calmStreak = (level < calmBelow) ? calmStreak + 1 : 0;
  if (newHealth < health && calmStreak < RECOVERY_WINDOWS) newHealth = health;

  // 5) which sensor caused the alarm
  uint8_t alerts = 0;
  // escalation counts abnormal windows only
  abnormalStreak = (newHealth >= HEALTH_WARNING && level >= 1) ? abnormalStreak + 1 : 0;
  if (newHealth >= HEALTH_WARNING && level == 0) {
    // recovering: keep previous cause
    alerts = activeAlerts & (ALERT_VIBRATION | ALERT_TEMPERATURE | ALERT_SOUND | ALERT_PERSISTENT);
  } else if (newHealth >= HEALTH_WARNING) {
    float dev[NUM_FEATURES], largest = 0;
    for (int j = 0; j < NUM_FEATURES; j++) {
      dev[j] = fabsf(z[j] - activeProfile.centroids[c][j]) / sqrtf(activeProfile.variances[c][j]);
      largest = max(largest, dev[j]);
    }
    // temperature blamed only if clearly off
    bool tempReallyOff = fabsf(w.f[2] - activeProfile.featureMean[2]) >= TEMP_BLAME_MIN_C ||
                         fabsf(w.f[3] - activeProfile.featureMean[3]) >= TEMP_RATE_BLAME_MIN;
    if (!tempReallyOff) {
      dev[2] = dev[3] = 0;
      largest = 0;
      for (int j = 0; j < NUM_FEATURES; j++) largest = max(largest, dev[j]);
    }
    if (dev[0] >= 0.5f * largest || dev[1] >= 0.5f * largest || dev[5] >= 0.5f * largest) alerts |= ALERT_VIBRATION;
    if (tempReallyOff && (dev[2] >= 0.5f * largest || dev[3] >= 0.5f * largest)) alerts |= ALERT_TEMPERATURE;
    if (MICROPHONE_INSTALLED && dev[4] >= 0.5f * largest) alerts |= ALERT_SOUND;
    // band fault = vibration
    if (bScore >= 1.0f) alerts = (gmmScore < 1.0f) ? ALERT_VIBRATION : (alerts | ALERT_VIBRATION);
    if (abnormalStreak >= ESCALATE_WINDOWS) { newHealth = HEALTH_CRITICAL; alerts |= ALERT_PERSISTENT; }
  }

  // 6) absolute temperature limit (independent of the model)
  if (!(w.sensorFlags & SENSOR_TEMP_ERROR) && w.f[2] >= TEMP_ABSOLUTE_LIMIT_C) { newHealth = HEALTH_CRITICAL; alerts |= ALERT_TEMP_LIMIT | ALERT_TEMPERATURE; }

  activeAlerts = alerts;
  if (newHealth != health) {
    char sBuf[12], text[120];
    snprintf(text, sizeof(text), "health %s -> %s, score %s, level %u, alerts 0x%02X, abn %d, calm %d, profile %u",
             HEALTH_NAMES[health], HEALTH_NAMES[newHealth], f2s(currentScore, 2, sBuf), level, alerts,
             abnormalStreak, calmStreak, activeProfile.profileId);
    health = newHealth;
    calmStreak = 0;
    eventCount++;
    logEvent("HEALTH", text, w);
    urgentUplink = true;   // send to the dashboard as soon as allowed
  }
}



// =====================================================================PRINT MODEL ("model" command)=====================================================================
void printModel(const MotorProfile& p) {
  char a[6][16];
  logMsg("[MODEL] ===== profile %u: %u clusters, %u training windows =====", p.profileId, p.numClusters, p.windowsUsed);
  logMsg("[MODEL] threshold %s | nllOffset %s | score = distance / threshold",
         f2s(p.threshold, 3, a[0]), f2s(p.nllOffset, 3, a[1]));
  logMsg("[MODEL] normalisation (z = (value - mean) / spread):");
  for (int j = 0; j < NUM_FEATURES; j++)
    logMsg("[MODEL]   %-16s mean %s  spread %s", FEATURE_NAMES[j],
           f2s(p.featureMean[j], 4, a[0]), f2s(p.featureStd[j], 4, a[1]));
  for (int c = 0; c < p.numClusters; c++) {
    double s = 0;
    for (int j = 0; j < NUM_FEATURES; j++) s += log(2.0 * M_PI * p.variances[c][j]);
    double weight = exp(p.logConst[c] + 0.5 * s);
    logMsg("[MODEL] cluster %d: WEIGHT %s %%", c, f2s((float)(weight * 100.0), 1, a[0]));
    for (int j = 0; j < NUM_FEATURES; j++) {
      float centreReal = p.featureMean[j] + p.centroids[c][j] * p.featureStd[j];
      float spreadReal = sqrtf(p.variances[c][j]) * p.featureStd[j];
      logMsg("[MODEL]   %-16s centre %s (z %s)  spread %s (variance z %s)", FEATURE_NAMES[j],
             f2s(centreReal, 4, a[0]), f2s(p.centroids[c][j], 3, a[1]),
             f2s(spreadReal, 4, a[2]), f2s(p.variances[c][j], 3, a[3]));
    }
  }
  logMsg("[MODEL] ===== end of model =====");
}
