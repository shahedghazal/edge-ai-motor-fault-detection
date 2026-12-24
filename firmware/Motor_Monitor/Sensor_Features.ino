// =====================================================================SENSORS AND FEATURES=====================================================================

// ADXL345 accelerometer (I2C)
bool adxlWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(adxlAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool adxlRead(uint8_t reg, uint8_t* buf, uint8_t count) {
  Wire.beginTransmission(adxlAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(adxlAddress, count) != count) return false;
  for (uint8_t i = 0; i < count; i++) buf[i] = Wire.read();
  return true;
}

// Finds the ADXL345 (0x1D or 0x53), checks its ID and configures it
bool initAccelerometer() {
  const uint8_t addresses[2] = { 0x1D, 0x53 };
  for (int i = 0; i < 2; i++) {
    adxlAddress = addresses[i];
    uint8_t id = 0;
    if (adxlRead(0x00, &id, 1) && id == 0xE5) {          // device ID must be 0xE5
      bool ok = adxlWrite(0x2C, 0x0D)                      // 800 Hz output rate
             && adxlWrite(0x31, 0x0B)                      // full resolution, +-16 g
             && adxlWrite(0x2D, 0x08);                     // start measuring
      accelPresent = ok;
      return ok;
    }
  }
  accelPresent = false;
  return false;
}

// Reads one sample in g (3.9 mg per bit)
bool readAccelG(float a[3]) {
  uint8_t raw[6];
  if (!adxlRead(0x32, raw, 6)) return false;
  for (int axis = 0; axis < 3; axis++) {
    int16_t v = (int16_t)((raw[2 * axis + 1] << 8) | raw[2 * axis]);
    a[axis] = v * 0.0039f;
  }
  return true;
}

// FFT: dominant frequency and band levels
static float accelBuf[3][FFT_N];        // samples of the current window
static float fftRe[FFT_N], fftIm[FFT_N], fftPower[FFT_N / 2];

// In-place radix-2 FFT (n = power of 2)
void fft(float* re, float* im, int n) {
  for (int i = 1, j = 0; i < n; i++) {           // bit-reversal order
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int len = 2; len <= n; len <<= 1) {       // butterflies
    float ang = -2.0f * (float)M_PI / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0; k < len / 2; k++) {
        float wr = cosf(ang * k), wi = sinf(ang * k);
        int a = i + k, b = a + len / 2;
        float tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
        re[b] = re[a] - tr; im[b] = im[a] - ti;
        re[a] += tr;        im[a] += ti;
      }
    }
  }
}

// Strongest vibration frequency (Hz) and band levels (lastBandG)
float dominantFrequency(const double mean[3]) {
  const float fs = 1e6f / ACCEL_PERIOD_US;       // 800 Hz
  memset(fftPower, 0, sizeof(fftPower));
  for (int axis = 0; axis < 3; axis++) {
    for (int i = 0; i < FFT_N; i++) {
      float hann = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (FFT_N - 1));
      fftRe[i] = (accelBuf[axis][i] - (float)mean[axis]) * hann;
      fftIm[i] = 0;
    }
    fft(fftRe, fftIm, FFT_N);
    for (int k = 0; k < FFT_N / 2; k++) fftPower[k] += fftRe[k] * fftRe[k] + fftIm[k] * fftIm[k];
  }
  int kMin = max(2, (int)ceilf(FFT_MIN_HZ * FFT_N / fs)), best = kMin;
  for (int k = kMin; k < FFT_N / 2 - 1; k++) if (fftPower[k] > fftPower[best]) best = k;
  // Band RMS (Parseval, Hann window): rms^2 = 2 * sum(P) / (N^2 * 0.375)
  const float toG2 = 2.0f / ((float)FFT_N * FFT_N * 0.375f);
  for (int bnd = 0; bnd < NUM_BANDS; bnd++) {
    int k0 = (int)ceilf(BAND_EDGES_HZ[bnd] * FFT_N / fs), k1 = (int)ceilf(BAND_EDGES_HZ[bnd + 1] * FFT_N / fs);
    if (k1 > FFT_N / 2) k1 = FFT_N / 2;
    double sumP = 0;
    for (int k = k0; k < k1; k++) sumP += fftPower[k];
    lastBandG[bnd] = sqrtf((float)sumP * toG2);
  }
  float a = fftPower[best - 1], b = fftPower[best], c = fftPower[best + 1];
  float den = a - 2 * b + c, delta = (den != 0) ? 0.5f * (a - c) / den : 0;   // refine the peak between bins
  if (delta > 0.5f) delta = 0.5f;
  if (delta < -0.5f) delta = -0.5f;
  return (best + delta) * fs / FFT_N;
}

// Vibration RMS, peak-to-peak and frequency of one window
bool measureVibration(float& vibRms, float& vibP2p, float& vibFreq) {
  if (!accelPresent && !initAccelerometer()) return false;   // try to reconnect
  double sum[3] = { 0, 0, 0 }, sumSq[3] = { 0, 0, 0 };
  float minV[3] = { 1e9f, 1e9f, 1e9f }, maxV[3] = { -1e9f, -1e9f, -1e9f };
  int good = 0, bad = 0;
  uint32_t nextUs = micros(), prevUs = 0, maxGap = 0;
  uint16_t late = 0;
  for (int i = 0; i < ACCEL_SAMPLES; i++) {
    while ((int32_t)(micros() - nextUs) < 0) { }            // wait for the next sample
    nextUs += ACCEL_PERIOD_US;
    uint32_t nowUs = micros();                              // sampling gaps
    if (i > 0) { uint32_t g = nowUs - prevUs; if (g > maxGap) maxGap = g; if (g > 2 * ACCEL_PERIOD_US) late++; }
    prevUs = nowUs;
    float a[3];
    if (!readAccelG(a)) { bad++; continue; }
    if (good < FFT_N) for (int axis = 0; axis < 3; axis++) accelBuf[axis][good] = a[axis];
    good++;
    for (int axis = 0; axis < 3; axis++) {
      sum[axis] += a[axis];
      sumSq[axis] += (double)a[axis] * a[axis];
      if (a[axis] < minV[axis]) minV[axis] = a[axis];
      if (a[axis] > maxV[axis]) maxV[axis] = a[axis];
    }
  }
  diagMaxGapUs = maxGap; diagLateSamples = late;
  if (good < ACCEL_SAMPLES * 9 / 10) { accelPresent = false; return false; }   // too many failed reads
  double variance = 0;
  float p2p = 0;
  for (int axis = 0; axis < 3; axis++) {
    double mean = sum[axis] / good;
    double var = sumSq[axis] / good - mean * mean;
    if (var > 0) variance += var;
    p2p = max(p2p, maxV[axis] - minV[axis]);
  }
  if (variance == 0) return false;   // no noise at all = data stuck
  vibRms = (float)sqrt(variance);
  vibP2p = p2p;
  static float lastFreq = 0;
  if (good >= FFT_N) {
    double mean[3] = { sum[0] / good, sum[1] / good, sum[2] / good };
    lastFreq = dominantFrequency(mean);
  }
  vibFreq = lastFreq;                // too few samples for the FFT: keep the last value
  return true;
}

// PDM microphones (2 channels, read in the background)
const int  PDM_CHANNELS = 2;
const int  PDM_FREQUENCY = 16000;
const int  PDM_GAIN = 30;                 // range -12..51
const float PDM_SCALE = 0.1f;             // sound level = RMS / 10
short      pdmBuffer[512];
volatile int64_t  pdmSum[2] = { 0, 0 };
volatile uint64_t pdmSumSq[2] = { 0, 0 };
volatile uint32_t pdmCount[2] = { 0, 0 };
bool pdmStarted = false;

void onPdmData() {                        // PDM callback
  int bytes = PDM.available();
  PDM.read(pdmBuffer, bytes);
  int n = bytes / 2;
  for (int i = 0; i < n; i++) {
    int ch = i % PDM_CHANNELS;
    int32_t v = pdmBuffer[i];
    pdmSum[ch] += v;
    pdmSumSq[ch] += (uint64_t)((int64_t)v * v);
    pdmCount[ch]++;
  }
}

bool startPdmMic() {
  PDM.onReceive(onPdmData);
  PDM.setGain(PDM_GAIN);
  pdmStarted = PDM.begin(PDM_CHANNELS, PDM_FREQUENCY);
  return pdmStarted;
}

// Sound level since the last window (louder channel is used)
bool measurePdmSound(float& soundRms) {
  int64_t s[2];
  uint64_t ss[2];
  uint32_t c[2];
  NVIC_DisableIRQ(BDMA_Channel1_IRQn);    // pause mic interrupt while copying
  for (int ch = 0; ch < 2; ch++) {
    s[ch] = pdmSum[ch]; ss[ch] = pdmSumSq[ch]; c[ch] = pdmCount[ch];
    pdmSum[ch] = 0; pdmSumSq[ch] = 0; pdmCount[ch] = 0;
  }
  NVIC_EnableIRQ(BDMA_Channel1_IRQn);
  soundRms = 0;
  if (!pdmStarted || (c[0] == 0 && c[1] == 0)) return false;   // no samples
  for (int ch = 0; ch < 2; ch++) {
    if (c[ch] == 0) continue;
    double mean = (double)s[ch] / c[ch];
    double var = (double)ss[ch] / c[ch] - mean * mean;
    float rms = var > 0 ? (float)sqrt(var) * PDM_SCALE : 0;
    if (rms > soundRms) soundRms = rms;
  }
  return soundRms >= 0.1f;                // flat signal = mic not working
}

// Sound feature (PDM microphones)
bool measureSound(float& soundRms) {
  if (!MICROPHONE_INSTALLED) { soundRms = 0; return true; }
  return measurePdmSound(soundRms);
}

// DS18B20 temperature (non-blocking; error after 3 bad readings in a row)
bool readTemperature(float& tempC) {
  static int failsInRow = 0;
  static uint32_t lastReportMs = 0;
  NVIC_DisableIRQ(BDMA_Channel1_IRQn);     // pause only the mic interrupt
  float t = tempSensor.getTempCByIndex(0);  // result started 1 s ago
  tempSensor.requestTemperatures();          // start the next one
  NVIC_EnableIRQ(BDMA_Channel1_IRQn);      // resume mic
  bool ok = !(t == DEVICE_DISCONNECTED_C || t < -40 || t > 125);
  if (ok && t == 85.0f && (isnan(lastGoodTemp) || fabsf(lastGoodTemp - 85.0f) > 10)) ok = false;  // power-on value
  if (ok) {
    lastGoodTemp = t; failsInRow = 0; tempC = t;
    return true;
  }
  if (millis() - lastReportMs > 10000) {    // print bad value (max every 10 s)
    char b[12];
    lastReportMs = millis();
    logMsg("[TEMP] bad reading %s (-127 = no answer: wiring/pull-up; 85 = conversion did not run: power)", f2s(t, 2, b));
  }
  tempC = lastGoodTemp;
  if (++failsInRow < 3 && !isnan(lastGoodTemp)) return true;   // single glitch: keep last value
  return false;
}

// Temperature rate (C/min) over the last 60 s
float updateTempRate(float tempC) {
  uint32_t now = millis();
  tempHistory[tempHistHead] = tempC;
  tempHistoryMs[tempHistHead] = now;
  tempHistHead = (tempHistHead + 1) % TEMP_HISTORY;
  if (tempHistCount < TEMP_HISTORY) tempHistCount++;
  if (tempHistCount < 30) return 0;
  const int G = 10;
  int oldest = (tempHistHead - tempHistCount + TEMP_HISTORY) % TEMP_HISTORY;
  float oldT = 0, newT = 0, oldMs = 0, newMs = 0;
  for (int i = 0; i < G; i++) {
    int o = (oldest + i) % TEMP_HISTORY;
    int n = (tempHistHead - G + i + TEMP_HISTORY) % TEMP_HISTORY;
    oldT += tempHistory[o];  oldMs += (float)(tempHistoryMs[o] - tempHistoryMs[oldest]);
    newT += tempHistory[n];  newMs += (float)(tempHistoryMs[n] - tempHistoryMs[oldest]);
  }
  float minutes = (newMs - oldMs) / G / 60000.0f;
  if (minutes <= 0) return 0;
  return (newT - oldT) / G / minutes;
}

// Smoothing over the last 3 windows (average; frequency = median)
float smoothBuf[SMOOTH_WINDOWS][NUM_FEATURES];
float smoothBand[SMOOTH_WINDOWS][NUM_BANDS];
int   smoothHead = 0, smoothCount = 0;
void smoothFeatures(Window& w) {
  // reset after an accelerometer or microphone error
  if (w.sensorFlags & (SENSOR_ACCEL_ERROR | SENSOR_MIC_ERROR)) { smoothCount = 0; smoothHead = 0; return; }
  memcpy(smoothBuf[smoothHead], w.f, sizeof(w.f));
  memcpy(smoothBand[smoothHead], w.band, sizeof(w.band));
  smoothHead = (smoothHead + 1) % SMOOTH_WINDOWS;
  if (smoothCount < SMOOTH_WINDOWS) smoothCount++;
  const int averaged[3] = { 0, 1, 4 };          // vib_rms, vib_p2p, sound
  for (int a = 0; a < 3; a++) {
    int j = averaged[a];
    float sum = 0;
    for (int i = 0; i < smoothCount; i++) sum += smoothBuf[i][j];
    w.f[j] = sum / smoothCount;
  }
  for (int b = 0; b < NUM_BANDS; b++) {
    float sum = 0;
    for (int i = 0; i < smoothCount; i++) sum += smoothBand[i][b];
    w.band[b] = sum / smoothCount;
  }
  // frequency: median (ignores a single jump)
  float f[SMOOTH_WINDOWS];
  for (int i = 0; i < smoothCount; i++) f[i] = smoothBuf[i][5];
  for (int i = 1; i < smoothCount; i++) for (int k = i; k > 0 && f[k] < f[k - 1]; k--) { float t = f[k]; f[k] = f[k - 1]; f[k - 1] = t; }
  w.f[5] = f[smoothCount / 2];
}

// One measurement window -> 6 features + band levels
Window measureWindow() {
  Window w;
  memset(&w, 0, sizeof(w));
  float vibRms = 0, vibP2p = 0, vibFreq = 0, sound = 0, temp = NAN;
  bool accelOk = USE_VIBRATION ? measureVibration(vibRms, vibP2p, vibFreq) : true;
  bool micOk   = measureSound(sound);
  bool tempOk  = true;
  if (USE_TEMPERATURE) tempOk = readTemperature(temp);
  else temp = 0;   // switched off: always 0
  if (!accelOk) w.sensorFlags |= SENSOR_ACCEL_ERROR;
  if (!micOk)   w.sensorFlags |= SENSOR_MIC_ERROR;
  if (!tempOk)  w.sensorFlags |= SENSOR_TEMP_ERROR;
  if (!storageOk) w.sensorFlags |= SENSOR_STORAGE_ERROR;
  if (!MICROPHONE_INSTALLED) w.sensorFlags |= SENSOR_MIC_NOT_FITTED;
  if (tempOk && USE_TEMPERATURE) lastTempRate = updateTempRate(temp);
  w.f[0] = vibRms;
  w.f[1] = vibP2p;
  w.f[2] = temp;
  w.f[3] = lastTempRate;
  w.f[4] = sound;
  w.f[5] = vibFreq;
  if (USE_VIBRATION && accelOk) memcpy(w.band, lastBandG, sizeof(w.band));   // otherwise 0
  w.valid = accelOk && micOk && tempOk;
  return w;
}

