#include <Arduino.h>          // Arduino functions and hardware control
#include <Wire.h>             // I2C communication with ADXL345
#include <SPI.h>              // SPI bus
#include <math.h>             // Mathematical operations and GMM calculations
#include <stdio.h>            // Formatted output and file operations
#include <errno.h>            // File and storage error handling
#include <stdarg.h>           // Variable arguments for logMsg()
#include <stdlib.h>           // Standard utilities and conversions
#include <string.h>           // String and memory operations
#include "mbed.h"             // RTOS, threads, mutexes and watchdog
#include "BlockDevice.h"      // QSPI flash access
#include "MBRBlockDevice.h"   // QSPI partition access
#include "LittleFileSystem.h" // Profile and event storage in flash
#include "SDMMCBlockDevice.h" // microSD access (currently inactive)
#include "FATFileSystem.h"    // microSD file system (currently inactive)
#include <OneWire.h>          // DS18B20 communication protocol
#include <DallasTemperature.h> // DS18B20 temperature measurements
#include <MKRWAN.h>           // LoRaWAN communication
#include <PDM.h>              // Digital microphone sampling
#include "Evaluation_Types.h" // Fault evaluation data structures

// =====================================================================USER SETTINGS=====================================================================

const uint8_t DEVICE_ID = 1;  

const char LORA_JOIN_EUI[] = "YOUR_JOIN_EUI";
const char LORA_DEV_EUI[]  = "YOUR_DEV_EUI";
const char LORA_APP_KEY[] = "YOUR_APP_KEY";

uint32_t uplinkIntervalS = 90;

const uint32_t CALIBRATION_SECONDS    = 600;  

const bool MICROPHONE_INSTALLED = true;  // Enable sound measurements
const bool USE_VIBRATION = true;         // Enable vibration measurements

// Frequency-band check (also "bands on" / "bands off" over Serial)
const bool     USE_BAND_CHECK         = true;

const bool     USE_TEMPERATURE        = true;
const float    TEMP_ABSOLUTE_LIMIT_C  = 80.0f;  

const bool     LEARN_AT_EVERY_START   = false;

const bool     PRINT_EVERY_SECOND     = true;    
const uint32_t OK_MESSAGE_EVERY_S     = 1;      
const uint32_t WATCHDOG_TIMEOUT_MS    = 10000;  

const bool     USE_SD_CARD            = true;
const int      SD_WRITE_EVERY_S       = 10;     

// =====================================================================PINS=====================================================================

const int PIN_DS18B20    = D1;    // DS18B20 data
const int PIN_ADXL_INT1  = D0;    // ADXL345 INT1 (not used: sensor is polled)

// =====================================================================CONSTANTS=====================================================================

const char* FIRMWARE_VERSION = "2.0.0";

enum Mode : uint8_t   { MODE_BOOT = 0, MODE_IDLE = 1, MODE_LEARNING = 2, MODE_MONITORING = 3 };
enum Health : uint8_t { HEALTH_NORMAL = 0, HEALTH_WARNING = 1, HEALTH_CRITICAL = 2 };
const char* MODE_NAMES[]   = { "BOOT", "IDLE", "LEARNING", "MONITORING" };
const char* HEALTH_NAMES[] = { "NORMAL", "WARNING", "CRITICAL" };

// Alert flags (cause of alarm)
const uint8_t ALERT_VIBRATION   = 0x01;
const uint8_t ALERT_TEMPERATURE = 0x02;
const uint8_t ALERT_SOUND       = 0x04;
const uint8_t ALERT_PERSISTENT  = 0x08;
const uint8_t ALERT_TEMP_LIMIT  = 0x10;
const uint8_t ALERT_CAL_WARNING = 0x20;
const uint8_t ALERT_CAL_FAILED  = 0x40;
const uint8_t ALERT_LINK_LOST   = 0x80;   

// Sensor flags (hardware errors)
const uint8_t SENSOR_ACCEL_ERROR   = 0x01;
const uint8_t SENSOR_TEMP_ERROR    = 0x02;
const uint8_t SENSOR_MIC_ERROR     = 0x04;
const uint8_t SENSOR_STORAGE_ERROR = 0x08;
const uint8_t SENSOR_MIC_NOT_FITTED = 0x10;

// 6 features used for training and monitoring
const int NUM_FEATURES = 6;
const char* FEATURE_NAMES[NUM_FEATURES] = { "vib_rms_g", "vib_p2p_g", "temp_c", "temp_rate_c_min", "sound_rms", "vib_freq_hz" };

// Minimum spread per feature: fixed value (ABS) or % of normal (REL), whichever is bigger
const float STD_FLOOR_ABS[NUM_FEATURES] = { 0.003f, 0.006f, 3.0f, 0.15f, 2.0f, 1000.0f };
const float STD_FLOOR_REL[NUM_FEATURES] = { 0.06f,  0.12f,  0.0f, 0.0f,  0.12f, 0.005f };
const float TEMP_BLAME_MIN_C     = 2.0f;   // temperature blamed only if >= 2 C from normal
const float TEMP_RATE_BLAME_MIN  = 0.5f;   // or changing faster than 0.5 C/min
const float SOUND_NEEDS_VIB_Z    = 3.0f;   // sound only counts when vibration z >= 3 (ignores room noise)

// Sampling settings 
const uint32_t WINDOW_MS       = 1000;   //  motor is checked once every second
const int      ACCEL_SAMPLES   = 560;    // the vibration sensor is read 560 times per check
const uint32_t ACCEL_PERIOD_US = 1250;   // time between vibration readings 
const int      SMOOTH_WINDOWS  = 3;      // vibration and sound are averaged over the last 3 seconds
const int      FFT_N           = 512;    // number of readings used to find the vibration frequencies
const float    FFT_MIN_HZ      = 5.0f;   // vibration slower than 5 Hz is ignored

// Frequency-band check: 10 vibration ranges, each checked separately
const int   NUM_BANDS = 10;
const float BAND_EDGES_HZ[NUM_BANDS + 1] = { 5.0f, 10.0f, 20.0f, 28.0f, 40.0f, 56.0f, 80.0f, 113.0f, 160.0f, 320.0f, 400.0f };
const float BAND_SD_FLOOR      = 0.10f;    // each band's normal wobble is at least +-10 %
const float BAND_PERCENTILE    = 0.99f;    // limit: 99 % of normal training windows stay below it
const float BAND_MIN_LIMIT     = 3.0f;     // limit is at least 3x the normal wobble
const float BAND_LEVEL_FLOOR_G = 0.0005f;  // minimum band level (avoids log of 0) 


// Machine-learning model (GMM) and alarm thresholds
const int   MAX_CLUSTERS          = 4;      // chosen by BIC
const int   KMEANS_MAX_ITER       = 30;     // K-Means gives the GMM its starting point
const int   GMM_MAX_ITER          = 60;     
const float GMM_MIN_VAR           = 0.12f;   

const float GMM_MIN_VAR_F[NUM_FEATURES] = { GMM_MIN_VAR, GMM_MIN_VAR, 1.0f, 1.0f, GMM_MIN_VAR, GMM_MIN_VAR };
const float MIN_CLUSTER_FRACTION  = 0.05f;  // each cluster needs >= 5 % of the points
const float OUTLIER_Z             = 4.0f;   // training windows with any |z| > 4 are dropped
const float THRESHOLD_PERCENTILE  = 0.95f;
const float THRESHOLD_MARGIN      = 0.85f;   
const float MIN_THRESHOLD         = 1.2f;
const float CRITICAL_SCORE        = 1.4f;   
const int   MAX_CAL_WINDOWS       = 660;    
const float MIN_VALID_FRACTION    = 0.80f;  
const float MOTOR_OFF_VIB_G       = 0.010f; // training warning: motor looks stopped
const float TEMP_UNSTABLE_C_MIN   = 0.50f;  // training warning: motor still warming up

// Persistence 
const int PERSIST_WINDOWS  = 3;    // health changes only if 2 of the last 3 windows agree
const int PERSIST_REQUIRED = 2;
const int ESCALATE_WINDOWS = 3;    // WARNING for 3 s in a row -> CRITICAL
const int RECOVERY_WINDOWS = 3;    // 3 calm windows in a row before health goes down


const int      NUM_PROFILES  = 6;
// Profile stamp: "GM" + PIPELINE_VERSION + sensors used (a different stamp is rejected)
const uint8_t  PIPELINE_VERSION = 6;
const uint32_t PROFILE_MAGIC = 0x474D0000 | ((uint32_t)PIPELINE_VERSION << 8) |
                               (USE_VIBRATION ? 4 : 0) | (USE_TEMPERATURE ? 2 : 0) | (MICROPHONE_INSTALLED ? 1 : 0);
const long     EVENT_LOG_MAX_BYTES = 256 * 1024;


const uint8_t UPLINK_FPORT     = 1;
const uint8_t DOWNLINK_FPORT   = 10;
const int     LINK_LOST_AFTER  = 4;   // 4 failed uplinks in a row -> link lost, rejoin

// Training result 
enum CalResult { CAL_OK = 0, CAL_FAIL_TOO_FEW_VALID = 1, CAL_FAIL_UNSTABLE = 2 };
const char* CAL_RESULT_NAMES[] = { "OK", "FAILED: too many invalid sensor readings", "FAILED: data unstable / too many outliers" };

// Commands 
enum Command : uint8_t { CMD_NONE = 0, CMD_CALIBRATE = 1, CMD_LOAD_PROFILE = 2, CMD_STOP = 3,
                         CMD_SET_INTERVAL = 4, CMD_REBOOT = 5, CMD_SELECT_PROFILES = 6, CMD_DELETE_PROFILE = 7, CMD_CANCEL_TRAIN = 8 };



// =====================================================================DATA STRUCTURES AND GLOBALS=====================================================================

// One 1-second measurement
struct Window {
  float   f[NUM_FEATURES];   // features (see FEATURE_NAMES)
  float   band[NUM_BANDS];   // vibration RMS (g) per band
  uint8_t sensorFlags;       // SENSOR_* bits
  bool    valid;             // true if every sensor read correctly
};

// Forward declarations
void evaluationBeginWindow();
void evaluationRecordWindow(const Window& w);
bool evaluationHandleSerialCommand(const char* line);
void latencyBeginWindow();
void latencyRecordWindow(const Window& w);
bool latencyHandleSerialCommand(const char* line);
bool deleteStoredProfile(uint8_t id);

// Everything learned about one motor (saved to flash)
struct MotorProfile {
  uint32_t magic;
  uint8_t  profileId;
  uint8_t  numClusters;
  uint16_t windowsUsed;
  float    featureMean[NUM_FEATURES];
  float    featureStd[NUM_FEATURES];
  float    centroids[MAX_CLUSTERS][NUM_FEATURES];   // cluster centres (normalised)
  float    variances[MAX_CLUSTERS][NUM_FEATURES];   // cluster variances
  float    logConst[MAX_CLUSTERS];                  // log(weight) - 0.5 * sum(log(2*pi*variance))
  float    nllOffset;                               // lowest -log p (distance 0)
  float    threshold;                               // distance that gives score 1.0
  uint8_t  calibrationAlerts;                       // ALERT_CAL_WARNING if training had a warning
  uint8_t  reserved[3];
  float    bandMean[NUM_BANDS];                     // median ln(band level)
  float    bandSd[NUM_BANDS];                       // spread of ln(band level)
  float    bandLimit;                               // spreads that give band score 1.0
  uint32_t checksum;
};


bool readProfile(uint8_t id, MotorProfile& p);
uint8_t profileInventoryMask();
void requestCommandEx(uint8_t cmd, uint16_t arg, uint16_t seq);


// Status shared between the main loop and the LoRa thread
struct SharedStatus {
  uint8_t  mode, profileId, health, worstHealth, alerts, alertsAccum, sensorFlags, progress, clusters, selectedMask;
  uint16_t remainingS, eventCount;
  float    vibRms, vibP2p, tempC, tempRate, sound, score, maxScore;
  uint8_t storedMask, ackCmd, ackArg, ackStatus;
  uint16_t ackSeq;

};

void logEvent(const char* type, const char* text, const Window& w);   // in Storage.ino

// Sensors
OneWire           oneWire(PIN_DS18B20);
DallasTemperature tempSensor(&oneWire);
uint8_t adxlAddress  = 0x1D;     // ADXL345 I2C address (SDO high)
bool    accelPresent = false;
float   lastGoodTemp = NAN;
float   lastTempRate = 0;

// Temperature history for the temperature-rate feature (one value per second)
const int TEMP_HISTORY = 61;
float     tempHistory[TEMP_HISTORY];
uint32_t  tempHistoryMs[TEMP_HISTORY];
int       tempHistHead = 0, tempHistCount = 0;

// Mode and training
Mode     mode = MODE_BOOT;
uint8_t  calProfileId = 1;
uint32_t calStartMs = 0;
int      calCount = 0, calInvalid = 0;
uint8_t  calibrationFlags = 0;          // ALERT_CAL_WARNING / ALERT_CAL_FAILED
static float   calData[MAX_CAL_WINDOWS][NUM_FEATURES];    // raw training features
static float   calBands[MAX_CAL_WINDOWS][NUM_BANDS];      // training band levels
static float   normData[MAX_CAL_WINDOWS][NUM_FEATURES];   // normalised copy for K-Means
static int16_t clusterOf[MAX_CAL_WINDOWS];
static float   distBuf[MAX_CAL_WINDOWS];

// Monitoring
MotorProfile activeProfile;
// Selected profiles
MotorProfile selectedProfiles[NUM_PROFILES];
uint8_t selectedProfileMask = 0;         // bit 0 = profile 1 ... bit 5 = profile 6

uint8_t storedProfileMask = 0;

uint8_t lastAckCmd = 0;
uint8_t lastAckArg = 0;
uint8_t lastAckStatus = 0;
uint16_t lastAckSeq = 0;

bool remoteTrainingActive = false;

uint8_t restoreMaskAfterBootLearning = 0;
bool     profileLoaded = false;
float    currentScore = 0;
Health   health = HEALTH_NORMAL;
uint8_t  activeAlerts = 0;
uint8_t  levelHistory[PERSIST_WINDOWS];
int      levelCount = 0, levelHead = 0;
int      abnormalStreak = 0;
int      calmStreak = 0;
uint16_t eventCount = 0;
uint8_t  lastSensorFlags = 0;

// Diagnostics (set in monitorStep, printed on the DATA line)
float    diagZ[NUM_FEATURES];
int      diagCluster = -1;
uint8_t  diagLevel = 0;
float    diagDistance = 0;
uint32_t diagMaxGapUs = 0;     // largest accelerometer sample gap in the last window
uint16_t diagLateSamples = 0;  // samples taken more than 2 periods late
uint32_t diagLoopMs = 0;       // duration of the previous loop()
bool     bandCheckEnabled = USE_BAND_CHECK;   // runtime switch ("bands on" / "bands off")
float    lastBandG[NUM_BANDS];  // band levels of the last full FFT
float    diagGmmScore = 0;      // GMM score alone
float    diagBandScore = 0;     // band score alone (0 when off)
int      diagBandWorst = -1;    // most deviating band (0..9)

// Storage (QSPI flash, partition 4, LittleFS)
mbed::BlockDevice*      qspiRoot = mbed::BlockDevice::get_default_instance();
mbed::MBRBlockDevice    userPartition(qspiRoot, 4);
mbed::LittleFileSystem  userFs("user");
bool storageOk = false;

// microSD card (optional data log, currently inactive)
SDMMCBlockDevice        sdBlock;
mbed::FATFileSystem     sdFs("sd");
bool sdOk = false;                               // card found and writable
char sdDataPath[32] = "";                        // e.g. /sd/motor_log_003.csv
char sdBuffer[SD_WRITE_EVERY_S * 160];           // lines waiting to be written
int  sdBufferLen = 0, sdBufferedLines = 0;

// Threads and shared data
rtos::Mutex  dataMutex;        // protects 'shared' and the pending command
rtos::Mutex  printMutex;       // keeps serial lines from mixing
rtos::Thread loraThread(osPriorityNormal, 16 * 1024);
SharedStatus shared;
volatile uint8_t  pendingCommand = CMD_NONE;
volatile uint16_t pendingArg = 0;

volatile uint16_t pendingSeq = 0;

volatile bool     urgentUplink = false;

// Vision Shield LoRa modem (Murata, on Serial1)
LoRaModem modem(Serial1);
enum LoraState : uint8_t { LORA_OFF, LORA_NO_KEYS, LORA_RADIO_ERROR, LORA_JOINING, LORA_JOINED };
volatile uint8_t loraState = LORA_OFF;
volatile bool    linkLost = false;
volatile bool    linkEventPending = false;   // link event waiting to be logged
uint16_t packetSeq = 0;

// =====================================================================HELPERS=====================================================================

// Thread-safe Serial print (use f2s() for floats)
void logMsg(const char* fmt, ...) {
  if (!Serial) return;   // no USB connected
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  printMutex.lock();
  Serial.println(buf);
  printMutex.unlock();
}

// Float to text, e.g. f2s(3.14159, 2, buf) -> "3.14"
const char* f2s(float value, int decimals, char* buf) {
  if (isnan(value)) { strcpy(buf, "nan"); return buf; }
  long scale = 1;
  for (int i = 0; i < decimals; i++) scale *= 10;
  long scaled = lroundf(value * scale);
  const char* sign = (scaled < 0) ? "-" : "";
  scaled = labs(scaled);
  if (decimals == 0) { sprintf(buf, "%s%ld", sign, scaled); return buf; }
  char frac[8];
  long rest = scaled % scale;
  for (int i = decimals - 1; i >= 0; i--) { frac[i] = '0' + (rest % 10); rest /= 10; }
  frac[decimals] = 0;
  sprintf(buf, "%s%ld.%s", sign, scaled / scale, frac);
  return buf;
}

// CRC-8 checksum
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

uint32_t checksum32(const uint8_t* data, size_t len) {   // profile checksum
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < len; i++) { h ^= data[i]; h *= 16777619UL; }
  return h;
}

void put16(uint8_t* buf, int i, uint16_t v) { buf[i] = v >> 8; buf[i + 1] = v & 0xFF; }
void put32(uint8_t* buf, int i, uint32_t v) { put16(buf, i, v >> 16); put16(buf, i + 2, v & 0xFFFF); }
uint16_t clampU16(float v) { if (isnan(v) || v < 0) return 0; if (v > 65535) return 65535; return (uint16_t)lroundf(v); }
int16_t  clampI16(float v) { if (isnan(v)) return INT16_MIN; if (v < -32767) return -32767; if (v > 32767) return 32767; return (int16_t)lroundf(v); }


// =====================================================================SETUP AND LOOP=====================================================================

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) { }   // wait up to 3 s for the Serial Monitor
  pinMode(LEDR, OUTPUT); pinMode(LEDG, OUTPUT); pinMode(LEDB, OUTPUT);
  setLed(true, true, true);
  memset(&shared, 0, sizeof(shared));
  shared.tempC = NAN;

  logMsg("=== Motor Monitor v%s, device %u ===", FIRMWARE_VERSION, DEVICE_ID);
  bool watchdogRestart = (mbed::ResetReason::get() == RESET_REASON_WATCHDOG);
  if (watchdogRestart) logMsg("[WATCHDOG] the program had stopped responding -> board was restarted automatically");
  mode = MODE_BOOT;

  // Sensor self-check
  Wire.begin();
  Wire.setClock(400000);
  pinMode(PIN_ADXL_INT1, INPUT);
  if (USE_VIBRATION) {
    bool accelOk = initAccelerometer();
    logMsg("[CHECK] ADXL345 accelerometer : %s (I2C 0x%02X)", accelOk ? "OK" : "NOT FOUND", adxlAddress);
  } else {
    logMsg("[CHECK] ADXL345 accelerometer : switched off (USE_VIBRATION = false)");
  }
  if (USE_TEMPERATURE) {
    tempSensor.begin();
    tempSensor.setResolution(11);                // 0.125 C steps, 375 ms conversion
    tempSensor.setWaitForConversion(false);
    tempSensor.requestTemperatures();
    logMsg("[CHECK] DS18B20 temperature    : %s", tempSensor.getDeviceCount() > 0 ? "OK" : "NOT FOUND");
  } else {
    logMsg("[CHECK] DS18B20 temperature    : switched off (USE_TEMPERATURE = false)");
  }
  if (MICROPHONE_INSTALLED) {
    bool started = startPdmMic();
    delay(300);                                   // let samples arrive
    float s;
    bool micOk = started && measureSound(s);
    char b[12];
    if (!started) logMsg("[CHECK] PDM microphone (PE2/PB2): FAULT - PDM.begin() failed");
    else logMsg("[CHECK] PDM microphone (PE2/PB2): %s (level %s)", micOk ? "OK" : "FAULT / NO DATA", f2s(s, 1, b));
  } else {
    logMsg("[CHECK] Microphone             : not installed (sound feature disabled)");
  }

  // Storage and saved profiles
  storageOk = initStorage();

storedProfileMask = profileInventoryMask();

  logMsg("[CHECK] Flash storage          : %s", storageOk ? "OK" : "ERROR (profiles cannot be saved)");
  logMsg("[CHECK] Frequency-band check   : %s (type 'bands on' / 'bands off' to change)", bandCheckEnabled ? "ON" : "OFF");
  if (Serial) Serial.println("[DEBUG] Before SD init");
  sdOk = false;
  //sdOk = initSdCard();
  if (Serial) Serial.println("[DEBUG] After SD init");
  if (!USE_SD_CARD) logMsg("[CHECK] microSD card           : switched off (USE_SD_CARD = false)");
  else if (sdOk)    logMsg("[CHECK] microSD card           : OK, logging to %s", sdDataPath + 3);
  else              logMsg("[CHECK] microSD card           : no card / not FAT32 (monitoring works without it)");

  logEvent("BOOT", watchdogRestart ? "device restarted by watchdog (program had hung)" : "device started", emptyWindow());

  // LoRaWAN runs in its own thread
  loraThread.start(loraTask);

  // Load saved profiles, otherwise stay IDLE
  mode = MODE_IDLE;
  uint8_t lastId = readActiveProfileId();
  uint8_t savedMask = readSelectedProfileMask();
  bool reuse = (watchdogRestart || !LEARN_AT_EVERY_START);
  if (!(reuse && ((savedMask && selectProfiles(savedMask)) ||
                  (lastId != 0 && loadProfile(lastId))))) {
    if (LEARN_AT_EVERY_START) {
      // automatic training (disabled)
      restoreMaskAfterBootLearning = savedMask;
      logMsg("[INIT] Learning the motor for %lu minutes - keep it running NORMALLY, do not touch it.",
             (unsigned long)(CALIBRATION_SECONDS / 60));
      startCalibration(1);
    } else {
      // no valid profile: stay IDLE
      mode = MODE_IDLE;
      profileLoaded = false;
      restoreMaskAfterBootLearning = 0;
      logMsg("[INIT] No valid saved profile; IDLE (automatic training disabled).");
      logMsg("[INIT] To train: Serial 'learn' for Profile 1, or dashboard LoRa calibration command for Profiles 1-6.");
    }
  }
  mbed::Watchdog::get_instance().start(WATCHDOG_TIMEOUT_MS);   // restart the board if the loop hangs
}

void loop() {
  static uint32_t windowNumber = 0;
  uint32_t windowStart = millis();
  mbed::Watchdog::get_instance().kick();   // must happen at least every 10 s

  evaluationBeginWindow();             // test tools
  latencyBeginWindow();
  Window w = measureWindow();          // ~0.7 s of sampling
  smoothFeatures(w);
  windowNumber++;

  checkLearnCommand();                 // Serial commands
  executePendingCommand();             // dashboard commands (LoRa downlink)

  if (mode == MODE_LEARNING) learningStep(w);
  else if (mode == MODE_MONITORING && profileLoaded) {
    monitorSelectedProfiles(w);
    evaluationRecordWindow(w);         // test tools
    latencyRecordWindow(w);
  }

  checkSensorChanges(w);
  if (linkEventPending) {
    linkEventPending = false;
    eventCount++;
    logEvent("LORA", linkLost ? "link lost (no answer from network) - monitoring continues locally"
                              : "link restored", w);
  }
  publishStatus(w);
  sdLogData(w);                        // microSD log (inactive)
  if (PRINT_EVERY_SECOND) printDataLine(w);
  printShortReport(w);                 // [OK] / [WARNING] / [CRITICAL] line
  updateLed(w, windowNumber);

  uint32_t used = millis() - windowStart;    // keep one window per second
  diagLoopMs = used;
  if (used < WINDOW_MS) delay(WINDOW_MS - used);
}

