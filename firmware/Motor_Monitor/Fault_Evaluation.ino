// =====================================================================CONFUSION-MATRIX TEST=====================================================================
// Commands: testnormal, testfault, teststop, cm, cmstatus, cmreset, cmhelp

// Windows skipped after a label change
const uint8_t EVAL_SETTLING_WINDOWS = 5;

enum EvalTruth : uint8_t { EVAL_PAUSED = 0, EVAL_ACTUAL_NORMAL = 1, EVAL_ACTUAL_FAULT = 2 };
#include "Evaluation_Types.h"  // EvalMatrix

static EvalMatrix evalGmm   = {0, 0, 0, 0};
static EvalMatrix evalFinal = {0, 0, 0, 0};
static EvalTruth evalTruth = EVAL_PAUSED;
static uint32_t evalEpoch = 1;          // changes with every new label
static uint32_t evalStampAtStart = 0;   // label at window start
static uint8_t evalMaskAtStart = 0;
static bool evalMonitoringAtStart = false;
static uint8_t evalSettlingRemaining = 0;
static uint8_t evalDatasetMask = 0;     // stops mixing results of different profiles
static uint32_t evalSkippedSettling = 0;
static uint32_t evalSkippedSensor = 0;
static uint32_t evalSkippedScore = 0;

static const char* evalTruthName() {
  if (evalTruth == EVAL_ACTUAL_NORMAL) return "ACTUAL NORMAL";
  if (evalTruth == EVAL_ACTUAL_FAULT) return "ACTUAL FAULT";
  return "PAUSED (not collecting)";
}

// Before each window: note the current label
void evaluationBeginWindow() {
  evalStampAtStart = evalEpoch;
  evalMaskAtStart = selectedProfileMask;
  evalMonitoringAtStart = (mode == MODE_MONITORING && profileLoaded);
}

static void evalCount(EvalMatrix& m, bool actualFault, bool predictedFault) {
  if (actualFault) {
    if (predictedFault) m.tp++;
    else m.fn++;
  } else {
    if (predictedFault) m.fp++;
    else m.tn++;
  }
}

// After each monitored window: count the result
void evaluationRecordWindow(const Window& w) {
  if (evalTruth == EVAL_PAUSED) return;
  if (evalStampAtStart != evalEpoch) return;        // label changed mid-window
  if (!evalMonitoringAtStart || mode != MODE_MONITORING || !profileLoaded) return;
  if (evalMaskAtStart != selectedProfileMask) return; // selection changed mid-window

  if (evalDatasetMask != 0 && evalDatasetMask != selectedProfileMask) {
    evalTruth = EVAL_PAUSED;
    evalSettlingRemaining = 0;
    ++evalEpoch;
    logMsg("[EVAL] PAUSED: selected profiles changed. Type cm to view old results; cmreset to start a new test.");
    return;
  }

  if (evalSettlingRemaining > 0) {
    --evalSettlingRemaining;
    ++evalSkippedSettling;
    return;
  }

  // skip invalid windows and invalid scores
  if (!w.valid) { ++evalSkippedSensor; return; }
  if (!isfinite(currentScore)) { ++evalSkippedScore; return; }

  if (evalDatasetMask == 0) evalDatasetMask = selectedProfileMask;
  const bool actualFault = (evalTruth == EVAL_ACTUAL_FAULT);
  const bool gmmSaysFault = (currentScore >= 1.0f);    // raw GMM decision
  const bool finalSaysFault = (health != HEALTH_NORMAL);

  evalCount(evalGmm, actualFault, gmmSaysFault);
  evalCount(evalFinal, actualFault, finalSaysFault);
}

static void evalPercent(uint64_t numerator, uint64_t denominator, char out[20]) {
  if (denominator == 0) {
    strcpy(out, "N/A");
    return;
  }
  f2s((float)(100.0 * (double)numerator / (double)denominator), 2, out);
  strcat(out, "%");
}

static uint64_t evalTotal(const EvalMatrix& m) {
  return (uint64_t)m.tp + m.tn + m.fp + m.fn;
}

static void evalPrintMatrix(const char* title, const EvalMatrix& m) {
  const uint64_t n = evalTotal(m);
  const uint64_t actualNormal = (uint64_t)m.tn + m.fp;
  const uint64_t actualFault  = (uint64_t)m.tp + m.fn;
  const uint64_t predictedFault = (uint64_t)m.tp + m.fp;
  char rate[20];

  logMsg("");
  logMsg("[CM] %s", title);
  logMsg("[CM]                       PREDICTED NORMAL   PREDICTED ANOMALY");
  logMsg("[CM] ACTUAL NORMAL          %10lu          %10lu", (unsigned long)m.tn, (unsigned long)m.fp);
  logMsg("[CM] ACTUAL FAULT           %10lu          %10lu", (unsigned long)m.fn, (unsigned long)m.tp);
  logMsg("[CM] TP (correct fault alarms):    %lu", (unsigned long)m.tp);
  logMsg("[CM] TN (correct normal results): %lu", (unsigned long)m.tn);
  logMsg("[CM] FP (false alarms):          %lu", (unsigned long)m.fp);
  logMsg("[CM] FN (missed faults):         %lu", (unsigned long)m.fn);
  logMsg("[CM] Total labeled windows:      %llu", (unsigned long long)n);
  logMsg("[CM] Actual normal / fault:      %lu / %lu", (unsigned long)actualNormal, (unsigned long)actualFault);

  evalPercent((uint64_t)m.tp + m.tn, n, rate);
  logMsg("[CM] Accuracy   = (TP+TN) / total = (%lu+%lu) / %llu = %s",
         (unsigned long)m.tp, (unsigned long)m.tn, (unsigned long long)n, rate);
  evalPercent(m.tp, predictedFault, rate);
  logMsg("[CM] Precision  = TP / (TP+FP) = %lu / (%lu+%lu) = %s",
         (unsigned long)m.tp, (unsigned long)m.tp, (unsigned long)m.fp, rate);
  evalPercent(m.tp, actualFault, rate);
  logMsg("[CM] Recall     = TP / (TP+FN) = %lu / (%lu+%lu) = %s",
         (unsigned long)m.tp, (unsigned long)m.tp, (unsigned long)m.fn, rate);
  evalPercent(2ULL * m.tp, 2ULL * m.tp + m.fp + m.fn, rate);
  logMsg("[CM] F1-score   = 2TP / (2TP+FP+FN) = 2*%lu / (2*%lu+%lu+%lu) = %s",
         (unsigned long)m.tp, (unsigned long)m.tp, (unsigned long)m.fp, (unsigned long)m.fn, rate);
  evalPercent(m.tn, actualNormal, rate);
  logMsg("[CM] Specificity= TN / (TN+FP) = %lu / (%lu+%lu) = %s",
         (unsigned long)m.tn, (unsigned long)m.tn, (unsigned long)m.fp, rate);
  evalPercent(m.fp, actualNormal, rate);
  logMsg("[CM] False alarm rate = FP / (FP+TN) = %lu / (%lu+%lu) = %s",
         (unsigned long)m.fp, (unsigned long)m.fp, (unsigned long)m.tn, rate);
  evalPercent(m.fn, actualFault, rate);
  logMsg("[CM] Miss rate  = FN / (FN+TP) = %lu / (%lu+%lu) = %s",
         (unsigned long)m.fn, (unsigned long)m.fn, (unsigned long)m.tp, rate);
  if (n == 0) logMsg("[CM] No labeled windows recorded yet.");
}

static void evalPrintStatus() {
  logMsg("[EVAL] Ground truth: %s | monitoring=%s | selected mask=0x%02X | evaluated mask=0x%02X",
         evalTruthName(), (mode == MODE_MONITORING && profileLoaded) ? "YES" : "NO",
         (unsigned)selectedProfileMask, (unsigned)evalDatasetMask);
  logMsg("[EVAL] Accepted windows: %llu (actual normal %lu, actual fault %lu)",
         (unsigned long long)evalTotal(evalFinal),
         (unsigned long)(evalFinal.tn + evalFinal.fp),
         (unsigned long)(evalFinal.tp + evalFinal.fn));
  logMsg("[EVAL] Skipped: settling %lu, failed sensors %lu, nonfinite score %lu | settling remaining %u",
         (unsigned long)evalSkippedSettling, (unsigned long)evalSkippedSensor,
         (unsigned long)evalSkippedScore, (unsigned)evalSettlingRemaining);
}

static void evalPrintReport() {
  logMsg("================ CONFUSION MATRIX EVALUATION ================");
  evalPrintStatus();
  evalPrintMatrix("GMM RAW SCORE (score >= 1.0 means ANOMALY)", evalGmm);
  evalPrintMatrix("FINAL MONITOR STATUS (WARNING/CRITICAL means ANOMALY)", evalFinal);
  logMsg("");
  logMsg("[CM] Figures count 1-second monitoring WINDOWS, not independent motor tests.");
  logMsg("[CM] Final status includes existing persistence/recovery/temperature safety checks.");
  logMsg("[CM] Real fault/normal labels must be entered manually during known test periods.");
  logMsg("====================== END REPORT ===========================");
}

// Serial commands
bool evaluationHandleSerialCommand(const char* line) {
  if (!strcmp(line, "testnormal") || !strcmp(line, "testfault")) {
    if (mode != MODE_MONITORING || !profileLoaded || selectedProfileMask == 0) {
      logMsg("[EVAL] Finish training / load a profile and enter MONITORING before labeling.");
      return true;
    }
    if (evalDatasetMask != 0 && evalDatasetMask != selectedProfileMask) {
      logMsg("[EVAL] Different profile selection! Use cm to read old results, then cmreset to begin a new test.");
      return true;
    }
    evalTruth = !strcmp(line, "testnormal") ? EVAL_ACTUAL_NORMAL : EVAL_ACTUAL_FAULT;
    evalSettlingRemaining = EVAL_SETTLING_WINDOWS;
    ++evalEpoch;
    logMsg("[EVAL] Actual condition: %s. Counting starts NEXT window after %u settling windows.",
           evalTruthName(), (unsigned)EVAL_SETTLING_WINDOWS);
    return true;
  }
  if (!strcmp(line, "teststop") || !strcmp(line, "testpause")) {
    evalTruth = EVAL_PAUSED;
    evalSettlingRemaining = 0;
    ++evalEpoch;
    logMsg("[EVAL] PAUSED. Counts kept. Type cm for report or testnormal/testfault to resume.");
    return true;
  }
  if (!strcmp(line, "cmreset")) {
    evalGmm = {0, 0, 0, 0};
    evalFinal = {0, 0, 0, 0};
    evalSkippedSettling = 0;
    evalSkippedSensor = 0;
    evalSkippedScore = 0;
    evalDatasetMask = 0;
    evalTruth = EVAL_PAUSED;
    evalSettlingRemaining = 0;
    ++evalEpoch;
    logMsg("[EVAL] All evaluation counters cleared. Evaluator is PAUSED; trained profiles are untouched.");
    return true;
  }
  if (!strcmp(line, "cm")) { evalPrintReport(); return true; }
  if (!strcmp(line, "cmstatus")) { evalPrintStatus(); return true; }
  if (!strcmp(line, "cmhelp")) {
    logMsg("[EVAL] TEST COMMANDS (Serial Monitor, 115200 baud, newline enabled):");
    logMsg("[EVAL]   testnormal - actual motor condition is NORMAL; start counting after settling");
    logMsg("[EVAL]   testfault  - actual motor condition is FAULT; start counting after settling");
    logMsg("[EVAL]   teststop   - pause counting without clearing previous results");
    logMsg("[EVAL]   cm         - detailed confusion matrices + percentages");
    logMsg("[EVAL]   cmstatus   - current label, profile mask, sample counts");
    logMsg("[EVAL]   cmreset    - clear evaluation results only (does NOT erase GMM profiles)");
    logMsg("[EVAL]   cmhelp     - show these commands");
    return true;
  }
  return false;
}
