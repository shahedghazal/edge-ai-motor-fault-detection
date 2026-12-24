#ifndef MOTOR_MONITOR_EVALUATION_TYPES_H
#define MOTOR_MONITOR_EVALUATION_TYPES_H

#include <stdint.h>

// Confusion-matrix counters
struct EvalMatrix {
  uint32_t tn, fp, fn, tp;
};

#endif
