// Small header so the Arduino prototype preprocessor sees Bundle before it
// inserts the function prototypes at the top of the sketch.
#pragma once
#include <stdint.h>

struct Bundle {
  bool ok;
  uint8_t error;
  int32_t goal;
  int32_t present;
};
