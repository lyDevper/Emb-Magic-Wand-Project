#pragma once
#include "Config.h"

// Both grids describe the same completed servo cycle. Units are 0.01 percent.
struct StageSample {
  uint32_t sequence;
  uint32_t timeMs;
  uint32_t dropped;
  int status;
  bool pattern;
  uint16_t target[NUM_CELLS];
  uint16_t commanded[NUM_CELLS];
};

class StageSerial {
public:
  bool begin();
  void publish(StageSample& sample);
  void run();

private:
  QueueHandle_t samples = nullptr;
  uint32_t dropped = 0;
};
