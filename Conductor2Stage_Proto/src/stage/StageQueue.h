#pragma once
#include "Config.h"

// One control task publishes the entire desired state atomically.
// A new grid cannot accidentally undo a release or restore a previous source.
struct ServoFrame {
  float height[NUM_CELLS] = {};  // Normalized, row-major
  bool pattern = false;
  bool released = false;
  bool hold = true;
  bool manualStream = false;
};

class StageQueue {
public:
  bool begin() {
    frames = xQueueCreate(1, sizeof(ServoFrame));
    return frames != nullptr;
  }

  void sendFrame(const ServoFrame& frame) {
    xQueueOverwrite(frames, &frame);
  }

  bool receiveFrame(ServoFrame& frame) {
    return xQueueReceive(frames, &frame, 0) == pdTRUE;
  }

private:
  QueueHandle_t frames = nullptr;
};
