#pragma once

#include "StageTypes.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// One producer and one servo task share this object for the sketch lifetime.
// (ตัวเก็บ queue memory ระหว่าง core และรับส่งค่า)
class StageQueue {
public:
  StageQueue() = default;
  StageQueue(const StageQueue&) = delete;
  StageQueue& operator=(const StageQueue&) = delete;

  bool begin();
  bool sendFrame(const uint8_t pct[NUM_CELLS]);
  bool sendCommand(ServoCmdType t);

  // Non-blocking reads for the servo task.
  bool receiveFrame(ServoFrame& frame);
  bool receiveCommand(ServoCmd& cmd);

private:
  QueueHandle_t qFrame = nullptr;         // Part 2 -> Part 3: ค่าล่าสุดเท่านั้น
  QueueHandle_t qCmd = nullptr;           // Part 2 -> Part 3: คำสั่งพิเศษ ห้ามหาย
  uint32_t seq = 0;
};
