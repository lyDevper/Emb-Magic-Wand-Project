#pragma once

#include "StageTypes.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// One producer and one servo task share this object for the sketch lifetime.
class StageQueue {
public:
  StageQueue() = default;
  StageQueue(const StageQueue&) = delete;
  StageQueue& operator=(const StageQueue&) = delete;

  bool begin();
  bool sendMotorFrame(const uint8_t pct[NUM_CELLS]);
  bool sendMotorCommand(MotorCommandType t);

  // Non-blocking reads for the servo task.
  bool receiveMotorFrame(MotorFrame& frame);
  bool receiveMotorCommand(MotorCommand& cmd);

private:
  QueueHandle_t qFrame = nullptr;         // Part 2 -> Part 3: ค่าล่าสุดเท่านั้น
  QueueHandle_t qCmd = nullptr;           // Part 2 -> Part 3: คำสั่งพิเศษ ห้ามหาย
  uint32_t seq = 0;
};

