#pragma once

#include "ServoTypes.h"
// ดึง Struct ServoFrame, ServoCmd, ServoCmdType ประกาศไว้ใน ServoTypes.h ให้ใช้ร่วมกันได้

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// One producer and one servo task share this object for the sketch lifetime.
// (ตัวเก็บ queue memory ระหว่าง core และรับส่งค่า)
class ServoQueue {
public:
  ServoQueue() = default;
  ServoQueue(const ServoQueue&) = delete;
  ServoQueue& operator=(const ServoQueue&) = delete;

  bool begin() {
    // queue ระหว่าง core
    if (!qFrame) qFrame = xQueueCreate(1, sizeof(ServoFrame));
    if (!qCmd) qCmd = xQueueCreate(4, sizeof(ServoCmd));
    #ifdef SIM_SERVO_OUTPUT
    if (!qState) qState = xQueueCreate(1, sizeof(ServoState));
    if (!qState) return false;
#endif
    return qFrame && qCmd;
  }

  void sendServoFrame(const uint8_t pct[NUM_CELLS]) {
    ServoFrame f;
    seq = seq + 1;
    f.seq  = seq;
    f.t_ms = millis();
    memcpy(f.pct, pct, NUM_CELLS);
    xQueueOverwrite(qFrame, &f);
  }

  // ถ้าคิวเต็มเกิน 10 ms คำสั่งจะหาย
  void sendServoCmd(ServoCmdType t) {
    ServoCmd c;
    c.type = t;
    xQueueSend(qCmd, &c, pdMS_TO_TICKS(10));
  }

  bool receiveFrame(ServoFrame& frame) {
    return xQueueReceive(qFrame, &frame, 0) == pdTRUE;
  }

  bool receiveCommand(ServoCmd& cmd) {
    return xQueueReceive(qCmd, &cmd, 0) == pdTRUE;
  }

#ifdef SIM_SERVO_OUTPUT
  // Keep only the newest complete snapshot when the UART falls behind.
  void sendServoState(const ServoState& state) {
    xQueueOverwrite(qState, &state);
  }

  bool receiveServoState(ServoState& state) {
    return xQueueReceive(qState, &state, 0) == pdTRUE;
  }
#endif

private:
#ifdef SIM_SERVO_OUTPUT
  QueueHandle_t qState = nullptr;
#endif
  QueueHandle_t qFrame = nullptr;         // Part 2 -> Part 3: ค่าล่าสุดเท่านั้น
  QueueHandle_t qCmd = nullptr;           // Part 2 -> Part 3: คำสั่งพิเศษ
  uint32_t seq = 0;
};
