#include "StageQueue.h"

QueueHandle_t qFrame;         // Part 2 -> Part 3: ค่าล่าสุดเท่านั้น
QueueHandle_t qCmd;           // Part 2 -> Part 3: คำสั่งพิเศษ ห้ามหาย

void initStageQueues() {
  // queue ระหว่าง core
  qFrame = xQueueCreate(1, sizeof(ServoFrame));
  qCmd   = xQueueCreate(4, sizeof(ServoCmd));
}

// Copy the entire grid. A new frame replaces any pending frame.
void sendServoFrame(const uint8_t pct[NUM_CELLS]) {
  static uint32_t seq = 0;
  ServoFrame f;
  seq = seq + 1;
  f.seq  = seq;
  f.t_ms = millis();
  memcpy(f.pct, pct, NUM_CELLS);
  xQueueOverwrite(qFrame, &f);
}

// The original 10 ms wait can expire if the command queue stays full.
void sendServoCmd(ServoCmdType t) {
  ServoCmd c;
  c.type = t;
  xQueueSend(qCmd, &c, pdMS_TO_TICKS(10));
}
