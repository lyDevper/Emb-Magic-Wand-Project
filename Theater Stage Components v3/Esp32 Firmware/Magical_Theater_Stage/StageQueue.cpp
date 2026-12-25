#include "StageQueue.h"

bool StageQueue::begin() {
  // queue ระหว่าง core
  if (!qFrame) qFrame = xQueueCreate(1, sizeof(MotorFrame));
  if (!qCmd) qCmd = xQueueCreate(4, sizeof(MotorCommand));
  return qFrame && qCmd;
}

// Copy the entire grid. A new frame replaces any pending frame.
bool StageQueue::sendMotorFrame(const uint8_t pct[NUM_CELLS]) {
  MotorFrame f;
  seq = seq + 1;
  f.seq  = seq;
  f.t_ms = millis();
  memcpy(f.pct, pct, NUM_CELLS);
  return xQueueOverwrite(qFrame, &f) == pdPASS;
}

// The original 10 ms wait can expire if the command queue stays full.
bool StageQueue::sendMotorCommand(MotorCommandType t) {
  MotorCommand c;
  c.type = t;
  return xQueueSend(qCmd, &c, pdMS_TO_TICKS(10)) == pdPASS;
}

bool StageQueue::receiveMotorFrame(MotorFrame& frame) {
  return xQueueReceive(qFrame, &frame, 0) == pdTRUE;
}

bool StageQueue::receiveMotorCommand(MotorCommand& cmd) {
  return xQueueReceive(qCmd, &cmd, 0) == pdTRUE;
}

