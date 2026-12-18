#pragma once

#include "StageTypes.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// servoTask reads these queues. Producers use the send functions below.
extern QueueHandle_t qFrame;
extern QueueHandle_t qCmd;

void initStageQueues();
void sendServoFrame(const uint8_t pct[NUM_CELLS]);
void sendServoCmd(ServoCmdType t);
