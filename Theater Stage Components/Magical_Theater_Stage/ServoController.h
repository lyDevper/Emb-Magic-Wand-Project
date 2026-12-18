#pragma once

#include <Arduino.h>

// Call once after LED initialization. A missing driver stops startup.
void initServoController();
void servoTask(void *arg);
