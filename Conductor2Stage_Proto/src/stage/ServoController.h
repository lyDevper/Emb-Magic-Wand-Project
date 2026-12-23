#pragma once

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>
#include "Config.h"
#include "StageQueue.h"
#include "StageSerial.h"
#include "StatusLED.h"

class ServoController {
public:
  ServoController(StageQueue& queue, StatusLED& led)
      : queue(queue), led(led), pwm(PCA_ADDRESS) {}
  ServoController(const ServoController&) = delete;
  ServoController& operator=(const ServoController&) = delete;

  // Call once after LED initialization. A missing driver stops startup.
  void begin();

  // Runs the original 20 ms loop. Call only from the dedicated servo task.
  void run(StageSerial& telemetry);

private:
  StageQueue& queue;
  StatusLED& led;
  Adafruit_PWMServoDriver pwm;

  float pctToAngle(int ch, float pct);
  void writeAngle(int ch, float angle);
  void computeSyncSteps(float current[], float target[], float stepSize[], float maxStep);
};
