#pragma once

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>
#include "Config.h"
#include "StageQueue.h"
#include "StatusLED.h"

class ServoController {
public:
  ServoController(StageQueue& queue, StatusLED& led)
      : queue(queue), led(led), pwm(PCA_ADDRESS) {}
  ServoController(const ServoController&) = delete;
  ServoController& operator=(const ServoController&) = delete;

  bool begin();
  void tick(StageState& state);
private:
  float current[16]{}, target[16]{}, step[16]{};
  uint32_t checked = 0;
  bool released = false;
  StageQueue& queue;
  StatusLED& led;
  Adafruit_PWMServoDriver pwm;

  float pctToAngle(int ch, float pct);
  void writeAngle(int ch, float angle);
  void computeSyncSteps(float current[], float target[], float stepSize[], float maxStep);
};

