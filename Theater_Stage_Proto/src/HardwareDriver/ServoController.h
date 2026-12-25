#pragma once

#include <Arduino.h>
#include "../../Config.h"
#ifndef SIM_SERVO_OUTPUT
#include <Adafruit_PWMServoDriver.h>
#endif
#include "ServoQueue.h"
#include "StatusLED.h"

class ServoController {
public:
  ServoController(ServoQueue& queue, StatusLED& led)
      : queue(queue), led(led) {}
  ServoController(const ServoController&) = delete;
  ServoController& operator=(const ServoController&) = delete;

  // Call once after LED initialization. A missing driver stops startup.
  void begin();

  // Runs the original 20 ms loop. Call only from the dedicated servo task.
  void run();

private:
  ServoQueue& queue;
  StatusLED& led;
#ifndef SIM_SERVO_OUTPUT
  Adafruit_PWMServoDriver pwm{PCA_ADDRESS};
#else
  float angleToPct(int ch, float angle) const;
  void publishServoState();
#endif

  // มุมที่สั่ง (ไม่มี feedback) และระยะขยับต่อรอบ หน่วยเป็นองศา
  float current[NUM_CELLS];
  float target[NUM_CELLS];
  float stepSize[NUM_CELLS];

  // สถานะที่ใช้ข้ามรอบของ servo task
  bool released  = false;
  bool setupMode = false;
  bool timedOut  = false;  // หยุดการเคลื่อนที่เพราะขาด frame
  bool pcaOk     = true;
  uint32_t lastFrameMs    = 0;
  uint32_t lastPcaCheckMs = 0;

  // ขั้นตอนใน run()
  void initializeServos();
  void processCommands();
  void enterSetupMode(ServoCmdType type);
  void processFrame();
  void checkFrameTimeout();
  void checkPCA9685();
  void updateTrajectory();
  void updateLEDStatus();

  // คำนวณมุมและส่งพัลส์
  float pctToAngle(int ch, float pct);
  void writeAngle(int ch, float angle);
  void writeCurrentAngles();
  void computeSyncSteps();
};
