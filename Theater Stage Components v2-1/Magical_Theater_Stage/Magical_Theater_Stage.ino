// =====================================================================
//  Magical Theater - Stage (Part 3)
//  บอร์ด: WEMOS LOLIN32 Lite  |  PCA9685: SDA = 19, SCL = 23
//
//  ไลบรารีที่ต้องติดตั้ง (Library Manager):
//    1) Adafruit PWM Servo Driver Library
// =====================================================================

#include <Arduino.h>
#include "ServoQueue.h"
#include "StatusLED.h"
#include "ServoController.h"

// =====================================================================
ServoQueue servoQueue;
StatusLED statusLED;
ServoController servo(servoQueue, statusLED);

void servoTask(void *) {
  servo.run();
}

void ledTask(void *) {
  while (true) {
    statusLED.update();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Magical Theater - Stage");

  // Keep startup order. The LED must be ready before the PCA9685 check.
  statusLED.begin();
  servo.begin();
  if (!servoQueue.begin()) {
    Serial.println("Stage queue allocation failed");
    return;
  }

  xTaskCreatePinnedToCore(servoTask, "servo", 4096, NULL, 3, NULL, 1);  // Part 3 -> core 1
  xTaskCreatePinnedToCore(ledTask,   "led",   2048, NULL, 1, NULL, 0);  // LED  -> core 0
}

void loop() {
  vTaskDelete(NULL);    // งานทั้งหมดอยู่ใน task
}
