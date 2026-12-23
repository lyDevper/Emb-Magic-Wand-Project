// =====================================================================
//  Magical Theater - Stage (Part 3 + Web interface)
//  บอร์ด: WEMOS LOLIN32 Lite  |  PCA9685: SDA = 19, SCL = 23
//
//  ไลบรารีที่ต้องติดตั้ง (Library Manager):
//    1) Adafruit PWM Servo Driver Library
//    2) WebSockets  (by Markus Sattler)
//
//  วิธีใช้:
//    1) อัปโหลดโค้ด แล้วเปิด Serial Monitor ที่ 115200
//    2) ใช้มือถือ/คอม เชื่อม WiFi ชื่อ "MagicalStage" รหัส "12345678"
//    3) เปิดเบราว์เซอร์ไปที่ http://192.168.4.1
// =====================================================================

#include <Arduino.h>
#include "StageQueue.h"
#include "StatusLED.h"
#include "ServoController.h"
#include "WebController.h"

// =====================================================================
// All objects outlive their tasks. Both controllers use the same queue.
StageQueue stageQueue;
StatusLED statusLED;
ServoController servo(stageQueue, statusLED);
WebController web(stageQueue);

void servoTask(void *) {
  servo.run();
}

void webTask(void *) {
  while (true) {
    web.update();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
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
  Serial.println("Magical Theater - Stage + Web");

  // Keep startup order. The LED must be ready before the PCA9685 check.
  statusLED.begin();
  servo.begin();
  if (!stageQueue.begin()) {
    Serial.println("Stage queue allocation failed");
    return;
  }
  web.begin();

  xTaskCreatePinnedToCore(servoTask, "servo", 4096, NULL, 3, NULL, 1);  // Part 3 -> core 1
  xTaskCreatePinnedToCore(webTask,   "web",   6144, NULL, 1, NULL, 0);  // เว็บ  -> core 0
  xTaskCreatePinnedToCore(ledTask,   "led",   2048, NULL, 1, NULL, 0);  // LED  -> core 0
}

void loop() {
  vTaskDelete(NULL);    // งานทั้งหมดอยู่ใน task
}
