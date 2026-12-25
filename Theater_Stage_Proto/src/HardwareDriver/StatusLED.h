#pragma once

#include "../../Config.h"
#include <atomic>

// รหัสสถานะ (เรียงจากปกติ ไปจนถึงร้ายแรงที่สุด)
const int STATUS_OK        = 0;        // ติดค้าง       : ทำงานปกติ ได้รับข้อมูลจากตัวควบคุม
const int STATUS_NO_DATA   = 1;        // กะพริบช้า     : ไม่ได้รับข้อมูลจากตัวควบคุม
const int STATUS_RELEASED  = 2;        // กะพริบ 2 ครั้ง : ปล่อยเซอร์โวอยู่
const int STATUS_PCA_ERROR = 3;        // กะพริบเร็ว    : ติดต่อ PCA9685 ไม่ได้

class StatusLED {
public:
  void begin() {
    // LED: ติดทันทีเมื่อเปิดเครื่อง
    ledcAttach(LED_PIN, 5000, 8);          // PWM 5000 Hz, ความละเอียด 8 บิต (0-255)
    ledcWrite(LED_PIN, LED_BRIGHTNESS);
  }

  void update() {
    unsigned long t = millis();
    int s = stageStatus.load();
    bool ledOn = false;

    if (s == STATUS_OK) {
      ledOn = true;                                   // ติดค้าง
    } else if (s == STATUS_NO_DATA) {
      if ((t / 500) % 2 == 0) ledOn = true;           // ติด 0.5 วิ ดับ 0.5 วิ
    } else if (s == STATUS_RELEASED) {
      int p = t % 1500;                               // รอบละ 1.5 วินาที
      if (p < 150) ledOn = true;                      // กะพริบครั้งที่ 1
      if (p >= 300 && p < 450) ledOn = true;          // กะพริบครั้งที่ 2
    } else if (s == STATUS_PCA_ERROR) {
      if ((t / 100) % 2 == 0) ledOn = true;           // ติด 0.1 วิ ดับ 0.1 วิ
    }

    if (ledOn) {
      ledcWrite(LED_PIN, LED_BRIGHTNESS);
    } else {
      ledcWrite(LED_PIN, 0);
    }
  }

  void setStatus(int status) { stageStatus.store(status); }

private:
  std::atomic<int> stageStatus{STATUS_OK};  // servoTask เป็นคนเขียน, ledTask เป็นคนอ่าน
};
