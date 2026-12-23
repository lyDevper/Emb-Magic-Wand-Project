#pragma once

#include <Arduino.h>
#include <atomic>

// รหัสสถานะ (เรียงจากปกติ ไปจนถึงร้ายแรงที่สุด)
const int STATUS_OK        = 0;        // ติดค้าง       : ทำงานปกติ ได้รับข้อมูลจากตัวควบคุม
const int STATUS_NO_DATA   = 1;        // กะพริบช้า     : ไม่ได้รับข้อมูลจากตัวควบคุม (เว็บ/คฑา)
const int STATUS_RELEASED  = 2;        // กะพริบ 2 ครั้ง : ปล่อยเซอร์โวอยู่
const int STATUS_PCA_ERROR = 3;        // กะพริบเร็ว    : ติดต่อ PCA9685 ไม่ได้

class StatusLED {
public:
  void begin();
  void update();
  void setStatus(int status) { stageStatus.store(status); }

private:
  std::atomic<int> stageStatus{STATUS_OK};  // servoTask เป็นคนเขียน, ledTask เป็นคนอ่าน
};
