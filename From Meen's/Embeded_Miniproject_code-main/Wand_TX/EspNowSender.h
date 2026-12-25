#pragma once
#include <Arduino.h>

// ต้องตรงกับโครงสร้างฝั่งรับ (DOIT) ทุกไบต์
typedef struct __attribute__((packed)) {
  uint8_t mode;
  bool confirmed;
  float ax;
  float ay;
  float az;
  uint32_t seq;
} ImuPacket;

// เริ่ม Wi-Fi + ESP-NOW + เพิ่ม peer (unicast) ตามแชนเนลที่กำหนด
bool espNowSenderBegin(const uint8_t receiverMac[6], uint8_t channel = 1);

// ส่งข้อมูล 3 ค่า (เช่น acc, velo, pos) คืน true ถ้าสั่งส่งสำเร็จ
bool espNowSend(float a, float b, float c, uint8_t mode = 1);

bool espNowSendBytes(const void *data, size_t len);

// สถิติ
uint32_t espNowGetSeq();
uint32_t espNowGetOk();
uint32_t espNowGetFail();