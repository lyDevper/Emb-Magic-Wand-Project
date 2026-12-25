#pragma once
#include <Arduino.h>
#include "WandPacket.h"

// เริ่ม Wi-Fi (STA) + ล็อกแชนเนล + ESP-NOW + สร้าง queue รับข้อมูล
bool espNowReceiverBegin(uint8_t channel = 1, uint8_t queueLen = 32);

// ดึงแพ็กเก็ตจาก queue แบบไม่รอ คืน true ถ้ามีข้อมูล
bool espNowReceive(WandPacket &out);

uint32_t espNowRxCount();     // แพ็กเก็ตที่รับและขนาดถูกต้อง
uint32_t espNowRxDropped();   // queue เต็ม จึงทิ้ง
uint32_t espNowRxBadLen();    // ขนาดไม่ตรง WandPacket (struct ต่างกัน)