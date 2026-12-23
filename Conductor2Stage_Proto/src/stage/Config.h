#pragma once

#include <Arduino.h>

#define NUM_CELLS 16

// ---------------- WiFi ----------------
const char AP_SSID[] = "MagicalStage";
const char AP_PASS[] = "12345678";      // อย่างน้อย 8 ตัวอักษร
const int   AP_CHANNEL = 1;            // ตอนเพิ่ม ESP-NOW คฑาต้องใช้ช่องเดียวกัน

// =====================================================================
//  LED บอกสถานะ
//  ต่อ: ขา 25 ──[ตัวต้านทาน 220-330 โอห์ม]──► LED ขายาว (+), LED ขาสั้น (-) ──► GND
// =====================================================================
const int LED_PIN        = 25;
const int LED_BRIGHTNESS = 150;        // ความสว่าง 0-255

// PCA9685 on the stage I2C bus
const int PCA_SDA_PIN = 19;
const int PCA_SCL_PIN = 23;
const uint8_t PCA_ADDRESS = 0x40;
const int PWM_FREQUENCY = 50;
