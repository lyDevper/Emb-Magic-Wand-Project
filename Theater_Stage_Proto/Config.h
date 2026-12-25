#pragma once

#include <Arduino.h>

// Comment out each flag to use the corresponding hardware.
#define SIM_WAND_DATA
#define SIM_SERVO_OUTPUT

constexpr uint32_t SERIAL_BAUD_RATE = 460800;
constexpr uint8_t WAND_CHANNEL = 1;

#define NUM_CELLS 16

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
