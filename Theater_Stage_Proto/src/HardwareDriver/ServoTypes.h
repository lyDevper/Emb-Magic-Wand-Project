#pragma once

#include "../../Config.h"

// One complete post-trajectory sample. Angles are commands, not feedback.
struct ServoState {
  uint32_t t_ms;
  float target_deg[NUM_CELLS];
  float current_deg[NUM_CELLS];
  float target_pct[NUM_CELLS];
  float current_pct[NUM_CELLS];
};

// =====================================================================
//  ส่วนที่ใช้ร่วมกันระหว่าง Part 2 และ Part 3
// =====================================================================

struct ServoFrame {
  uint32_t seq;               // ลำดับ frame
  uint32_t t_ms;              // เวลาที่สร้าง
  uint8_t  pct[NUM_CELLS];    // ความสูงแต่ละช่อง 0-100 %  (ช่อง = แถว*4 + คอลัมน์)
};

enum ServoCmdType : uint8_t {
  CMD_HOME,                   // ทุกช่องกลับ 0 %
  CMD_RELEASE,                // หยุดพัลส์ทุกช่อง (ปล่อยแกน)
  CMD_RESUME,                 // กลับมาส่งพัลส์ต่อ
  CMD_SETUP_UP,               // โหมดตั้งค่า: ทุกช่องไปมุม "ขึ้นสุด" ของเซอร์โว
  CMD_SETUP_DOWN,             // โหมดตั้งค่า: ทุกช่องไปมุม "ลงสุด" ของเซอร์โว
  CMD_RUN                     // ออกจากโหมดตั้งค่า กลับไปทำงานตาม frame
};
struct ServoCmd { ServoCmdType type; };
