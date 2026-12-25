#pragma once

#include "Config.h"

// =====================================================================
//  ส่วนที่ใช้ร่วมกันระหว่าง Part 2 และ Part 3
// =====================================================================

struct MotorFrame {
  uint32_t seq;               // ลำดับ frame
  uint32_t t_ms;              // เวลาที่สร้าง
  uint8_t  pct[NUM_CELLS];    // ความสูงแต่ละช่อง 0-100 %  (ช่อง = แถว*4 + คอลัมน์)
};

enum MotorCommandType : uint8_t {
  CMD_HOME,                   // ทุกช่องกลับ 0 %
  CMD_RELEASE,                // หยุดพัลส์ทุกช่อง (ปล่อยแกน)
  CMD_RESUME,                 // กลับมาส่งพัลส์ต่อ
  CMD_HOLD,
  CMD_SETUP_DOWN,             // โหมดตั้งค่า: ทุกช่องไปมุม "ลงสุด" ของเซอร์โว
  CMD_RUN                     // ออกจากโหมดตั้งค่า กลับไปทำงานตาม frame
};
struct MotorCommand { MotorCommandType type; };

enum Mode { IDLE, MANUAL, PATTERN, SETUP };
enum Output { STARTING, HOLDING, MOVING, RELEASED, FAULT };
struct StageState {
  Mode mode = IDLE;
  Output output = STARTING;
  int pattern = 0;
  float progress = 0;
  uint8_t target[NUM_CELLS]{}, current[NUM_CELLS]{};
};

enum Action { HOME, STOP, RELEASE, RESUME, DOWN, RUN, PLAY, FRAME };
struct Request {
  Action action;
  uint32_t id, received;
  int pattern;
  float speed;
  int height;
  bool repeat;
  uint8_t h[NUM_CELLS];
};
struct Reply { uint32_t id; const char* error; };
