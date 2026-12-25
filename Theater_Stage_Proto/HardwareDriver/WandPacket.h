#pragma once
#include <stdint.h>

enum WandStateId : uint8_t { WS_BOOT, WS_CALIBRATING, WS_SETTLING, WS_SET_HOME, WS_RUNNING, WS_STALE, WS_ERROR };

typedef struct __attribute__((packed)) {
  uint32_t seq;
  uint32_t t_us;      // timestamp จาก Estimator
  uint8_t  state;     // WandStateId
  uint8_t  flags;     // bit0 = velocityValid, bit1 = stationary
  float    acc[3];    // linear accel, LeveledHome (m/s^2)
  float    vel[3];    // velocity, LeveledHome (m/s)
  float    quat[4];   // w,x,y,z, LeveledHome
} WandPacket;         // 50 ไบต์