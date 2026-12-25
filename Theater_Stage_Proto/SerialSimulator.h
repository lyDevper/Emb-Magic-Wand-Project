#pragma once
#include "Config.h"
#include "src/Conductor/MotionData.h"
#include "src/HardwareDriver/ServoQueue.h"

// Core 0 owns the serial port and both partial line buffers.
class SerialSimulator {
public:
#ifdef SIM_WAND_DATA
  bool readMotion(MotionData& motion);
#endif
#ifdef SIM_SERVO_OUTPUT
  void sendPendingServoState(ServoQueue& queue);
#endif

private:
#ifdef SIM_WAND_DATA
  bool parseMotion(MotionData& motion);
  char input[128];
  size_t used = 0;
  bool discard = false;
  bool started = false;
  uint32_t lastSeq = 0;
  uint32_t lastTime = 0;
  uint32_t receivedAt = 0;
#endif
#ifdef SIM_SERVO_OUTPUT
  char output[640];
  size_t sent = 0;
  size_t length = 0;
#endif
};
