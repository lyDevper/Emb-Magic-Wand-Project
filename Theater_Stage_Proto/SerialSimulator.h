#pragma once

#include "Config.h"
#include "Conductor/MotionData.h"
#include "HardwareDriver/ServoQueue.h"

// USB serial bridge for the Conductor task on Core 0.
// The sketch opens Serial. This object retains partial lines between calls.
class SerialSimulator {
public:
#ifdef SIM_WAND_DATA
  // Return one decoded W sample, or false if none is ready.
  // A sample with orientationValid == false still carries timing information.
  bool readMotion(MotionData& motion);
#endif

#ifdef SIM_SERVO_OUTPUT
  // Send as much of the pending S line as the UART can accept this cycle.
  void sendPendingServoState(ServoQueue& queue);
#endif

private:
#ifdef SIM_WAND_DATA
  // Wand input ---------------------------------------------------------
  bool parseMotion(MotionData& motion);

  char rxBuffer[128];       // Includes space for the C string terminator.
  size_t rxLength = 0;
  bool discardLine = false; // Ignore damaged input through the next LF.

  // Compare each new packet with the last accepted sample.
  bool hasPreviousSample = false;
  uint32_t lastSequence = 0;
  uint32_t lastTimestamp_us = 0;  // Desktop sample clock
  uint32_t lastReceive_ms = 0;    // ESP32 local clock
#endif

#ifdef SIM_SERVO_OUTPUT
  // Servo output -------------------------------------------------------
  bool formatServoState(const ServoState& state);

  char txBuffer[640];       // One complete CSV line, including LF.
  size_t txLength = 0;
  size_t txBytesSent = 0;   // Offset of the first byte still to send.
#endif
};
