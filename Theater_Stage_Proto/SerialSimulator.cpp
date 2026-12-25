// USB Serial, ASCII CSV, one packet per line. See README.md for host examples.
//
// Desktop  -->  W  -->  readMotion()  -->  MotionData  -->  Conductor
// Desktop  <--  S  <--  sendPendingServoState()  <--  ServoQueue  <--  Core 1

#include "SerialSimulator.h"
#include <algorithm>

#ifdef SIM_WAND_DATA
// =====================================================================
// 1. Wand input    Desktop -> ESP32
// =====================================================================
//
// W,seq,t_us,homeId,valid,qw,qx,qy,qz
// W,125,2500000,1,1,0.991445,0.130526,0,0
//
// seq       Sample counter. An increment greater than one indicates loss.
// t_us      Desktop sample time in microseconds.
// homeId    Changes when the desktop captures a new Home reference.
// valid     1 = usable orientation, 0 = orientation unavailable.
// qw..qz    Home-relative quaternion, scalar first. Identity is 1,0,0,0.

static bool readUint32(const char*& cursor, uint32_t& value);
static bool readQuaternion(const char* cursor, Eigen::Quaternionf& pose);

// Assemble one line across calls. Limit the work per poll so continuous
// input still leaves time for the Conductor and outgoing telemetry.
bool SerialSimulator::readMotion(MotionData& motion) {
  const size_t maxBytesPerCall = sizeof(rxBuffer);

  for (size_t i = 0; i < maxBytesPerCall; ++i) {
    int character = Serial.read();
    if (character < 0) break;  // UART is empty. Keep any partial line.

    // LF ends both normal and damaged lines. Strip an optional preceding CR.
    if (character == '\n') {
      if (rxLength > 0 && rxBuffer[rxLength - 1] == '\r') {
        --rxLength;
      }
      rxBuffer[rxLength] = '\0';

      bool accepted = !discardLine && parseMotion(motion);
      rxLength = 0;
      discardLine = false;

      if (accepted) return true;
      continue;
    }

    // A truncated line could look like a valid packet. Drop the entire
    // line if it contains a null byte or leaves no room for the terminator.
    if (discardLine) continue;
    if (character == '\0' || rxLength >= sizeof(rxBuffer) - 1) {
      discardLine = true;
      continue;
    }

    rxBuffer[rxLength] = static_cast<char>(character);
    ++rxLength;
  }
  return false;
}

// Decode a complete W line. Only update motion and the receiver history
// after all fields and both counters have passed their checks.
bool SerialSimulator::parseMotion(MotionData& motion) {
  // 1. Read the integer fields in wire order.
  if (strncmp(rxBuffer, "W,", 2) != 0) return false;
  const char* cursor = rxBuffer + 2;  // Skip "W,".

  uint32_t sequence, timestamp_us, homeId, orientationValid;
  if (!readUint32(cursor, sequence))         return false;
  if (!readUint32(cursor, timestamp_us))     return false;
  if (!readUint32(cursor, homeId))           return false;
  if (!readUint32(cursor, orientationValid)) return false;
  if (orientationValid > 1) return false;

  // 2. Always consume all four fields. An unavailable pose can contain
  // a zero placeholder, so only normalize when the sender marks it valid.
  Eigen::Quaternionf pose;
  if (!readQuaternion(cursor, pose)) return false;
  if (orientationValid) {
    float norm = pose.norm();
    if (!isfinite(norm) || norm < 0.0001f) return false;
    pose.normalize();
  }

  // 3. Unsigned subtraction handles rollover (UINT32_MAX -> 0 gives 1).
  // Zero means duplicate. Treat jumps of half the counter range or more
  // as backward, assuming samples arrive less than half a range apart.
  constexpr uint32_t HALF_COUNTER_RANGE = 0x80000000u;
  uint32_t sequenceDelta = sequence - lastSequence;
  uint32_t timestampDelta_us = timestamp_us - lastTimestamp_us;

  if (hasPreviousSample) {
    if (sequenceDelta == 0 || sequenceDelta >= HALF_COUNTER_RANGE) return false;
    if (timestampDelta_us == 0 || timestampDelta_us >= HALF_COUNTER_RANGE) return false;
  }

  // 4. Tell the Conductor to skip integration across missing samples.
  // Measure silence locally, independently of the desktop sample clock.
  constexpr uint32_t STALE_LINK_MS = 500;
  uint32_t receive_ms = millis();
  bool linkWasSilent = receive_ms - lastReceive_ms > STALE_LINK_MS;

  motion.timestamp_us = timestamp_us;
  motion.homeId = homeId;
  motion.orientationValid = orientationValid;
  motion.orientationHome = pose;
  motion.gapBefore = !hasPreviousSample || sequenceDelta != 1 || linkWasSilent;

  hasPreviousSample = true;
  lastSequence = sequence;
  lastTimestamp_us = timestamp_us;
  lastReceive_ms = receive_ms;
  return true;
}

// Each integer is followed by a comma. Advance the caller's cursor past it,
// e.g. reading 125 from "125,2500000,..." leaves it pointing at "2500000,...".
static bool readUint32(const char*& cursor, uint32_t& value) {
  if (*cursor < '0' || *cursor > '9') return false;

  // Parse into a wider type to detect overflow before narrowing to 32 bits.
  char* end;
  unsigned long long number = strtoull(cursor, &end, 10);
  if (*end != ',' || number > UINT32_MAX) return false;

  value = static_cast<uint32_t>(number);
  cursor = end + 1;
  return true;
}

// The quaternion occupies the final four CSV fields. Require the line to
// end immediately after qz so extra fields cannot silently shift the format.
static bool readQuaternion(const char* cursor, Eigen::Quaternionf& pose) {
  float q[4];
  for (int i = 0; i < 4; ++i) {
    char* end;
    q[i] = strtof(cursor, &end);
    if (end == cursor || !isfinite(q[i])) return false;

    if (i < 3) {
      if (*end != ',') return false;
      cursor = end + 1;
    } else if (*end != '\0') {
      return false;
    }
  }

  pose = Eigen::Quaternionf(q[0], q[1], q[2], q[3]);  // W, X, Y, Z
  return true;
}
#endif  // SIM_WAND_DATA

#ifdef SIM_SERVO_OUTPUT
// =====================================================================
// 2. Servo output    ESP32 -> Desktop
// =====================================================================
//
// S,t_ms,target_deg[16],current_deg[16],target_pct[16],current_pct[16]
//
// Each array expands to 16 CSV fields with two decimal places.
// Zero-based field indices (66 fields total)       Channel order
//   0       S                                       0  1  2  3
//   1       ESP32 snapshot time in milliseconds     4  5  6  7
//   2..17   Target angles in degrees                8  9 10 11
//  18..33   Commanded angles after speed limiting  12 13 14 15
//  34..49   Target heights in percent
//  50..65   Commanded heights in percent
//
// "Current" is the commanded trajectory. The servos provide no feedback.

// Finish the current line before taking another snapshot. Core 1 can keep
// replacing the queued snapshot while Core 0 sends this one in chunks.
void SerialSimulator::sendPendingServoState(ServoQueue& queue) {
  if (txBytesSent == txLength) {
    ServoState state;
    if (!queue.receiveServoState(state)) return;
    if (!formatServoState(state)) return;
  }

  // Limit this write to the space currently available in the UART.
  size_t availableBytes = Serial.availableForWrite();
  size_t remainingBytes = txLength - txBytesSent;
  size_t bytesToWrite = std::min(availableBytes, remainingBytes);
  if (bytesToWrite == 0) return;

  // Advance by the actual write count so a short write loses no bytes.
  const auto* nextByte = reinterpret_cast<const uint8_t*>(txBuffer + txBytesSent);
  txBytesSent += Serial.write(nextByte, bytesToWrite);
}

// Build the complete S line before making any of its bytes available to send.
bool SerialSimulator::formatServoState(const ServoState& state) {
  int headerLength = snprintf(txBuffer, sizeof(txBuffer), "S,%lu",
                              static_cast<unsigned long>(state.t_ms));
  if (headerLength < 0 || size_t(headerLength) >= sizeof(txBuffer)) return false;
  size_t writePosition = headerLength;

  // Keep this order aligned with StageSerial.decode() in the MATLAB app.
  const float* grids[] = {
    state.target_deg,
    state.current_deg,
    state.target_pct,
    state.current_pct
  };

  for (const float* grid : grids) {
    for (int channel = 0; channel < NUM_CELLS; ++channel) {
      size_t remainingSpace = sizeof(txBuffer) - writePosition;
      int bytesAdded = snprintf(txBuffer + writePosition, remainingSpace,
                                ",%.2f", grid[channel]);

      // snprintf reports the required length even when the field was cut off.
      if (bytesAdded < 0 || size_t(bytesAdded) >= remainingSpace) return false;
      writePosition += bytesAdded;
    }
  }

  // Replace the final null terminator with LF. Serial.write uses txLength.
  txBuffer[writePosition] = '\n';
  txLength = writePosition + 1;
  txBytesSent = 0;
  return true;
}
#endif  // SIM_SERVO_OUTPUT
