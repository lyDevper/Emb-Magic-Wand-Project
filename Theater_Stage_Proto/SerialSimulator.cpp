#include "SerialSimulator.h"

#ifdef SIM_WAND_DATA
// Parse unsigned decimal integers without accepting negative or wrapped values.
static bool readNumber(char*& cursor, uint32_t& value) {
  if (*cursor < '0' || *cursor > '9') return false;
  char* end;
  unsigned long long number = strtoull(cursor, &end, 10);
  if (*end != ',' || number > UINT32_MAX) return false;
  value = number;
  cursor = end + 1;
  return true;
}

// Decode W,seq,t_us,homeId,valid,w,x,y,z into the Conductor's native input.
bool SerialSimulator::parseMotion(MotionData& motion) {
  if (strncmp(input, "W,", 2) != 0) return false;
  char* cursor = input + 2;
  uint32_t seq, time, home, valid;
  if (!readNumber(cursor, seq) || !readNumber(cursor, time) ||
      !readNumber(cursor, home) || !readNumber(cursor, valid) || valid > 1) return false;

  float q[4];
  for (int i = 0; i < 4; ++i) {
    char* end;
    q[i] = strtof(cursor, &end);
    if (end == cursor || !isfinite(q[i])) return false;
    if (*end != (i == 3 ? '\0' : ',')) return false;
    cursor = end + 1;
  }
  Eigen::Quaternionf pose(q[0], q[1], q[2], q[3]);
  if (valid) {
    float norm = pose.norm();
    if (!isfinite(norm) || norm < 0.0001f) return false;
    pose.normalize();
  }

  // Unsigned differences allow normal counter rollover.
  uint32_t now = millis();
  uint32_t step = seq - lastSeq;
  uint32_t elapsed = time - lastTime;
  if (started && (!step || step >= 0x80000000u ||
                  !elapsed || elapsed >= 0x80000000u)) return false;

  motion.timestamp_us = time;
  motion.homeId = home;
  motion.orientationValid = valid;
  motion.orientationHome = pose;
  motion.gapBefore = !started || step != 1 || now - receivedAt > 500;
  started = true;
  lastSeq = seq;
  lastTime = time;
  receivedAt = now;
  return true;
}

// Consume at most one buffer per call. Recover at LF after a damaged line.
bool SerialSimulator::readMotion(MotionData& motion) {
  for (size_t i = 0; i < sizeof(input); ++i) {
    int c = Serial.read();
    if (c < 0) break;
    if (c == '\n') {
      if (used && input[used - 1] == '\r') --used;
      input[used] = '\0';
      bool accepted = !discard && parseMotion(motion);
      used = 0;
      discard = false;
      if (accepted) return true;
    } else if (used == sizeof(input) - 1 || c == 0) {
      discard = true;
    } else {
      input[used++] = c;
    }
  }
  return false;
}
#endif

#ifdef SIM_SERVO_OUTPUT
// Finish the current line before starting a newer snapshot. Never wait for UART space.
void SerialSimulator::sendPendingServoState(ServoQueue& queue) {
  if (sent == length) {
    ServoState state;
    if (!queue.receiveServoState(state)) return;
    size_t n = snprintf(output, sizeof(output), "S,%lu", (unsigned long)state.t_ms);
    for (const float* grid : {state.target_deg, state.current_deg,
                              state.target_pct, state.current_pct}) {
      for (int ch = 0; ch < NUM_CELLS; ++ch) {
        int count = snprintf(output + n, sizeof(output) - n, ",%.2f", grid[ch]);
        if (count < 0 || size_t(count) >= sizeof(output) - n) return;
        n += count;
      }
    }
    output[n++] = '\n';
    length = n;
    sent = 0;
  }
  size_t room = Serial.availableForWrite();
  size_t count = std::min(room, length - sent);
  if (count) sent += Serial.write((const uint8_t*)output + sent, count);
}
#endif
