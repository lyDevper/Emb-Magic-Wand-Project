#include "StageSerial.h"

bool StageSerial::begin() {
  samples = xQueueCreate(16, sizeof(StageSample));
  return samples != nullptr;
}

// Never stall servo movement if the serial task falls behind.
void StageSerial::publish(StageSample& sample) {
  sample.dropped = dropped;
  if (xQueueSend(samples, &sample, 0) != pdTRUE) ++dropped;
}

// One write per record keeps diagnostics out of the middle of a grid.
void StageSerial::run() {
  StageSample sample;
  char line[256];
  for (;;) {
    xQueueReceive(samples, &sample, portMAX_DELAY);
    int used = snprintf(line, sizeof(line), "S,%lu,%lu,%lu,%d,%d",
                        (unsigned long)sample.sequence, (unsigned long)sample.timeMs,
                        (unsigned long)sample.dropped, sample.status, sample.pattern);
    for (const auto value : sample.target)
      used += snprintf(line + used, sizeof(line) - used, ",%u", unsigned(value));
    for (const auto value : sample.commanded)
      used += snprintf(line + used, sizeof(line) - used, ",%u", unsigned(value));
    line[used++] = '\n';
    Serial.write((uint8_t*)line, used);
  }
}
