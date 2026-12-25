// WEMOS LOLIN32 Lite. Serial Monitor at 115200. No motor or GPIO writes.
#include <Arduino.h>

constexpr int inputCore = 0;   // Try 1 to share a core with controlTask.
constexpr int controlCore = 1;
constexpr int inputMs = 5;   // Try 5 to see skipped frame numbers.

struct Frame {
  unsigned long number;
  int height;
  int senderCore;
};

QueueHandle_t frames;

void inputTask(void *) {
  Frame f{0, 0, xPortGetCoreID()};
  for (;;) {
    ++f.number;
    f.height = (f.height == 0) ? 100 : 0;
    xQueueOverwrite(frames, &f);  // Copy into the single latest-frame slot.
    vTaskDelay(pdMS_TO_TICKS(inputMs));
  }
}

void controlTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  Frame latest{};
  int current = 0;
  unsigned ticks = 0;
  for (;;) {
    Frame incoming;
    if (xQueueReceive(frames, &incoming, 0) == pdTRUE) {
      latest = incoming;
    }
    // Simulate one cell, moving at most five percentage points per tick.
    current += constrain(latest.height - current, -5, 5);
    if (++ticks % 5 == 0 && latest.number != 0) {
      Serial.printf("%lu ms | CPU %d -> CPU %d | frame %lu | target %d | current %d\n",
                    millis(), latest.senderCore, xPortGetCoreID(),
                    latest.number, latest.height, current);
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);
  frames = xQueueCreate(1, sizeof(Frame));
  if (!frames ||
      xTaskCreatePinnedToCore(inputTask, "input", 4096, nullptr, 1, nullptr, inputCore) != pdPASS ||
      xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 3, nullptr, controlCore) != pdPASS) {
    Serial.println("Queue or task creation failed. Reset after checking configuration.");
  }
}

void loop() {
  vTaskDelete(nullptr);  // End only Arduino's loop task.
}
