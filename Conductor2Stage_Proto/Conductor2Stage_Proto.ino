#include "src/stage/ServoController.h"
#include "src/web/WebController.h"

StageQueue stageQueue;
StageSerial telemetry;
StatusLED statusLED;
ServoController servo(stageQueue, statusLED);
WebController web(stageQueue);

void servoTask(void*) { servo.run(telemetry); }
void serialTask(void*) { telemetry.run(); }

void controlTask(void*) {
  web.begin();
  for (;;) {
    web.update();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void setup() {
  Serial.begin(230400);
  statusLED.begin();
  if (!stageQueue.begin() || !telemetry.begin()) {
    Serial.println("# Queue allocation failed");
    return;
  }
  servo.begin();
  if (xTaskCreatePinnedToCore(serialTask, "serial", 4096, nullptr, 2, nullptr, 0) != pdPASS ||
      xTaskCreatePinnedToCore(servoTask, "servo", 4096, nullptr, 3, nullptr, 1) != pdPASS ||
      xTaskCreatePinnedToCore(controlTask, "control", 12288, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("# Task allocation failed");
  }
}

// The Arduino loop task handles only the low-priority status indicator.
void loop() {
  statusLED.update();
  delay(20);
}
