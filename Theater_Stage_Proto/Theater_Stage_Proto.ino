#include "Config.h"
#include "SerialSimulator.h"
#include "src/Conductor/TiltGravityConductor.h"
#include "src/HardwareDriver/ServoController.h"
#ifndef SIM_WAND_DATA
#include "src/HardwareDriver/WandReceiver.h"
#endif

ServoQueue servoQueue;
StatusLED statusLED;
ServoController servo(servoQueue, statusLED);
TiltGravityConductor conductor;
SerialSimulator simulator;

// Convert the Eigen surface explicitly in channel order.
void publishHeightMatrix() {
  const auto& height = conductor.get_heightMatrix();
  uint8_t pct[NUM_CELLS];
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      pct[row * 4 + col] = lroundf(height(row, col) * 100.0f);
    }
  }
  servoQueue.sendServoFrame(pct);
}

// Only fresh, accepted samples refresh the stage timeout.
void conductorTask(void*) {
  MotionData motion;
  while (true) {
#ifdef SIM_WAND_DATA
    bool received = simulator.readMotion(motion);
#else
    bool received = readWand(motion);
#endif
    if (received && conductor.update(motion)) publishHeightMatrix();
#ifdef SIM_SERVO_OUTPUT
    simulator.sendPendingServoState(servoQueue);
#endif
    vTaskDelay(1);
  }
}

// Core 1 owns all trajectory and PWM state.
void servoTask(void*) {
  servo.run();
}

// Refresh LED patterns independently of incoming motion.
void ledTask(void*) {
  while (true) {
    statusLED.update();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Allocate queues before starting either producer.
void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  statusLED.begin();
  if (!servoQueue.begin()) {
    Serial.println("Queue allocation failed");
    return;
  }
#ifndef SIM_WAND_DATA
  if (!beginWand()) {
    Serial.println("ESP-NOW startup failed");
    return;
  }
#endif
  servo.begin();
  if (xTaskCreatePinnedToCore(servoTask, "servo", 4096, nullptr, 3, nullptr, 1) != pdPASS ||
      xTaskCreatePinnedToCore(ledTask, "led", 2048, nullptr, 1, nullptr, 0) != pdPASS ||
      xTaskCreatePinnedToCore(conductorTask, "conductor", 8192, nullptr, 2, nullptr, 0) != pdPASS) {
    Serial.println("Task creation failed");
  }
}

// Dedicated tasks own all application work.
void loop() {
  vTaskDelete(nullptr);
}
