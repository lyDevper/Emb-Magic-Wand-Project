#include "ServoController.h"
#include "StageEngine.h"
#include "SerialController.h"

StageQueue motors;
StatusLED led;
ServoController servo(motors,led);
StageEngine engine(motors);
SerialController linkUSB;

void controlTask(void*) {
  StageState state;
  state.output = servo.begin() ? HOLDING : FAULT;
  TickType_t wake=xTaskGetTickCount();
  for (;;) {
    Request r;
    uint32_t now=millis();
    if (xQueueReceive(linkUSB.requests,&r,0)) {
      Reply reply{r.id,engine.apply(r,state,now)};
      if (r.action!=FRAME || reply.error) xQueueSend(linkUSB.replies,&reply,0);
    }
    if (state.output!=FAULT) {
      engine.update(state,now);
      servo.tick(state);
    } else led.setStatus(STATUS_PCA_ERROR);
    xQueueOverwrite(linkUSB.snapshot,&state);
    vTaskDelayUntil(&wake,pdMS_TO_TICKS(20));
  }
}

void usbTask(void*) {
  for (;;) {
    linkUSB.update();
    delay(2);
  }
}

void setup() {
  led.begin();
  Serial.begin(115200);
  if (!motors.begin() || !linkUSB.begin() ||
      xTaskCreatePinnedToCore(controlTask,"control",6144,nullptr,3,nullptr,1)!=pdPASS ||
      xTaskCreatePinnedToCore(usbTask,"usb",6144,nullptr,1,nullptr,0)!=pdPASS)
    led.setStatus(STATUS_PCA_ERROR);
}

void loop() {
  led.update();
  delay(20);
}

