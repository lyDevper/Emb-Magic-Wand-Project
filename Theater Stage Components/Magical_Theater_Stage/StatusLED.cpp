#include "StatusLED.h"
#include "Config.h"

volatile int stageStatus = STATUS_OK;  // servoTask เป็นคนเขียน, ledTask เป็นคนอ่าน

void initStatusLED() {
  // LED: ติดทันทีเมื่อเปิดเครื่อง
  ledcAttach(LED_PIN, 5000, 8);          // PWM 5000 Hz, ความละเอียด 8 บิต (0-255)
  ledcWrite(LED_PIN, LED_BRIGHTNESS);
}

void ledTask(void *arg) {
  while (true) {
    unsigned long t = millis();
    int s = stageStatus;
    bool ledOn = false;

    if (s == STATUS_OK) {
      ledOn = true;                                   // ติดค้าง
    } else if (s == STATUS_NO_DATA) {
      if ((t / 500) % 2 == 0) ledOn = true;           // ติด 0.5 วิ ดับ 0.5 วิ
    } else if (s == STATUS_RELEASED) {
      int p = t % 1500;                               // รอบละ 1.5 วินาที
      if (p < 150) ledOn = true;                      // กะพริบครั้งที่ 1
      if (p >= 300 && p < 450) ledOn = true;          // กะพริบครั้งที่ 2
    } else if (s == STATUS_PCA_ERROR) {
      if ((t / 100) % 2 == 0) ledOn = true;           // ติด 0.1 วิ ดับ 0.1 วิ
    }

    if (ledOn) {
      ledcWrite(LED_PIN, LED_BRIGHTNESS);
    } else {
      ledcWrite(LED_PIN, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
