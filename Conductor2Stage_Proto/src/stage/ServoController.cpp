#include "ServoController.h"
#include "Config.h"
#include "StageQueue.h"
#include "StatusLED.h"

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =====================================================================
//  PART 3: Servo control (core 1)
// =====================================================================
namespace {

// --- คาลิเบรตเซอร์โว: องศา -> พัลส์ ---
const int minUs[NUM_CELLS] = {450,450,450,450, 450,450,450,450, 450,450,450,450, 450,450,450,450};
const int maxUs[NUM_CELLS] = {2550,2550,2550,2550, 2550,2550,2550,2550, 2550,2550,2550,2550, 2550,2550,2550,2550};

// --- คาลิเบรตกลไก: % -> องศา (ช่วงที่ใช้ตอนทำงานจริง) ---
// เซอร์โวติดกลับด้าน: มุมยิ่งน้อย ช่องยิ่งสูง
const float angleAt0[NUM_CELLS]   = {157,157,157,157, 157,157,157,157,
                               157,157,157,157, 157,157,157,157};    // 0%   = ต่ำสุด = 157° (= 15% ของช่วงเดิม 170°-80°)
const float angleAt100[NUM_CELLS] = {80,80,80,80, 80,80,80,80,
                               80,80,80,80, 80,80,80,80};            // 100% = สูงสุด = 80°


const uint32_t PERIOD_MS        = 20;     // อัปเดตทุก 20 ms (50 Hz)
const float    MAX_DEG_PER_SEC  = 300;    // ความเร็วสูงสุดของช่องที่เดินทางไกลที่สุด
const uint32_t FRAME_TIMEOUT_MS = 500;    // ไม่ได้ frame ใหม่นานเกินนี้ -> ค้างตำแหน่ง
const float    MIN_STEP         = 0.05f;

}  // namespace

void ServoController::begin() {
  // PCA9685
  Wire.begin(PCA_SDA_PIN, PCA_SCL_PIN);
  Wire.beginTransmission(PCA_ADDRESS);
  if (Wire.endTransmission() != 0) {
    Serial.println("ไม่พบ PCA9685! เช็คสาย SDA/SCL/VCC/GND");
    while (true) {                       // กะพริบเร็วไปเรื่อยๆ จนกว่าจะแก้แล้วกด RESET
      ledcWrite(LED_PIN, 255);
      delay(100);
      ledcWrite(LED_PIN, 0);
      delay(100);
    }
  }
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(PWM_FREQUENCY);

  // Stagger initial zero commands before accepting browser controls.
  for (int ch = 0; ch < NUM_CELLS; ++ch) {
    writeAngle(ch, angleAt0[ch]);
    delay(150);
  }
}

float ServoController::pctToAngle(int ch, float pct) {
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return angleAt0[ch] + (angleAt100[ch] - angleAt0[ch]) * pct / 100.0f;
}

void ServoController::writeAngle(int ch, float angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  int us = minUs[ch] + (int)((maxUs[ch] - minUs[ch]) * angle / 180.0f);
  pwm.writeMicroseconds(ch, us);
}

// synchronized motion: ทุกช่องเริ่มและถึงเป้าพร้อมกัน
void ServoController::computeSyncSteps(float current[], float target[], float stepSize[], float maxStep) {
  float maxDiff = 0;
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float d = fabsf(target[ch] - current[ch]);
    if (d > maxDiff) maxDiff = d;
  }
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float d = fabsf(target[ch] - current[ch]);
    if (maxDiff > 0.01f) stepSize[ch] = maxStep * d / maxDiff;
    else                 stepSize[ch] = maxStep;
    if (stepSize[ch] < MIN_STEP) stepSize[ch] = MIN_STEP;
  }
}

// Invert each channel's calibration for the commanded grid, including reversed servos.
static uint16_t scaledHeight(int ch, float angle) {
  const float h = (angle - angleAt0[ch]) / (angleAt100[ch] - angleAt0[ch]);
  return lroundf(constrain(h, 0.0f, 1.0f) * 10000);
}

void ServoController::run(StageSerial& telemetry) {
  float current[NUM_CELLS], target[NUM_CELLS], stepSize[NUM_CELLS] = {};
  for (int ch = 0; ch < NUM_CELLS; ++ch) current[ch] = target[ch] = angleAt0[ch];
  ServoFrame frame;
  StageSample sample = {};
  bool pcaOk = true;
  bool timedOut = false;
  uint32_t lastFrame = millis(), lastProbe = millis();
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    const uint32_t now = millis();
    bool restoreOutputs = false;
    const bool wasReleased = frame.released;
    if (queue.receiveFrame(frame)) {
      lastFrame = now;
      timedOut = false;
      restoreOutputs = wasReleased != frame.released;
      for (int ch = 0; ch < NUM_CELLS; ++ch) {
        target[ch] = frame.hold ? current[ch] : pctToAngle(ch, frame.height[ch] * 100);
      }
      computeSyncSteps(current, target, stepSize, MAX_DEG_PER_SEC * PERIOD_MS / 1000.0f);
    }

    // Browser streams need a heartbeat. Static targets and paused patterns do not.
    if (frame.manualStream && now - lastFrame > FRAME_TIMEOUT_MS) {
      timedOut = true;
      for (int ch = 0; ch < NUM_CELLS; ++ch) target[ch] = current[ch];
    }

    if (now - lastProbe >= 1000) {
      lastProbe = now;
      Wire.beginTransmission(PCA_ADDRESS);
      const bool found = Wire.endTransmission() == 0;
      if (found && !pcaOk) {
        pwm.begin();
        pwm.setOscillatorFrequency(27000000);
        pwm.setPWMFreq(PWM_FREQUENCY);
        restoreOutputs = true;
      }
      pcaOk = found;
    }

    // Advance one synchronized step. Released channels retain the last command.
    for (int ch = 0; ch < NUM_CELLS; ++ch) {
      if (pcaOk && frame.released && restoreOutputs) pwm.setPWM(ch, 0, 4096);
      if (pcaOk && !frame.released) {
        const float diff = target[ch] - current[ch];
        if (fabsf(diff) >= 0.01f || restoreOutputs) {
          current[ch] += constrain(diff, -stepSize[ch], stepSize[ch]);
          writeAngle(ch, current[ch]);
        }
      }
      sample.target[ch] = scaledHeight(ch, target[ch]);
      sample.commanded[ch] = scaledHeight(ch, current[ch]);
    }

    sample.status = STATUS_OK;
    if (!pcaOk) sample.status = STATUS_PCA_ERROR;
    else if (frame.released) sample.status = STATUS_RELEASED;
    else if (timedOut) sample.status = STATUS_NO_DATA;
    led.setStatus(sample.status);
    sample.pattern = frame.pattern;
    sample.timeMs = now;
    ++sample.sequence;
    telemetry.publish(sample);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
  }
}
