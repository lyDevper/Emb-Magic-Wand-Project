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


// Verify mechanical clearance before setup. The UI says 70 degrees,
// but the original firmware below commands 0 degrees.
// --- มุมที่ใช้ในโหมดตั้งค่า / ประกอบโครง (ใช้ช่วงเต็มของเซอร์โว) ---
const float SETUP_UP_ANGLE   = 0;     // ขึ้นสุด (เผื่อเลยมุมทำงานสูงสุด 80° ไปอีก 10°)
// ลงสุด: ใช้ตำแหน่ง 0% ของแต่ละช่อง (angleAt0) ไม่ลงต่ำกว่านั้น เพราะเซอร์โวจะเด้ง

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

// current[] tracks commanded angles. There is no position feedback.
void ServoController::run() {
  float current[NUM_CELLS];
  float target[NUM_CELLS];
  float stepSize[NUM_CELLS];
  const float maxStep = MAX_DEG_PER_SEC * PERIOD_MS / 1000.0f;   // องศาต่อรอบ (= 6)
  bool released = false;
  bool timedOut = false;
  uint32_t lastFrameMs = millis();
  bool pcaOk = true;                     // ติดต่อ PCA9685 ได้อยู่ไหม
  uint32_t lastPcaCheckMs = 0;
  bool setupMode = false;                // อยู่ในโหมดตั้งค่าไหม (ไม่สนใจ frame)

  // ตอนเริ่ม: ทยอยปล่อยทีละช่องไปที่ 0 % ลดกระแสกระชาก
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    current[ch]  = pctToAngle(ch, 0);
    target[ch]   = current[ch];
    stepSize[ch] = maxStep;
    writeAngle(ch, current[ch]);
    vTaskDelay(pdMS_TO_TICKS(150));
  }
  Serial.printf("[P3] servo พร้อม (core %d)\n", xPortGetCoreID());

  TickType_t lastWake = xTaskGetTickCount();
  while (true) {
    // 1) คำสั่งพิเศษ
    ServoCmd cmd;
    while (queue.receiveCommand(cmd)) {
      if (cmd.type == CMD_HOME) {
        for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = pctToAngle(ch, 0);
        computeSyncSteps(current, target, stepSize, maxStep);
        released = false;
        Serial.println("[P3] HOME");
      } else if (cmd.type == CMD_RELEASE) {
        for (int ch = 0; ch < NUM_CELLS; ch++) pwm.setPWM(ch, 0, 4096);
        released = true;
        Serial.println("[P3] RELEASE: ปล่อยเซอร์โวทุกตัว");
      } else if (cmd.type == CMD_RESUME) {
        for (int ch = 0; ch < NUM_CELLS; ch++) writeAngle(ch, current[ch]);
        released = false;
        Serial.println("[P3] RESUME");
      } else if (cmd.type == CMD_SETUP_UP || cmd.type == CMD_SETUP_DOWN) {
        for (int ch = 0; ch < NUM_CELLS; ch++) {
          if (cmd.type == CMD_SETUP_UP) {
            target[ch] = SETUP_UP_ANGLE;          // ขึ้นสุด: มุมเดียวกันทุกช่อง
          } else {
            target[ch] = pctToAngle(ch, 0);       // ลงสุด: ตำแหน่ง 0% ของช่องนั้น
          }
        }
        computeSyncSteps(current, target, stepSize, maxStep);
        if (released) {                       // ถ้าปล่อยเซอร์โวไว้ ให้กลับมาส่งพัลส์
          for (int ch = 0; ch < NUM_CELLS; ch++) writeAngle(ch, current[ch]);
          released = false;
        }
        setupMode = true;
        if (cmd.type == CMD_SETUP_UP) Serial.println("[P3] SETUP: ขึ้นสุด");
        else                          Serial.println("[P3] SETUP: ลงสุด (0%)");
      } else if (cmd.type == CMD_RUN) {
        setupMode = false;                    // frame ถัดไปจะกำหนดเป้าหมายเอง
        Serial.println("[P3] RUN: กลับสู่โหมดทำงาน");
      }
    }

    // 2) frame ใหม่ -> ตั้งเป้า + คำนวณความเร็วแบบ synchronized
    ServoFrame f;
    if (queue.receiveFrame(f)) {
      if (!setupMode) {                       // โหมดตั้งค่า: รับ frame แต่ไม่เปลี่ยนเป้าหมาย
        for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = pctToAngle(ch, f.pct[ch]);
        computeSyncSteps(current, target, stepSize, maxStep);
      }
      lastFrameMs = millis();
      if (timedOut) {
        timedOut = false;
        Serial.println("[P3] ได้ frame ใหม่ ทำงานต่อ");
      }
    }

    // 3) timeout: ไม่มี frame ใหม่ -> ค้างตำแหน่งปัจจุบัน
    if (!setupMode && !timedOut && millis() - lastFrameMs > FRAME_TIMEOUT_MS) {
      bool moving = false;
      for (int ch = 0; ch < NUM_CELLS; ch++) {
        if (fabsf(target[ch] - current[ch]) > 0.01f) moving = true;
      }
      if (moving) {
        for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = current[ch];
        timedOut = true;
        Serial.println("[P3] TIMEOUT: ไม่ได้ frame ใหม่ -> ค้างตำแหน่ง");
      }
    }

    // 4) ตรวจ PCA9685 ทุก 1 วินาที (สายหลุด / บอร์ดไม่มีไฟ)
    if (millis() - lastPcaCheckMs >= 1000) {
      lastPcaCheckMs = millis();
      Wire.beginTransmission(PCA_ADDRESS);
      bool found = (Wire.endTransmission() == 0);

      if (!found && pcaOk) {
        pcaOk = false;
        Serial.println("[P3] ติดต่อ PCA9685 ไม่ได้! เช็คสาย SDA/SCL/VCC/GND");
      }
      if (found && !pcaOk) {
        // กลับมาแล้ว: ชิปอาจถูกรีเซ็ตไป ต้องตั้งค่าใหม่ แล้วส่งตำแหน่งเดิมกลับไป
        pwm.begin();
        pwm.setOscillatorFrequency(27000000);
        pwm.setPWMFreq(PWM_FREQUENCY);
        if (!released) {
          for (int ch = 0; ch < NUM_CELLS; ch++) writeAngle(ch, current[ch]);
        }
        pcaOk = true;
        Serial.println("[P3] PCA9685 กลับมาแล้ว");
      }
    }

    // 5) trajectory (ทำเมื่อไม่ได้ปล่อยเซอร์โว และ PCA9685 ปกติ)
    if (!released && pcaOk) {
      for (int ch = 0; ch < NUM_CELLS; ch++) {
        float diff = target[ch] - current[ch];
        if (fabsf(diff) < 0.01f) continue;
        if (diff >  stepSize[ch]) diff =  stepSize[ch];
        if (diff < -stepSize[ch]) diff = -stepSize[ch];
        current[ch] = current[ch] + diff;
        writeAngle(ch, current[ch]);
      }
    }

    // 6) อัปเดตสถานะให้ LED (ปัญหาที่ร้ายแรงกว่าแสดงก่อน)
    if (!pcaOk) {
      led.setStatus(STATUS_PCA_ERROR);
    } else if (released) {
      led.setStatus(STATUS_RELEASED);
    } else if (millis() - lastFrameMs > FRAME_TIMEOUT_MS) {
      led.setStatus(STATUS_NO_DATA);
    } else {
      led.setStatus(STATUS_OK);
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
  }
}
