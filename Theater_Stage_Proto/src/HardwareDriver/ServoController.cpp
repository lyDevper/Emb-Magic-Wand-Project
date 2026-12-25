#include "ServoController.h"
#include "../../Config.h"
#include "ServoQueue.h"
#include "StatusLED.h"

#ifndef SIM_SERVO_OUTPUT
#include <Wire.h>
#endif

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

const float MAX_STEP = MAX_DEG_PER_SEC * PERIOD_MS / 1000.0f;  // องศาต่อรอบ (= 6)
}  // namespace

void ServoController::begin() {
#ifndef SIM_SERVO_OUTPUT
  // PCA9685
  Wire.begin(PCA_SDA_PIN, PCA_SCL_PIN);
  Wire.beginTransmission(PCA_ADDRESS);
  if (Wire.endTransmission() != 0) {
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
#endif
}

float ServoController::pctToAngle(int ch, float pct) {
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return angleAt0[ch] + (angleAt100[ch] - angleAt0[ch]) * pct / 100.0f;
}

void ServoController::writeAngle(int ch, float angle) {
#ifndef SIM_SERVO_OUTPUT
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  int us = minUs[ch] + (int)((maxUs[ch] - minUs[ch]) * angle / 180.0f);
  pwm.writeMicroseconds(ch, us);
#endif
}

// synchronized motion: ทุกช่องเริ่มและถึงเป้าพร้อมกัน
void ServoController::computeSyncSteps() {
  float maxDiff = 0;
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float d = fabsf(target[ch] - current[ch]);
    if (d > maxDiff) maxDiff = d;
  }
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float d = fabsf(target[ch] - current[ch]);
    if (maxDiff > 0.01f) stepSize[ch] = MAX_STEP * d / maxDiff;
    else                 stepSize[ch] = MAX_STEP;
    if (stepSize[ch] < MIN_STEP) stepSize[ch] = MIN_STEP;
  }
}


// =====================================================================
//  Servo task: ทำงานตามลำดับเดิมทุก 20 ms
// =====================================================================
void ServoController::run() {
  initializeServos();

  TickType_t lastWake = xTaskGetTickCount();
  while (true) {
    // 1) ประมวลผลคำสั่งพิเศษก่อนรับ frame
    processCommands();
    // 2) รับ frame ล่าสุดและกำหนดเป้าหมายตามโหมด
    processFrame();
    // 3) ค้างตำแหน่งหากไม่ได้รับ frame ตามเวลาที่กำหนด
    checkFrameTimeout();

    // 4) ตรวจการเชื่อมต่อ PCA9685
    checkPCA9685();

    // 5) ขยับเซอร์โวเข้าหาเป้าหมาย
    if (!released && pcaOk) {
      updateTrajectory();
    }

    // 6) แสดงสถานะหลังจบรอบ
    updateLEDStatus();
#ifdef SIM_SERVO_OUTPUT
    publishServoState();
#endif

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
  }
}

// ตอนเริ่ม: ทยอยสั่งทีละช่องไปที่ 0 % ลดกระแสกระชาก
void ServoController::initializeServos() {
  lastFrameMs = millis();
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    current[ch]  = pctToAngle(ch, 0);
    target[ch]   = current[ch];
    stepSize[ch] = MAX_STEP;
    writeAngle(ch, current[ch]);
#ifndef SIM_SERVO_OUTPUT
    vTaskDelay(pdMS_TO_TICKS(150));
#endif
  }
}

// =====================================================================
//  คำสั่งและข้อมูลจาก Part 2
// =====================================================================

// 1) อ่านคำสั่งตามลำดับจนหมดคิว
void ServoController::processCommands() {
  ServoCmd cmd;
  while (queue.receiveCommand(cmd)) {
    switch (cmd.type) {
      case CMD_HOME:
        for (int ch = 0; ch < NUM_CELLS; ch++) {
          target[ch] = pctToAngle(ch, 0);
        }
        computeSyncSteps();
        released = false;
        break;

      case CMD_RELEASE:
#ifndef SIM_SERVO_OUTPUT
        for (int ch = 0; ch < NUM_CELLS; ch++) {
          pwm.setPWM(ch, 0, 4096);  // ปิดพัลส์
        }
#endif
        released = true;
        break;

      case CMD_RESUME:
        writeCurrentAngles();
        released = false;
        break;

      case CMD_SETUP_UP:
      case CMD_SETUP_DOWN:
        enterSetupMode(cmd.type);
        break;

      case CMD_RUN:
        setupMode = false;                    // frame ถัดไปจะกำหนดเป้าหมายเอง
        break;
    }
  }
}

// ใช้มุมตั้งค่าจนกว่าจะได้รับ CMD_RUN
void ServoController::enterSetupMode(ServoCmdType type) {
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    if (type == CMD_SETUP_UP) {
      target[ch] = SETUP_UP_ANGLE;          // ขึ้นสุด: มุมเดียวกันทุกช่อง
    } else {
      target[ch] = pctToAngle(ch, 0);       // ลงสุด: ตำแหน่ง 0% ของช่องนั้น
    }
  }
  computeSyncSteps();

  if (released) {                       // ถ้าปล่อยเซอร์โวไว้ ให้กลับมาส่งพัลส์
    writeCurrentAngles();
    released = false;
  }
  setupMode = true;


}

// 2) รับ frame ล่าสุดและปรับความเร็วให้แต่ละช่องถึงเป้าพร้อมกัน
void ServoController::processFrame() {
  ServoFrame f;
  if (queue.receiveFrame(f)) {
    if (!setupMode) {                       // โหมดตั้งค่า: รับ frame แต่ไม่เปลี่ยนเป้าหมาย
      for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = pctToAngle(ch, f.pct[ch]);
      computeSyncSteps();
    }
    lastFrameMs = millis();
    if (timedOut) {
      timedOut = false;
    }
  }
}

// 3) ถ้าขาด frame ระหว่างเคลื่อนที่ ให้ค้างที่มุมล่าสุดที่สั่ง
void ServoController::checkFrameTimeout() {
  if (!setupMode && !timedOut && millis() - lastFrameMs > FRAME_TIMEOUT_MS) {
    bool moving = false;
    for (int ch = 0; ch < NUM_CELLS; ch++) {
      if (fabsf(target[ch] - current[ch]) > 0.01f) moving = true;
    }
    if (moving) {
      for (int ch = 0; ch < NUM_CELLS; ch++) target[ch] = current[ch];
      timedOut = true;
    }
  }
}

// =====================================================================
//  ตรวจบอร์ด ขับเซอร์โว และแสดงสถานะ
// =====================================================================

// 4) ตรวจ PCA9685 ทุก 1 วินาที และตั้งค่าใหม่เมื่อเชื่อมต่อได้อีกครั้ง
void ServoController::checkPCA9685() {
#ifndef SIM_SERVO_OUTPUT
  if (millis() - lastPcaCheckMs >= 1000) {
    lastPcaCheckMs = millis();
    Wire.beginTransmission(PCA_ADDRESS);
    bool found = (Wire.endTransmission() == 0);

    if (!found && pcaOk) {
      pcaOk = false;
    }
    if (found && !pcaOk) {
      // กลับมาแล้ว: ชิปอาจถูกรีเซ็ตไป ต้องตั้งค่าใหม่ แล้วส่งตำแหน่งเดิมกลับไป
      pwm.begin();
      pwm.setOscillatorFrequency(27000000);
      pwm.setPWMFreq(PWM_FREQUENCY);
      if (!released) {
        writeCurrentAngles();
      }
      pcaOk = true;
    }
  }
#endif
}

// ส่งมุมเดิมทุกช่องเมื่อกลับมาจ่ายพัลส์หรือต่อบอร์ดใหม่
void ServoController::writeCurrentAngles() {
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    writeAngle(ch, current[ch]);
  }
}

// 5) ขยับเข้าหาเป้าหมายไม่เกิน stepSize ของแต่ละช่องต่อรอบ
void ServoController::updateTrajectory() {
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    float diff = target[ch] - current[ch];
    if (fabsf(diff) < 0.01f) continue;
    if (diff >  stepSize[ch]) diff =  stepSize[ch];
    if (diff < -stepSize[ch]) diff = -stepSize[ch];
    current[ch] = current[ch] + diff;
    writeAngle(ch, current[ch]);
  }
}

// 6) แสดงปัญหาที่ร้ายแรงก่อน แม้หยุดนิ่งก็ยังตรวจเวลา frame ล่าสุด
void ServoController::updateLEDStatus() {
  if (!pcaOk) {
    led.setStatus(STATUS_PCA_ERROR);
  } else if (released) {
    led.setStatus(STATUS_RELEASED);
  } else if (millis() - lastFrameMs > FRAME_TIMEOUT_MS) {
    led.setStatus(STATUS_NO_DATA);
  } else {
    led.setStatus(STATUS_OK);
  }
}

#ifdef SIM_SERVO_OUTPUT
// Invert each channel's calibration, including positions outside normal travel.
float ServoController::angleToPct(int ch, float angle) const {
  return 100.0f * (angle - angleAt0[ch]) / (angleAt100[ch] - angleAt0[ch]);
}

// Send a coherent snapshot even when all channels are stationary.
void ServoController::publishServoState() {
  ServoState state;
  state.t_ms = millis();
  for (int ch = 0; ch < NUM_CELLS; ch++) {
    state.target_deg[ch] = target[ch];
    state.current_deg[ch] = current[ch];
    state.target_pct[ch] = angleToPct(ch, target[ch]);
    state.current_pct[ch] = angleToPct(ch, current[ch]);
  }
  queue.sendServoState(state);
}
#endif
