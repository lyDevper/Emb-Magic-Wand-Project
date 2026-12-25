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

const float    MIN_STEP         = 0.05f;

}  // namespace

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



bool ServoController::begin() {
  Wire.begin(PCA_SDA_PIN, PCA_SCL_PIN);
  if (!pwm.begin()) return false;
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(PWM_FREQUENCY);
  for (int i=0; i<NUM_CELLS; ++i) {
    current[i] = target[i] = pctToAngle(i, 0);
    writeAngle(i, current[i]);
    delay(150);
  }
  return true;
}

void ServoController::tick(StageState& state) {
  if (millis()-checked >= 1000) {
    checked = millis();
    Wire.beginTransmission(PCA_ADDRESS);
    if (Wire.endTransmission() != 0) {
      state.output = FAULT;
      led.setStatus(STATUS_PCA_ERROR);
      return; // Control task latches this fault until reset.
    }
  }
  MotorCommand cmd;
  MotorFrame frame;
  if (queue.receiveMotorCommand(cmd)) {
    queue.receiveMotorFrame(frame); // command supersedes pending targets
    released = cmd.type == CMD_RELEASE || (released && cmd.type != CMD_RESUME);
    for (int i=0; i<NUM_CELLS; ++i) {
      target[i] = (cmd.type == CMD_HOME || cmd.type == CMD_SETUP_DOWN)
                    ? pctToAngle(i,0) : current[i];
      if (cmd.type == CMD_RELEASE) pwm.setPWM(i,0,4096);
      if (cmd.type == CMD_RESUME) writeAngle(i,current[i]);
    }
  } else if (queue.receiveMotorFrame(frame) && !released) {
    for (int i=0; i<NUM_CELLS; ++i) target[i] = pctToAngle(i,frame.pct[i]);
  }
  computeSyncSteps(current,target,step,MAX_DEG_PER_SEC*PERIOD_MS/1000.f);
  bool moving = false;
  for (int i=0; i<NUM_CELLS; ++i) {
    float d = target[i]-current[i];
    if (!released && fabsf(d)>0.01f) {
      current[i] += constrain(d,-step[i],step[i]);
      writeAngle(i,current[i]);
      moving = true;
    }
    float scale = 100.f/(angleAt100[i]-angleAt0[i]);
    state.target[i] = lroundf((target[i]-angleAt0[i])*scale);
    state.current[i] = lroundf((current[i]-angleAt0[i])*scale);
  }
  state.output = released ? RELEASED : moving ? MOVING : HOLDING;
  led.setStatus(released ? STATUS_RELEASED : STATUS_OK);
}
