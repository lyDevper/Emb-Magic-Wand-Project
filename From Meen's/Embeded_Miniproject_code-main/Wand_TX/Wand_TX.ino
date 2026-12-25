// #include <Arduino.h>
// #include "IMUDriver.h"
// #include "Estimator.h"
// #include "WandStateMachine.h"

// uint8_t receiverMac[] = {0xD4, 0xD4, 0xDA, 0x14, 0x35, 0xA0};

// IMUDriver imu;
// Estimator estimator(imu);
// WandStateMachine wand(imu, estimator, receiverMac);

// void setup() {
//   Serial.begin(115200);
//   delay(500);
//   Serial.println("Commands: h=rehome  c=calibrate all+save  g=accel/gyro only  v=verbose");
//   wand.begin();
// }

// void loop() {
//   wand.tick();

//   while (Serial.available()) {
//     char c = Serial.read();
//     if (c == 'h') wand.requestRehome();
//     else if (c == 'c') wand.requestCalibration(true);
//     else if (c == 'g') wand.requestCalibration(false);
//     else if (c == 'v') wand.toggleVerbose();
//   }
// }


#include <Arduino.h>
#include "IMUDriver.h"
#include "Estimator.h"
#include "EspNowSender.h"
#include "WandStateMachine.h"

uint8_t receiverMac[] = {0xD4, 0xD4, 0xDA, 0x14, 0x35, 0xA0};

IMUDriver imu;
Estimator estimator(imu);
WandStateMachine wand(imu, estimator, receiverMac);

// =====================================================================
//  DEBUG (Serial Monitor 115200)
//  d = เปิด/ปิด debug   h = rehome   c = คาลิเบรตครบ+บันทึก
//  g = accel/gyro อย่างเดียว   v = เปิด/ปิด log ของ state machine
// =====================================================================
bool     dbgOn        = true;
const uint32_t DBG_MS = 1000;           // พิมพ์ทุกกี่ ms

uint32_t dbgLast      = 0;
uint32_t lastImuTs    = 0;
uint32_t imuUpdates   = 0;              // จำนวนครั้งที่ IMU ให้ข้อมูลใหม่ในรอบนี้
uint32_t lastOk       = 0;
uint32_t lastFail     = 0;

static const char *stateName(uint8_t s) {
  static const char *n[] = {"BOOT", "CALIBRATING", "SETTLING", "SET_HOME", "RUNNING", "STALE", "ERROR"};
  return (s < 7) ? n[s] : "?";
}

// เรียกทุกรอบ loop: ตรวจว่า IMU มีข้อมูลใหม่ไหมจาก timestamp ที่เปลี่ยน
void debugSample() {
  uint32_t ts = imu.get_timestamp_us();
  if (ts != lastImuTs) {
    lastImuTs = ts;
    imuUpdates = imuUpdates + 1;
  }
}

void debugPrint() {
  uint32_t now = millis();
  float sec = (now - dbgLast) / 1000.0f;
  dbgLast = now;
  if (sec <= 0) return;

  uint32_t ok = espNowGetOk();
  uint32_t fail = espNowGetFail();
  float imuHz  = imuUpdates / sec;
  float okHz   = (ok - lastOk) / sec;
  float failHz = (fail - lastFail) / sec;
  imuUpdates = 0;
  lastOk = ok;
  lastFail = fail;

  uint8_t st = (uint8_t)wand.state();
  bool pktHasData = estimator.hasLeveledHome() && estimator.hasValidVelocity();

  Serial.printf("\n===== [DBG] t=%.1fs state=%s =====\n", now / 1000.0f, stateName(st));

  // 1) ค่าที่ IMU อ่านได้จริง (ล่าสุด)
  IMUDriver::SensorData d = imu.get_sensorData();
  Serial.printf("[1 IMU ] %.0f Hz | acc(g): %.3f %.3f %.3f | gyro(dps): %.1f %.1f %.1f\n",
                imuHz,
                d.acceleration_g.x(), d.acceleration_g.y(), d.acceleration_g.z(),
                d.angularRate_degPerSec.x(), d.angularRate_degPerSec.y(), d.angularRate_degPerSec.z());
  Serial.printf("         lin(g): %.3f %.3f %.3f | rpy(deg): %.1f %.1f %.1f | temp: %.1f C | linValid=%d\n",
                d.linearAcceleration_g.x(), d.linearAcceleration_g.y(), d.linearAcceleration_g.z(),
                d.rollPitchYaw_deg.x(), d.rollPitchYaw_deg.y(), d.rollPitchYaw_deg.z(),
                d.temperature_C, d.linearAccelerationValid);

  // 2) สถานะ Estimator
  Serial.printf("[2 EST ] orient=%d vel=%d home=%d leveledHome=%d still=%d zupt=%d dt=%.4f\n",
                estimator.hasValidOrientation(), estimator.hasValidVelocity(),
                estimator.hasHome(), estimator.hasLeveledHome(),
                estimator.isStationary(), estimator.isZUPTApplied(),
                estimator.get_deltaTime());

  // 3) ค่าที่จะถูกใส่ในแพ็กเก็ต (ชุดเดียวกับที่ sendPacket ใช้)
  if (pktHasData) {
    Eigen::Vector3f a = estimator.get_linearAccelerationLeveledHome();
    Eigen::Vector3f v = estimator.get_velocityLeveledHome();
    Eigen::Quaternionf q = estimator.get_orientationLeveledHome();
    Serial.printf("[3 PKT ] acc: %.2f %.2f %.2f | vel: %.2f %.2f %.2f | quat: %.3f %.3f %.3f %.3f\n",
                  a.x(), a.y(), a.z(), v.x(), v.y(), v.z(), q.w(), q.x(), q.y(), q.z());
  } else {
    Serial.println("[3 PKT ] ไม่มีข้อมูล -> แพ็กเก็ตเป็น heartbeat (acc/vel/quat = 0)");
  }

  // 4) การส่งจริง: OK = DOIT ตอบ ACK กลับมา, Fail = ไม่ถึง
  Serial.printf("[4 TX  ] sent/s: %.0f (OK %.0f, Fail %.0f) | total OK=%lu Fail=%lu\n",
                okHz + failHz, okHz, failHz, (unsigned long)ok, (unsigned long)fail);

  // 5) สรุปสาเหตุแบบอัตโนมัติ
  const char *verdict;
  if (imuHz < 1.0f && st != WS_BOOT && st != WS_ERROR && st != WS_CALIBRATING) {
    verdict = "IMU ไม่ให้ข้อมูลใหม่ (เช็คสาย I2C / begin)";
  } else if (st == WS_ERROR) {
    verdict = "อยู่ ERROR ดู log [SM] ด้านบนว่าล้มเหลวที่ขั้นไหน";
  } else if (st != WS_RUNNING) {
    verdict = "ยังไม่ถึง RUNNING ส่งได้แค่ heartbeat (ปกติ ~2/s)";
  } else if (!pktHasData) {
    verdict = "RUNNING แต่ velocity/home ยังไม่ valid จึงส่งค่า 0";
  } else if (okHz + failHz < 1.0f) {
    verdict = "RUNNING และข้อมูลพร้อม แต่ไม่มีการส่งออกเลย";
  } else if (failHz > 0.0f && okHz < 1.0f) {
    verdict = "ส่งออกแล้วแต่ไม่ถึง DOIT (เช็คแชนเนล, MAC, ระยะ)";
  } else if (failHz > okHz * 0.1f) {
    verdict = "ส่งถึงบางส่วน (แพ็กเก็ตหายเกิน 10%)";
  } else {
    verdict = "ปกติ: ข้อมูลถูกส่งและ DOIT ตอบรับ";
  }
  Serial.printf("[5 สรุป] %s\n", verdict);
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Commands: d=debug  h=rehome  c=calibrate all+save  g=accel/gyro only  v=SM log");

  wand.begin();
  wand.toggleVerbose();          // ปิด log ซ้ำของ state machine ใช้ debug ในไฟล์นี้แทน
  dbgLast = millis();
}

void loop() {
  wand.tick();
  debugSample();

  if (dbgOn && millis() - dbgLast >= DBG_MS) {
    debugPrint();
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'd')      { dbgOn = !dbgOn; Serial.printf("[DBG] %s\n", dbgOn ? "on" : "off"); }
    else if (c == 'h') wand.requestRehome();
    else if (c == 'c') wand.requestCalibration(true);
    else if (c == 'g') wand.requestCalibration(false);
    else if (c == 'v') wand.toggleVerbose();
  }
}