// #include "WandStateMachine.h"
// #include "ImuReader.h"
// #include "EspNowSender.h"

// static const uint32_t SEND_INTERVAL_MS      = 10;     // 100 Hz ตอน RUNNING
// static const uint32_t HEARTBEAT_INTERVAL_MS = 500;    // ตอนอยู่สถานะอื่น
// static const uint32_t SETTLE_TIMEOUT_MS     = 10000;  // orientation ไม่ valid นานเกิน -> ERROR
// static const uint32_t ERROR_RETRY_MS        = 5000;
// static const uint32_t PRINT_INTERVAL_MS     = 1000;
// static const uint8_t  ESPNOW_CHANNEL        = 1;

// WandStateMachine::WandStateMachine(Estimator &est, const uint8_t mac[6], int sda, int scl)
//   : est_(est), sda_(sda), scl_(scl) {
//   memcpy(mac_, mac, 6);
//   cfg_.sampleRate_Hz = 100.0f;          // ต้องตรงกับอัตราที่ IMU ให้ข้อมูลจริง
//   cfg_.accelerationCutoff_Hz = 15.0f;
//   cfg_.velocityCutoff_Hz = 0.1f;
//   cfg_.enableLPF = true;
//   cfg_.enableHPF = true;
//   cfg_.enableZUPT = true;
// }

// void WandStateMachine::begin() {
//   enter(WS_BOOT);
// }

// void WandStateMachine::enter(WandStateId s) {
//   state_ = s;
//   stateSince_ms_ = millis();
//   static const char *names[] = {"BOOT", "CALIBRATING", "SETTLING", "SET_HOME", "RUNNING", "STALE", "ERROR"};
//   Serial.printf("[SM] -> %s\n", names[s]);
// }

// void WandStateMachine::tick() {
//   switch (state_) {
//     case WS_BOOT:        doBoot();        break;
//     case WS_CALIBRATING: doCalibrating(); break;
//     case WS_SETTLING:    doSettling();    break;
//     case WS_SET_HOME:    doSetHome();     break;
//     case WS_RUNNING:     doRunning();     break;
//     case WS_STALE:       doStale();       break;
//     case WS_ERROR:       doError();       break;
//   }

//   // ส่ง heartbeat เมื่อไม่ได้อยู่ RUNNING เพื่อให้ DOIT รู้สถานะ
//   if (state_ != WS_RUNNING && netOk_ && millis() - lastSend_ms_ >= HEARTBEAT_INTERVAL_MS) {
//     lastSend_ms_ = millis();
//     sendPacket(false);
//   }
// }

// void WandStateMachine::requestRehome() {
//   rehomeRequested_ = true;
// }

// // ---------------------------------------------------------------- states

// void WandStateMachine::doBoot() {
//   if (!netOk_) netOk_ = espNowSenderBegin(mac_, ESPNOW_CHANNEL);
//   if (!imuOk_) imuOk_ = imuBegin(sda_, scl_, 0x68);

//   if (netOk_ && imuOk_) enter(WS_CALIBRATING);
//   else {
//     Serial.printf("[SM] boot fail: net=%d imu=%d\n", netOk_, imuOk_);
//     enter(WS_ERROR);
//   }
// }

// void WandStateMachine::doCalibrating() {
//   Serial.println("[SM] วางคฑานิ่งๆ กำลังคาลิเบรต...");
//   imuCalibrate(false);                  // blocking ครั้งเดียว

//   if (!est_.begin(cfg_)) {
//     Serial.println("[SM] Estimator begin failed");
//     enter(WS_ERROR);
//     return;
//   }
//   est_.reset();
//   enter(WS_SETTLING);
// }

// void WandStateMachine::doSettling() {
//   if (est_.update()) lastSample_ms_ = millis();

//   uint32_t elapsed = millis() - stateSince_ms_;
//   if (elapsed >= cfg_.filterSettling_us / 1000 && est_.hasValidOrientation()) {
//     enter(WS_SET_HOME);
//   } else if (elapsed > SETTLE_TIMEOUT_MS) {
//     Serial.println("[SM] orientation ไม่ valid");
//     enter(WS_ERROR);
//   }
// }

// void WandStateMachine::doSetHome() {
//   est_.update();
//   if (est_.setHome()) {
//     lastSample_ms_ = millis();
//     lastSend_ms_ = millis();
//     enter(WS_RUNNING);
//   } else {
//     enter(WS_SETTLING);                 // ยังไม่พร้อม ให้ settle ใหม่
//   }
// }

// void WandStateMachine::doRunning() {
//   if (est_.update()) {
//     lastSample_ms_ = millis();
//   } else if (millis() - lastSample_ms_ > cfg_.maximumGap_us / 1000) {
//     est_.expireIfStale(micros());       // ข้อมูลขาดช่วง -> ผลไม่ valid
//     enter(WS_STALE);
//     return;
//   }

//   if (rehomeRequested_) {
//     rehomeRequested_ = false;
//     Serial.println(est_.setHome() ? "[SM] setHome ใหม่แล้ว" : "[SM] setHome ไม่สำเร็จ");
//   }

//   if (millis() - lastSend_ms_ >= SEND_INTERVAL_MS) {
//     lastSend_ms_ = lastSend_ms_ + SEND_INTERVAL_MS;
//     if (millis() - lastSend_ms_ >= SEND_INTERVAL_MS) lastSend_ms_ = millis();   // ตามไม่ทัน เริ่มนับใหม่
//     sendPacket(true);
//   }

//   if (millis() - lastPrint_ms_ >= PRINT_INTERVAL_MS) {
//     lastPrint_ms_ = millis();
//     Serial.printf("seq=%lu OK=%lu Fail=%lu valid=%d still=%d\n",
//                   (unsigned long)seq_,
//                   (unsigned long)espNowGetOk(), (unsigned long)espNowGetFail(),
//                   est_.hasValidVelocity(), est_.isStationary());
//   }
// }

// void WandStateMachine::doStale() {
//   if (est_.update()) {                  // IMU กลับมาให้ข้อมูลแล้ว
//     est_.reset();
//     enter(WS_SETTLING);
//   } else if (millis() - stateSince_ms_ > ERROR_RETRY_MS) {
//     enter(WS_ERROR);                    // หายนานเกินไป
//   }
// }

// void WandStateMachine::doError() {
//   if (millis() - stateSince_ms_ >= ERROR_RETRY_MS) {
//     enter(WS_BOOT);                     // BOOT จะลองเฉพาะส่วนที่ยังไม่ผ่าน
//   }
// }

// // ---------------------------------------------------------------- packet

// void WandStateMachine::sendPacket(bool withData) {
//   WandPacket p;
//   memset(&p, 0, sizeof(p));
//   p.seq = ++seq_;
//   p.t_us = est_.get_timestamp_us();
//   p.state = state_;

//   if (withData && est_.hasLeveledHome() && est_.hasValidVelocity()) {
//     Eigen::Vector3f a = est_.get_linearAccelerationLeveledHome();
//     Eigen::Vector3f v = est_.get_velocityLeveledHome();
//     Eigen::Quaternionf q = est_.get_orientationLeveledHome();
//     p.flags = 1 | (est_.isStationary() ? 2 : 0);
//     p.acc[0] = a.x(); p.acc[1] = a.y(); p.acc[2] = a.z();
//     p.vel[0] = v.x(); p.vel[1] = v.y(); p.vel[2] = v.z();
//     p.quat[0] = q.w(); p.quat[1] = q.x(); p.quat[2] = q.y(); p.quat[3] = q.z();
//   }
//   espNowSendBytes(&p, sizeof(p));
// }

#include "WandStateMachine.h"
#include "EspNowSender.h"

static const uint32_t SEND_INTERVAL_MS      = 10;     // 100 Hz ตอน RUNNING
static const uint32_t HEARTBEAT_INTERVAL_MS = 500;    // สถานะอื่น
static const uint32_t SETTLE_TIMEOUT_MS     = 10000;
static const uint32_t STALE_TIMEOUT_MS      = 5000;
static const uint32_t ERROR_RETRY_MS        = 5000;
static const uint32_t DEBUG_INTERVAL_MS     = 1000;
static const uint8_t  ESPNOW_CHANNEL        = 1;

WandStateMachine::WandStateMachine(IMUDriver &imu, Estimator &est, const uint8_t mac[6])
  : imu_(imu), est_(est) {
  memcpy(mac_, mac, 6);
  cfg_.sampleRate_Hz = 200.0f;          // ตรงกับ FIFO 200 Hz ใน IMUDriver::begin()
  cfg_.accelerationCutoff_Hz = 15.0f;
  cfg_.velocityCutoff_Hz = 0.1f;
  cfg_.enableLPF = true;
  cfg_.enableHPF = true;
  cfg_.enableZUPT = true;
}

void WandStateMachine::begin() {
  rateSince_ms_ = millis();
  enter(WS_BOOT);
}

void WandStateMachine::enter(WandStateId s) {
  state_ = s;
  stateSince_ms_ = millis();
  static const char *names[] = {"BOOT", "CALIBRATING", "SETTLING", "SET_HOME", "RUNNING", "STALE", "ERROR"};
  Serial.printf("[SM] -> %s\n", names[s]);
  if (s == WS_CALIBRATING && netOk_) sendPacket(false);   // แจ้ง DOIT ก่อนเข้าช่วง blocking
}

void WandStateMachine::requestRehome() { rehomeRequested_ = true; }

void WandStateMachine::requestCalibration(bool withMag) {
  calRequest_ = withMag ? CAL_FULL : CAL_ACCEL_GYRO;
}

void WandStateMachine::toggleVerbose() {
  verbose_ = !verbose_;
  Serial.printf("[SM] verbose = %d\n", verbose_);
}

void WandStateMachine::tick() {
  // คำขอคาลิเบรตจาก Serial: รับได้เมื่อ IMU พร้อมแล้วเท่านั้น
  if (calRequest_ != CAL_NONE && imuOk_ && state_ != WS_BOOT && state_ != WS_CALIBRATING) {
    enter(WS_CALIBRATING);
  }

  switch (state_) {
    case WS_BOOT:        doBoot();        break;
    case WS_CALIBRATING: doCalibrating(); break;
    case WS_SETTLING:    doSettling();    break;
    case WS_SET_HOME:    doSetHome();     break;
    case WS_RUNNING:     doRunning();     break;
    case WS_STALE:       doStale();       break;
    case WS_ERROR:       doError();       break;
  }

  uint32_t now = millis();
  if (now - rateSince_ms_ >= 1000) {       // อัตรา IMU ต่อวินาที (ใช้เช็ค sampleRate_Hz)
    imuRate_ = imuCount_ * 1000 / (now - rateSince_ms_);
    imuCount_ = 0;
    rateSince_ms_ = now;
  }

  if (state_ != WS_RUNNING && netOk_ && now - lastSend_ms_ >= HEARTBEAT_INTERVAL_MS) {
    lastSend_ms_ = now;
    sendPacket(false);
  }
}

// อ่าน IMU ครั้งเดียว แล้วส่ง snapshot ให้ Estimator (ไม่แย่งกันอ่าน)
bool WandStateMachine::pump() {
  if (!imu_.updateRead()) return false;
  imuCount_ = imuCount_ + 1;
  lastImu_ = imu_.get_sensorData();
  if (est_.update(lastImu_)) {
    lastSample_ms_ = millis();
    return true;
  }
  return false;
}

// ---------------------------------------------------------------- states

void WandStateMachine::doBoot() {
  if (!netOk_) netOk_ = espNowSenderBegin(mac_, ESPNOW_CHANNEL);
  if (!imuOk_) imuOk_ = imu_.begin();                    // โหลด calibration จาก flash ให้เอง
  if (imuOk_ && !estOk_) estOk_ = est_.begin(cfg_);      // ต้อง begin หลัง imu ตามที่ header กำหนด

  if (netOk_ && imuOk_ && estOk_) {
    Serial.println("[SM] พร้อม (ถ้ายังไม่เคยคาลิเบรต พิมพ์ c ใน Serial Monitor)");
    est_.reset();
    enter(WS_SETTLING);
  } else {
    Serial.printf("[SM] boot fail: net=%d imu=%d est=%d\n", netOk_, imuOk_, estOk_);
    enter(WS_ERROR);
  }
}

void WandStateMachine::doCalibrating() {
  bool ok = false;
  if (calRequest_ == CAL_FULL) {
    ok = imu_.calibrateAndSave(Serial);          // วางนิ่ง 5 วิ -> accel/gyro -> หมุนเลข 8 -> บันทึก
  } else {
    Serial.println("[SM] วางคฑานิ่งๆ กำลังคาลิเบรต accel/gyro...");
    imu_.calibrateAccelGyro();
    ok = imu_.saveCalibration();
    Serial.println(ok ? "[SM] บันทึกแล้ว" : "[SM] คาลิเบรตหรือบันทึกไม่สำเร็จ");
  }
  calRequest_ = CAL_NONE;
  est_.reset();                                   // เซนเซอร์ถูกรีเซ็ตไปแล้ว ล้างสถานะ filter
  enter(ok ? WS_SETTLING : WS_ERROR);
}

void WandStateMachine::doSettling() {
  pump();
  if (verbose_ && millis() - lastDebug_ms_ >= DEBUG_INTERVAL_MS) {
    lastDebug_ms_ = millis();
    printDebug();
  }

  uint32_t elapsed = millis() - stateSince_ms_;
  if (elapsed >= cfg_.filterSettling_us / 1000 && est_.hasValidOrientation()) {
    enter(WS_SET_HOME);
  } else if (elapsed > SETTLE_TIMEOUT_MS) {
    Serial.println("[SM] orientation ไม่ valid (ไม่มีข้อมูลจาก IMU หรือยังไม่ได้คาลิเบรต?)");
    enter(WS_ERROR);
  }
}

void WandStateMachine::doSetHome() {
  pump();
  if (!est_.setHome()) { enter(WS_SETTLING); return; }

  // ต้องวางคฑานิ่งๆ ตอนนี้ ถึงจะยืนยันได้
  if (est_.isStationary()) {
    bool ok = est_.confirmStopped();
    Serial.printf("[SM] confirmStopped = %d, velValid = %d\n", ok, est_.hasValidVelocity());
  }

  if (est_.hasValidVelocity()) {
    lastSample_ms_ = millis();
    lastSend_ms_ = millis();
    enter(WS_RUNNING);
  } else if (millis() - stateSince_ms_ > 5000) {
    Serial.println("[SM] velocity ไม่ valid: วางคฑานิ่งๆ ให้ ZUPT ตรวจจับได้");
    enter(WS_SETTLING);
  }
}

void WandStateMachine::doRunning() {
  if (!pump() && millis() - lastSample_ms_ > cfg_.maximumGap_us / 1000) {
    est_.expireIfStale(micros());
    enter(WS_STALE);
    return;
  }

  if (rehomeRequested_) {
    rehomeRequested_ = false;
    Serial.println(est_.setHome() ? "[SM] setHome ใหม่แล้ว" : "[SM] setHome ไม่สำเร็จ");
  }

  if (millis() - lastSend_ms_ >= SEND_INTERVAL_MS) {
    lastSend_ms_ = lastSend_ms_ + SEND_INTERVAL_MS;
    if (millis() - lastSend_ms_ >= SEND_INTERVAL_MS) lastSend_ms_ = millis();
    sendPacket(true);
  }

  if (verbose_ && millis() - lastDebug_ms_ >= DEBUG_INTERVAL_MS) {
    lastDebug_ms_ = millis();
    printDebug();
    Serial.printf("[TX] seq=%lu OK=%lu Fail=%lu valid=%d still=%d dt=%.4f\n",
                  (unsigned long)seq_,
                  (unsigned long)espNowGetOk(), (unsigned long)espNowGetFail(),
                  est_.hasValidVelocity(), est_.isStationary(), est_.get_deltaTime());
  }
}

void WandStateMachine::doStale() {
  if (pump()) {
    est_.reset();
    enter(WS_SETTLING);
  } else if (millis() - stateSince_ms_ > STALE_TIMEOUT_MS) {
    enter(WS_ERROR);
  }
}

void WandStateMachine::doError() {
  if (millis() - stateSince_ms_ >= ERROR_RETRY_MS) enter(WS_BOOT);   // BOOT ลองเฉพาะส่วนที่ยังไม่ผ่าน
}

// ---------------------------------------------------------------- debug / packet

void WandStateMachine::printDebug() {
  const IMUDriver::SensorData &d = lastImu_;
  Serial.printf("[IMU] %lu Hz | acc(g): %.3f %.3f %.3f | lin(g): %.3f %.3f %.3f | rpy(deg): %.1f %.1f %.1f | linValid=%d\n",
                (unsigned long)imuRate_,
                d.acceleration_g.x(), d.acceleration_g.y(), d.acceleration_g.z(),
                d.linearAcceleration_g.x(), d.linearAcceleration_g.y(), d.linearAcceleration_g.z(),
                d.rollPitchYaw_deg.x(), d.rollPitchYaw_deg.y(), d.rollPitchYaw_deg.z(),
                d.linearAccelerationValid);

  Eigen::Vector3f a = est_.get_linearAccelerationWorld();
  Eigen::Vector3f v = est_.get_velocityWorld();
  Serial.printf("[EST] orient=%d vel=%d | accW(m/s2): %.2f %.2f %.2f | velW(m/s): %.2f %.2f %.2f\n",
                est_.hasValidOrientation(), est_.hasValidVelocity(),
                a.x(), a.y(), a.z(), v.x(), v.y(), v.z());
}

void WandStateMachine::sendPacket(bool withData) {
  WandPacket p;
  memset(&p, 0, sizeof(p));
  p.seq = ++seq_;
  p.t_us = est_.get_timestamp_us();
  p.state = state_;

    if (withData && est_.hasLeveledHome()) {
    Eigen::Vector3f a = est_.get_linearAccelerationLeveledHome();
    Eigen::Quaternionf q = est_.get_orientationLeveledHome();
    p.acc[0] = a.x(); p.acc[1] = a.y(); p.acc[2] = a.z();
    p.quat[0] = q.w(); p.quat[1] = q.x(); p.quat[2] = q.y(); p.quat[3] = q.z();
    p.flags = 0x04 | (est_.isStationary() ? 2 : 0);          // bit2 = orientation valid

    if (est_.hasValidVelocity()) {
      Eigen::Vector3f v = est_.get_velocityLeveledHome();
      p.vel[0] = v.x(); p.vel[1] = v.y(); p.vel[2] = v.z();
      p.flags |= 0x01;                                        // bit0 = velocity valid
    }
  } else {
    p.quat[0] = 1.0f;                                         // identity ดีกว่า (0,0,0,0)
  }
  espNowSendBytes(&p, sizeof(p));
}