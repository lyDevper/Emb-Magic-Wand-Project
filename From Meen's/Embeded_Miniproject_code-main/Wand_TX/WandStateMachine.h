// #pragma once
// #include <Arduino.h>
// #include "Estimator.h"     // TODO: path ตามโปรเจกต์
// #include "WandPacket.h"

// class WandStateMachine {
// public:
//   WandStateMachine(Estimator &est, const uint8_t mac[6], int sda, int scl);
//   void begin();                 // เรียกใน setup()
//   void tick();                  // เรียกทุกรอบ loop() ห้ามมี delay ยาว
//   void requestRehome();         // ขอ setHome ใหม่ (ทำงานเมื่ออยู่ RUNNING)
//   WandStateId state() const { return state_; }

// private:
//   void enter(WandStateId s);
//   void sendPacket(bool withData);

//   void doBoot();
//   void doCalibrating();
//   void doSettling();
//   void doSetHome();
//   void doRunning();
//   void doStale();
//   void doError();

//   Estimator &est_;
//   uint8_t mac_[6];
//   int sda_, scl_;
//   Estimator::Config cfg_;

//   WandStateId state_ = WS_BOOT;
//   uint32_t stateSince_ms_ = 0;
//   uint32_t lastSample_ms_ = 0;
//   uint32_t lastSend_ms_ = 0;
//   uint32_t lastPrint_ms_ = 0;
//   uint32_t seq_ = 0;
//   bool netOk_ = false;
//   bool imuOk_ = false;
//   bool rehomeRequested_ = false;
// };

#pragma once
#include <Arduino.h>
#include "IMUDriver.h"
#include "Estimator.h"
#include "WandPacket.h"

class WandStateMachine {
public:
  WandStateMachine(IMUDriver &imu, Estimator &est, const uint8_t mac[6]);
  void begin();
  void tick();                          // เรียกทุกรอบ loop()

  void requestRehome();                 // ตั้ง Home ใหม่ (ทำเมื่ออยู่ RUNNING)
  void requestCalibration(bool withMag);// true = ครบ + mag, false = accel/gyro อย่างเดียว
  void toggleVerbose();                 // เปิด/ปิดการพิมพ์ค่า IMU
  WandStateId state() const { return state_; }

private:
  enum CalRequest : uint8_t { CAL_NONE, CAL_ACCEL_GYRO, CAL_FULL };

  void enter(WandStateId s);
  void sendPacket(bool withData);
  bool pump();                          // อ่าน IMU 1 ครั้ง แล้วป้อนให้ Estimator
  void printDebug();

  void doBoot();
  void doCalibrating();
  void doSettling();
  void doSetHome();
  void doRunning();
  void doStale();
  void doError();

  IMUDriver &imu_;
  Estimator &est_;
  uint8_t mac_[6];
  Estimator::Config cfg_;
  IMUDriver::SensorData lastImu_;

  WandStateId state_ = WS_BOOT;
  CalRequest calRequest_ = CAL_NONE;
  uint32_t stateSince_ms_ = 0;
  uint32_t lastSample_ms_ = 0;
  uint32_t lastSend_ms_ = 0;
  uint32_t lastDebug_ms_ = 0;
  uint32_t seq_ = 0;
  uint32_t imuCount_ = 0;
  uint32_t imuRate_ = 0;
  uint32_t rateSince_ms_ = 0;
  bool netOk_ = false;
  bool imuOk_ = false;
  bool estOk_ = false;
  bool rehomeRequested_ = false;
  bool verbose_ = true;
};