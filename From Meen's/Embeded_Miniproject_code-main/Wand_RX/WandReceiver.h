#pragma once
#include <Arduino.h>
#include "WandPacket.h"

enum LinkState : uint8_t {
  LINK_WAITING,   // ยังไม่เคยได้รับแพ็กเก็ต
  LINK_OK,        // กำลังได้รับต่อเนื่อง
  LINK_LOST       // เคยได้รับ แต่เงียบเกิน timeout
};

class WandReceiver {
public:
  uint32_t droppedPackets() const;      // queue เต็ม
  uint32_t badLengthPackets() const;

  bool begin(uint8_t channel = 1, uint32_t linkTimeout_ms = 500);
  void tick();                          // เรียกทุกรอบ loop()

  LinkState link() const { return link_; }
  bool hasData() const { return hasData_; }            // เคยได้แพ็กเก็ตแล้ว
  bool consumeNew();                    // true ครั้งเดียวต่อแพ็กเก็ตใหม่
  const WandPacket &latest() const { return latest_; }

  bool wandRunning() const { return hasData_ && latest_.state == WS_RUNNING; }
  bool velocityValid() const { return latest_.flags & 0x01; }
  bool stationary() const { return latest_.flags & 0x02; }

  uint32_t ageMs() const;               // อายุของแพ็กเก็ตล่าสุด
  uint32_t lostPackets() const { return lost_; }
  uint32_t restarts() const { return restarts_; }      // จำนวนครั้งที่ Wand รีบูต
  float rateHz() const { return rate_; }
  static const char *stateName(uint8_t s);

private:
  void handlePacket(const WandPacket &p);

  WandPacket latest_ = {};
  LinkState link_ = LINK_WAITING;
  uint32_t timeout_ms_ = 500;
  uint32_t lastRx_ms_ = 0;
  uint32_t lastSeq_ = 0;
  uint32_t lost_ = 0;
  uint32_t restarts_ = 0;
  uint32_t rateCount_ = 0;
  uint32_t rateSince_ms_ = 0;
  float rate_ = 0;
  bool hasData_ = false;
  bool newFlag_ = false;
};