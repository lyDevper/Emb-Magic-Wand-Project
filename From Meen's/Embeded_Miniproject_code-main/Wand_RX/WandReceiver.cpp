#include "WandReceiver.h"
#include "EspNowReceiver.h"

bool WandReceiver::begin(uint8_t channel, uint32_t linkTimeout_ms) {
  timeout_ms_ = linkTimeout_ms;
  rateSince_ms_ = millis();
  return espNowReceiverBegin(channel);
}

void WandReceiver::tick() {
  WandPacket p;
  while (espNowReceive(p)) handlePacket(p);      // ดึงให้หมดทุกรอบ

  uint32_t now = millis();

  if (hasData_ && link_ == LINK_OK && now - lastRx_ms_ > timeout_ms_) {
    link_ = LINK_LOST;
    Serial.println("[RX] LINK LOST: ไม่ได้รับแพ็กเก็ตจาก Wand");
  }

  if (now - rateSince_ms_ >= 1000) {             // คำนวณอัตรารับต่อวินาที
    rate_ = rateCount_ * 1000.0f / (now - rateSince_ms_);
    rateCount_ = 0;
    rateSince_ms_ = now;
  }
}

void WandReceiver::handlePacket(const WandPacket &p) {
  if (hasData_) {
    if (p.seq > lastSeq_) {
      lost_ = lost_ + (p.seq - lastSeq_ - 1);    // ช่องว่างของ seq = แพ็กเก็ตหาย
    } else {
      restarts_ = restarts_ + 1;                 // seq ย้อนกลับ = Wand รีบูต ไม่นับเป็นหาย
      Serial.println("[RX] Wand รีบูต (seq เริ่มใหม่)");
    }
  }
  lastSeq_ = p.seq;
  latest_ = p;
  hasData_ = true;
  newFlag_ = true;
  lastRx_ms_ = millis();
  rateCount_ = rateCount_ + 1;

  if (link_ != LINK_OK) {
    link_ = LINK_OK;
    Serial.println("[RX] LINK OK: เชื่อมต่อกับ Wand แล้ว");
  }
}

bool WandReceiver::consumeNew() {
  bool r = newFlag_;
  newFlag_ = false;
  return r;
}

uint32_t WandReceiver::ageMs() const {
  return hasData_ ? (millis() - lastRx_ms_) : 0xFFFFFFFF;
}

const char *WandReceiver::stateName(uint8_t s) {
  static const char *names[] = {"BOOT", "CALIBRATING", "SETTLING", "SET_HOME", "RUNNING", "STALE", "ERROR"};
  return (s < 7) ? names[s] : "?";
}

uint32_t WandReceiver::droppedPackets() const   { return espNowRxDropped(); }
uint32_t WandReceiver::badLengthPackets() const { return espNowRxBadLen(); }