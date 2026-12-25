// #include <Arduino.h>
// #include "WandReceiver.h"

// WandReceiver wandRx;

// const uint32_t PRINT_DATA_MS  = 200;    // แสดงค่าล่าสุดทุก 200 ms
// const uint32_t PRINT_STATS_MS = 1000;   // สถิติทุก 1 วินาที
// uint32_t lastData = 0;
// uint32_t lastStats = 0;

// void setup() {
//   Serial.begin(115200);
//   delay(500);
//   Serial.println("=== Wand receiver (DOIT) ===");

//   if (!wandRx.begin(1, 500)) {          // แชนเนล 1, timeout 500 ms
//     while (true) { Serial.println("receiver init failed"); delay(2000); }
//   }
// }

// void loop() {
//   wandRx.tick();

//   if (wandRx.link() == LINK_OK && wandRx.consumeNew() && millis() - lastData >= PRINT_DATA_MS) {
//     lastData = millis();
//     const WandPacket &p = wandRx.latest();
//     Serial.printf("[%s] vel: %.2f %.2f %.2f | acc: %.2f %.2f %.2f | still=%d\n",
//                   WandReceiver::stateName(p.state),
//                   p.vel[0], p.vel[1], p.vel[2],
//                   p.acc[0], p.acc[1], p.acc[2],
//                   wandRx.stationary());
//   }

//   if (millis() - lastStats >= PRINT_STATS_MS) {
//     lastStats = millis();
//     Serial.printf("rate: %.0f Hz | lost: %lu | dropped: %lu | badLen: %lu | restarts: %lu\n",
//                   wandRx.rateHz(),
//                   (unsigned long)wandRx.lostPackets(),
//                   // (unsigned long)espNowRxDropped(),
//                   // (unsigned long)espNowRxBadLen(),
//                   (unsigned long)wandRx.droppedPackets(),
//                   (unsigned long)wandRx.badLengthPackets(),
//                   (unsigned long)wandRx.restarts());
                  
//   }

//   delay(1);
// }


#include <Arduino.h>
#include "WandReceiver.h"

WandReceiver wandRx;

// ---------- ตั้งค่าการพิมพ์ ----------
const uint32_t PRINT_EVERY_MS = 100;    // พิมพ์ค่าล่าสุดทุกกี่ ms (0 = ทุกแพ็กเก็ตที่รับ)
const uint32_t STATS_EVERY_MS = 1000;   // สถิติทุก 1 วินาที

uint32_t lastData = 0;
uint32_t lastStats = 0;

void printPacket(const WandPacket &p) {
  Serial.printf("#%lu t=%lu us [%s] valid=%d still=%d\n",
                (unsigned long)p.seq,
                (unsigned long)p.t_us,
                WandReceiver::stateName(p.state),
                (p.flags & 0x01) ? 1 : 0,
                (p.flags & 0x02) ? 1 : 0);
  Serial.printf("   acc: %7.3f %7.3f %7.3f m/s^2\n", p.acc[0], p.acc[1], p.acc[2]);
  Serial.printf("   vel: %7.3f %7.3f %7.3f m/s\n",   p.vel[0], p.vel[1], p.vel[2]);
  Serial.printf("   quat(w,x,y,z): %6.3f %6.3f %6.3f %6.3f\n",
                p.quat[0], p.quat[1], p.quat[2], p.quat[3]);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("=== Wand receiver (DOIT) ===");

  if (!wandRx.begin(1, 500)) {          // แชนเนล 1, timeout 500 ms
    while (true) { Serial.println("receiver init failed"); delay(2000); }
  }
  Serial.println("รอข้อมูลจาก Wand...");
}

void loop() {
  wandRx.tick();

  if (wandRx.hasData() && wandRx.consumeNew()) {
    bool due = (PRINT_EVERY_MS == 0) || (millis() - lastData >= PRINT_EVERY_MS);
    if (due) {
      lastData = millis();
      printPacket(wandRx.latest());
    }
  }

  if (millis() - lastStats >= STATS_EVERY_MS) {
    lastStats = millis();
    const char *ls = (wandRx.link() == LINK_OK)   ? "OK"
                   : (wandRx.link() == LINK_LOST) ? "LOST" : "WAITING";
    Serial.printf("--- link=%s rate=%.0f Hz lost=%lu restarts=%lu age=%lu ms ---\n",
                  ls,
                  wandRx.rateHz(),
                  (unsigned long)wandRx.lostPackets(),
                  (unsigned long)wandRx.restarts(),
                  (unsigned long)wandRx.ageMs());
  }

  delay(1);
}