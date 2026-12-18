#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// โครงสร้างข้อมูลต้องตรงกับฝั่งตัวส่งทุกประการ
typedef struct __attribute__((packed)) {
  uint8_t mode;
  bool confirmed;
  float ax;
  float ay;
  float az;
  uint32_t seq;
} ImuPacket;

ImuPacket latestPacket;
volatile bool newPacketFlag = false;

// ตัววัดความถี่ (เพิ่มค่าใน callback)
uint32_t packetCount = 0;    // ได้รับกี่ชุดในรอบนี้
uint32_t lostCount = 0;      // หายไปกี่ชุดในรอบนี้
uint32_t maxGap = 0;         // ระยะห่างมากที่สุดระหว่าง 2 ชุด (ms)
uint32_t lastArrive = 0;
uint32_t lastSeq = 0;

// ตัวล็อก กันไม่ให้ callback เขียนข้อมูลพร้อมกับที่ loop กำลังอ่าน
portMUX_TYPE myLock = portMUX_INITIALIZER_UNLOCKED;

uint32_t lastPrint = 0;

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(ImuPacket)) {
    return;
  }
  uint32_t now = millis();

  portENTER_CRITICAL(&myLock);
  memcpy(&latestPacket, data, sizeof(ImuPacket));
  newPacketFlag = true;
  packetCount++;

  // ถ้า seq น้อยลง แปลว่าตัวส่งเพิ่งรีเซ็ต จึงไม่นับ
  if (lastSeq > 0 && latestPacket.seq > lastSeq) {
    lostCount = lostCount + (latestPacket.seq - lastSeq - 1);
    if (now - lastArrive > maxGap) {
      maxGap = now - lastArrive;
    }
  }
  lastSeq = latestPacket.seq;
  lastArrive = now;
  portEXIT_CRITICAL(&myLock);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);   // เปิดภาครับตลอดเวลา
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);   // ต้องตรงกับตัวส่ง
  delay(200);

  Serial.print("Receiver MAC Address: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    while (true) {
      delay(1000);
    }
  }

  esp_now_register_recv_cb(onDataRecv);
  Serial.println("Waiting for data...");
  lastPrint = millis();
}

void loop() {
  if (newPacketFlag) {
    ImuPacket rxCopy;

    portENTER_CRITICAL(&myLock);
    rxCopy = latestPacket;
    newPacketFlag = false;
    portEXIT_CRITICAL(&myLock);

    // นำ rxCopy.ax, rxCopy.ay, rxCopy.az ไปใช้ตรงนี้ (ทำงานทุกครั้งที่ได้ข้อมูลใหม่)
    // ไม่ควรใส่ delay() หรือ Serial.print() ยาวๆ ตรงนี้
    (void)rxCopy;
  }

  // สรุปผลวินาทีละครั้ง
  if (millis() - lastPrint >= 1000) {
    lastPrint = lastPrint + 1000;

    portENTER_CRITICAL(&myLock);
    uint32_t count = packetCount;
    uint32_t lost = lostCount;
    uint32_t gap = maxGap;
    ImuPacket show = latestPacket;
    packetCount = 0;
    lostCount = 0;
    maxGap = 0;
    portEXIT_CRITICAL(&myLock);

    Serial.print("Rate: ");
    Serial.print(count);
    Serial.print(" Hz | Lost: ");
    Serial.print(lost);
    Serial.print(" | Max gap: ");
    Serial.print(gap);
    Serial.print(" ms | acc: ");
    Serial.print(show.ax, 2);
    Serial.print(" | velo: ");
    Serial.print(show.ay, 2);
    Serial.print(" | pos: ");
    Serial.println(show.az, 2);
  }
}
