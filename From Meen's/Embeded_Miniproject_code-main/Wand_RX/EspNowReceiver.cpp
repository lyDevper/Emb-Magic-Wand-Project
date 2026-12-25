#include "EspNowReceiver.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>

static QueueHandle_t qRx = nullptr;
static volatile uint32_t rxCount = 0;
static volatile uint32_t rxDropped = 0;
static volatile uint32_t rxBadLen = 0;

// Callback (Arduino-ESP32 Core 3.x) ทำให้สั้นที่สุด ห้าม Serial.print
static void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info;
  if (len != (int)sizeof(WandPacket)) {
    rxBadLen = rxBadLen + 1;
    return;
  }
  WandPacket p;
  memcpy(&p, data, sizeof(p));
  if (xQueueSend(qRx, &p, 0) == pdTRUE) rxCount = rxCount + 1;
  else                                  rxDropped = rxDropped + 1;
}

bool espNowReceiverBegin(uint8_t channel, uint8_t queueLen) {
  qRx = xQueueCreate(queueLen, sizeof(WandPacket));   // สร้างก่อน register callback
  if (qRx == nullptr) return false;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);
  delay(100);

  esp_wifi_set_promiscuous(true);                     // ต้องเปิดก่อน จึงจะตั้งแชนเนลติด
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  uint8_t ch; wifi_second_chan_t sec;
  esp_wifi_get_channel(&ch, &sec);
  Serial.printf("[RX] MAC: %s | channel: %u\n", WiFi.macAddress().c_str(), ch);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[RX] ESP-NOW init failed");
    return false;
  }
  esp_now_register_recv_cb(onDataRecv);
  return true;
}

bool espNowReceive(WandPacket &out) {
  if (qRx == nullptr) return false;
  return xQueueReceive(qRx, &out, 0) == pdTRUE;
}

uint32_t espNowRxCount()   { return rxCount; }
uint32_t espNowRxDropped() { return rxDropped; }
uint32_t espNowRxBadLen()  { return rxBadLen; }