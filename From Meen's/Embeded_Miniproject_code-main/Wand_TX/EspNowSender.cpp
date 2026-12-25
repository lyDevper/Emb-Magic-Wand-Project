#include "EspNowSender.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <string.h>

static uint8_t peerMac[6];
static ImuPacket txPacket;
static uint32_t seqCounter = 0;
static volatile uint32_t sentOK = 0;
static volatile uint32_t sentFail = 0;

// Callback ผลการส่ง (Arduino-ESP32 Core 3.x) แค่นับ ห้าม Serial.print ในนี้
static void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  (void)info;
  if (status == ESP_NOW_SEND_SUCCESS) sentOK = sentOK + 1;
  else                                sentFail = sentFail + 1;
}

bool espNowSenderBegin(const uint8_t receiverMac[6], uint8_t channel) {
  memcpy(peerMac, receiverMac, 6);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return false;
  }
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, peerMac, 6);
  peerInfo.channel = channel;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add peer");
    return false;
  }
  return true;
}

bool espNowSend(float a, float b, float c, uint8_t mode) {
  txPacket.mode = mode;
  txPacket.confirmed = true;
  txPacket.ax = a;
  txPacket.ay = b;
  txPacket.az = c;
  seqCounter = seqCounter + 1;
  txPacket.seq = seqCounter;

  esp_err_t res = esp_now_send(peerMac, (const uint8_t *)&txPacket, sizeof(txPacket));
  if (res != ESP_OK) {
    sentFail = sentFail + 1;
    return false;
  }
  return true;
}

// EspNowSender.cpp เพิ่ม
bool espNowSendBytes(const void *data, size_t len) {
  esp_err_t res = esp_now_send(peerMac, (const uint8_t *)data, len);
  if (res != ESP_OK) {
    sentFail = sentFail + 1;
    return false;
  }
  return true;
}

uint32_t espNowGetSeq()  { return seqCounter; }
uint32_t espNowGetOk()   { return sentOK; }
uint32_t espNowGetFail() { return sentFail; }