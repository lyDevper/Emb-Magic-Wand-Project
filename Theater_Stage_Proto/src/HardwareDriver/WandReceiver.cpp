#include "../../Config.h"
#ifndef SIM_WAND_DATA
#include "WandReceiver.h"
#include "WandPacket.h"
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>

static QueueHandle_t packets;

// Copy the packed wire data while the Wi-Fi callback buffer is valid.
static void onPacket(const esp_now_recv_info_t*, const uint8_t* data, int size) {
  if (size == sizeof(WandPacket)) xQueueSend(packets, data, 0);
}

// Listen on the same channel as the existing Wand_TX.
bool beginWand() {
  packets = xQueueCreate(16, sizeof(WandPacket));
  if (!packets || !WiFi.mode(WIFI_STA)) return false;
  WiFi.setSleep(false);
  return esp_wifi_set_channel(WAND_CHANNEL, WIFI_SECOND_CHAN_NONE) == ESP_OK &&
         esp_now_init() == ESP_OK && esp_now_register_recv_cb(onPacket) == ESP_OK;
}

// The legacy packet has no Home counter. Count transitions into SET_HOME.
bool readWand(MotionData& motion) {
  static uint32_t home = 0, lastSeq = 0, lastTime = 0, receivedAt = 0;
  static bool settingHome = false, started = false;
  WandPacket p;
  if (!xQueueReceive(packets, &p, 0)) return false;
  uint32_t step = p.seq - lastSeq;
  if (started && (!step || step >= 0x80000000u || p.t_us - lastTime >= 0x80000000u)) return false;
  if (p.state == WS_SET_HOME && !settingHome) ++home;
  settingHome = p.state == WS_SET_HOME;
  uint32_t now = millis();
  motion.gapBefore = !started || step != 1 || now - receivedAt > 500;
  motion.timestamp_us = p.t_us;
  motion.homeId = home;
  motion.orientationHome = Eigen::Quaternionf(p.quat[0], p.quat[1], p.quat[2], p.quat[3]);
  float norm = motion.orientationHome.norm();
  // Wand_TX sends identity as a placeholder when bit 2 is clear.
  const bool hasPose = (p.flags & 0x04) != 0;
  motion.orientationValid = p.state == WS_RUNNING && hasPose && isfinite(norm) && norm > 0.0001f;
  if (motion.orientationValid) motion.orientationHome.normalize();
  lastSeq = p.seq;
  lastTime = p.t_us;
  receivedAt = now;
  started = true;
  return true;
}
#endif
