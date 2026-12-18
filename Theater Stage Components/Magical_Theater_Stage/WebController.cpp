#include "WebController.h"
#include "Config.h"
#include "StageQueue.h"
#include "WebPage.h"

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// =====================================================================
//  PART 2 (ชั่วคราว): รับข้อมูลจากหน้าเว็บ (core 0)
//  ตอนรวมระบบ คฑาจะส่งข้อมูลผ่าน sendServoFrame() แบบเดียวกัน
// =====================================================================

WebServer        server(80);           // หน้าเว็บ
WebSocketsServer webSocket(81);        // ช่องรับข้อมูลความสูงแบบเรียลไทม์

void handleRoot() {
  server.send(200, "text/html", PAGE_HTML);
}

// ข้อความจากเว็บ:
//   "CMD:R"                 -> ปล่อยเซอร์โว
//   "CMD:G"                 -> กลับมาทำงาน
//   "CMD:UP" / "CMD:DOWN"   -> โหมดตั้งค่า: ขึ้นสุด / ลงสุด
//   "CMD:RUN"               -> ออกจากโหมดตั้งค่า
//   "v0,v1,...,v15"         -> ความสูง 16 ช่อง (0-100)
void handleWebMessage(uint8_t *payload, size_t length) {
  char buf[128];
  if (length >= sizeof(buf)) return;       // ยาวเกิน ทิ้ง
  memcpy(buf, payload, length);
  buf[length] = '\0';

  if (strcmp(buf, "CMD:R") == 0) { sendServoCmd(CMD_RELEASE); return; }
  if (strcmp(buf, "CMD:G") == 0) { sendServoCmd(CMD_RESUME);  return; }
  if (strcmp(buf, "CMD:UP") == 0)   { sendServoCmd(CMD_SETUP_UP);   return; }
  if (strcmp(buf, "CMD:DOWN") == 0) { sendServoCmd(CMD_SETUP_DOWN); return; }
  if (strcmp(buf, "CMD:RUN") == 0)  { sendServoCmd(CMD_RUN);        return; }

  uint8_t pct[NUM_CELLS];
  int count = 0;
  char *tok = strtok(buf, ",");
  while (tok != NULL && count < NUM_CELLS) {
    int v = atoi(tok);
    if (v < 0)   v = 0;
    if (v > 100) v = 100;
    pct[count] = v;
    count = count + 1;
    tok = strtok(NULL, ",");
  }
  if (count == NUM_CELLS) sendServoFrame(pct);   // ส่งให้ Part 3 เฉพาะเมื่อครบ 16 ค่า
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.printf("[WEB] อุปกรณ์ #%u เชื่อมต่อแล้ว\n", num);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("[WEB] อุปกรณ์ #%u หลุดการเชื่อมต่อ\n", num);
  } else if (type == WStype_TEXT) {
    handleWebMessage(payload, length);
  }
}

void initWebController() {
  // WiFi แบบปล่อยสัญญาณเอง (Access Point)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  Serial.print("[WEB] WiFi: ");
  Serial.print(AP_SSID);
  Serial.print("  รหัส: ");
  Serial.println(AP_PASS);
  Serial.print("[WEB] เปิดเบราว์เซอร์ที่ http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.begin();
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
}

void webTask(void *arg) {
  while (true) {
    server.handleClient();
    webSocket.loop();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}
