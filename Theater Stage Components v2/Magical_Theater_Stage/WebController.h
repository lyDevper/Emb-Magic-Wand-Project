#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include "StageQueue.h"

class WebController {
public:
  explicit WebController(StageQueue& queue) : queue(queue) {}
  WebController(const WebController&) = delete;
  WebController& operator=(const WebController&) = delete;

  // Start the access point and register HTTP and WebSocket handlers.
  void begin();
  void update();

private:
  StageQueue& queue;
  WebServer        server{80};           // หน้าเว็บ
  WebSocketsServer webSocket{81};        // ช่องรับข้อมูลความสูงแบบเรียลไทม์

  void handleRoot();
  void handleWebMessage(uint8_t *payload, size_t length);
  void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length);
};
