#pragma once
#include "../conductor/TestPatternConductor.h"
#include "../stage/StageQueue.h"
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// One task owns both input sources. Only the selected source publishes targets.
class WebController {
public:
  explicit WebController(StageQueue& queue) : queue(queue) {}
  void begin();
  void update();

private:
  StageQueue& queue;
  WebServer server{80};
  WebSocketsServer socket{81};
  TestPatternConductor conductor;
  ServoFrame frame;
  bool running = false;
  int patternId = 2;
  int amplitude = 25;
  int periodMs = 3000;
  uint32_t lastTick = 0;
  uint32_t patternTime = 0;
  bool firstTick = true;

  void handleMessage(const char* text);
  void sendState();
  void renderPattern();
};
