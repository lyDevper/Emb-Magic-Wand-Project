#pragma once
#include <ArduinoJson.h>
#include "PatternGenerator.h"

class SerialController {
  char line[513];
  size_t used=0;
  uint32_t heartbeat=0, published=0;
  bool subscribed=false;
  StageState state;
  void handle();
  void publish();
  void reply(uint32_t id, const char* error);
public:
  QueueHandle_t requests=nullptr, replies=nullptr, snapshot=nullptr;
  bool begin();
  void update();
};
