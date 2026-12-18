#pragma once

#include <Arduino.h>

// Start the access point and register HTTP and WebSocket handlers.
void initWebController();
void webTask(void *arg);
