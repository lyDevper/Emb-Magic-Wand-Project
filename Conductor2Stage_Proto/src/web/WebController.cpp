#include "WebController.h"
#include "WebPage.h"

void WebController::begin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  Serial.print("# Stage http://");
  Serial.println(WiFi.softAPIP());
  server.on("/", [this]() { server.send_P(200, "text/html; charset=utf-8", PAGE_HTML); });
  server.begin();
  socket.begin();
  socket.onEvent([this](uint8_t, WStype_t type, uint8_t* data, size_t size) {
    if (type == WStype_CONNECTED) sendState();
    if (type != WStype_TEXT || size >= 128 || memchr(data, 0, size)) return;
    char text[128];
    memcpy(text, data, size);
    text[size] = 0;
    handleMessage(text);
  });
}

// Send settings and the last requested grid on connection and control changes.
void WebController::sendState() {
  char msg[128];
  int n = snprintf(msg, sizeof(msg), "STATE,%d,%d,%d,%d,%d,%d", frame.pattern,
                   running, frame.released, patternId, amplitude, periodMs);
  for (float h : frame.height)
    n += snprintf(msg + n, sizeof(msg) - n, ",%d", int(lroundf(h * 100)));
  socket.broadcastTXT(msg);
}

// Parse a complete manual frame before changing any active targets.
static bool parseGrid(const char* text, ServoFrame& next) {
  for (int i = 0; i < NUM_CELLS; ++i) {
    char* end;
    long value = strtol(text, &end, 10);
    if (end == text || value < 0 || value > 100) return false;
    next.height[i] = value / 100.0f;
    if (i == NUM_CELLS - 1) return *end == 0;
    if (*end != ',') return false;
    text = end + 1;
  }
  return false;
}

void WebController::handleMessage(const char* text) {
  if (!strncmp(text, "GRID,", 5)) {
    ServoFrame next = frame;
    if (frame.pattern || frame.released || !parseGrid(text + 5, next)) return;
    frame = next;
    frame.hold = false;
    frame.manualStream = true;
    queue.sendFrame(frame);
    return;
  }

  if (!strcmp(text, "RELEASE") || !strcmp(text, "RESUME")) {
    running = false;
    frame.released = !strcmp(text, "RELEASE");
    frame.hold = true;
    frame.manualStream = false;
  } else if (!strcmp(text, "WEB") || !strcmp(text, "PATTERN")) {
    running = false;
    frame.pattern = !strcmp(text, "PATTERN");
    frame.hold = true;
    frame.manualStream = false;
  } else if (!strcmp(text, "HOME") && !frame.released) {
    running = false;
    firstTick = true;
    frame.hold = false;
    frame.manualStream = false;
    for (auto& h : frame.height) h = 0;
  } else if (frame.pattern && !frame.released) {
    if (!strcmp(text, "START")) {
      running = true;
      lastTick = micros();
      renderPattern();
    } else if (!strcmp(text, "PAUSE")) {
      running = false;
    } else if (!strcmp(text, "RESET")) {
      firstTick = true;
      renderPattern();
    } else {
      int id, percent, ms;
      char extra;
      if (sscanf(text, "SET,%d,%d,%d%c", &id, &percent, &ms, &extra) != 3 ||
          id < 0 || id > 5 || percent < 0 || percent > 100 || ms < 500 || ms > 32000) return;
      if (patternId != id) firstTick = true;
      patternId = id;
      amplitude = percent;
      periodMs = ms;
      conductor.setAmplitude(percent / 100.0f);
      conductor.setPeriod(ms / 1000.0f);
    }
  } else {
    return;
  }
  queue.sendFrame(frame);
  sendState();
}

// A virtual timestamp excludes pauses. Row order matches PCA channels 0..15.
void WebController::renderPattern() {
  if (firstTick) {
    conductor.setPattern(static_cast<TestPatternConductor::Pattern>(patternId));
    patternTime = 0;
    firstTick = false;
  }
  if (conductor.update(patternTime)) {
    const auto& h = conductor.get_heightMatrix();
    for (int i = 0; i < NUM_CELLS; ++i) frame.height[i] = h(i / 4, i % 4);
  }
  frame.hold = false;
}

void WebController::update() {
  server.handleClient();
  socket.loop();
  const uint32_t now = micros();
  if (!running || now - lastTick < 20000) return;
  patternTime += now - lastTick;
  lastTick = now;
  renderPattern();
  queue.sendFrame(frame);
  static uint32_t lastPreview = 0;
  if (now - lastPreview >= 100000) {
    lastPreview = now;
    sendState();
  }
}
