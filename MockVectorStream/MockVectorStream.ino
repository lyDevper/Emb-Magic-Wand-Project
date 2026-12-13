#include <Arduino.h>
#include <math.h>

// Sampling and serial configuration.
constexpr uint32_t BAUD_RATE = 115200;
constexpr uint32_t SAMPLE_INTERVAL_MS = 20;  // 50 Hz

struct Vector3 {
    float x, y, z;
};

uint32_t startTime;
uint32_t lastSampleTime;

// Generate a rotating XY vector with an oscillating Z component.
Vector3 generateVector(float t) {
    return {
        cosf(2.0f * PI * 0.2f * t),
        sinf(2.0f * PI * 0.2f * t),
        0.6f * sinf(2.0f * PI * 0.1f * t)
    };
}

// Send one CSV sample: time (seconds), x, y, z, newline.
void transmitVector(float t, const Vector3& v) {
    Serial.printf("%.3f,%.6f,%.6f,%.6f\n", t, v.x, v.y, v.z);
}

void setup() {
    Serial.begin(BAUD_RATE);
    startTime = lastSampleTime = millis();
}

void loop() {
    const uint32_t now = millis();

    // Non-blocking sampling; unsigned subtraction handles millis rollover.
    if (now - lastSampleTime < SAMPLE_INTERVAL_MS) return;
    lastSampleTime = now;

    const float t = (now - startTime) * 0.001f;
    transmitVector(t, generateVector(t));
}
