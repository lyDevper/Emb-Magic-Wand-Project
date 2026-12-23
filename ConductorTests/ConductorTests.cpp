#include "TiltGravityConductor.h"
#include "TestPatternConductor.h"

#include <cmath>
#include <cstdio>
#include <limits>

namespace {
int failures = 0;

// Keep assertions active in release builds on both targets.
void check(bool passed, const char* name) {
    if (!passed) {
        ++failures;
#ifdef ARDUINO
        Serial.println(name);
#else
        std::printf("FAIL: %s\n", name);
#endif
    }
}

bool near(float actual, double expected) {
    return std::abs(actual - expected) < 1e-4;
}

// Closed-form reference for 40 degree pitch saturated at 35 degrees.
void testValley() {
    TiltGravityConductor engine;
    MotionData sample;
    sample.orientationValid = true;
    sample.orientationHome = Eigen::Quaternionf(0.93969262f, 0, 0.34202014f, 0);
    check(engine.update(sample), "first pose");
    check(near(engine.get_heightMatrix()(1, 1), 0.323366), "centered valley");
    sample.timestamp_us = 100000;
    check(engine.update(sample), "second pose");
    const double speed = 20 * std::sin(35 * 3.141592653589793 / 180) / 5;
    const double x = 2 + speed * (0.1 - (1 - std::exp(-0.5)) / 5);
    check(near(engine.get_cursor().position.x(), x), "pitch displacement");
    check(near(engine.get_cursor().velocity.x(), speed * (1 - std::exp(-0.5))), "speed");
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            const double dx = col + 0.5 - x;
            const double dy = 1.5 - row;
            const double expected = 1 - std::exp(-(dx * dx + dy * dy) / 1.28);
            check(near(engine.get_heightMatrix()(row, col), expected), "sampled valley");
        }
    }
    sample.orientationHome.setIdentity();
    sample.timestamp_us += 60000;
    engine.update(sample);
    check(near(engine.get_filteredTilt_deg().x(), 35 / std::exp(1.0)), "tilt smoothing");
}

// Exercise wrap, late delivery, missing pose, gaps and reference changes.
void testStream() {
    TiltGravityConductor engine;
    MotionData sample;
    sample.timestamp_us = 0xffffffffu - 9999;
    check(!engine.update(sample) && !engine.hasValidOutput(), "no Home");
    sample.orientationValid = true;
    sample.orientationHome = Eigen::Quaternionf(-2, -1, 0, 0);
    sample.timestamp_us += 5000;
    engine.update(sample);
    sample.timestamp_us += 10000;
    check(engine.update(sample) && near(engine.get_deltaTime(), 0.01), "timestamp wrap");
    check(engine.get_cursor().velocity.y() < 0, "normalized negative quaternion roll");
    const auto held = engine.get_heightMatrix();
    check(!engine.update(sample), "duplicate");
    sample.timestamp_us -= 100;
    check(!engine.update(sample), "late");
    sample.timestamp_us += 10100;
    sample.orientationHome.coeffs().setZero();
    check(!engine.update(sample) && engine.get_heightMatrix() == held, "hold invalid");
    sample.timestamp_us += 10000;
    sample.orientationHome.setIdentity();
    check(engine.update(sample) && engine.get_deltaTime() == 0, "re-prime");
    sample.timestamp_us += 300000;
    check(engine.update(sample) && engine.get_heightMatrix() == held, "long gap");
    sample.timestamp_us += 10000;
    sample.gapBefore = true;
    check(engine.update(sample) && engine.get_deltaTime() == 0, "packet gap");
    sample.timestamp_us += 10000;
    sample.gapBefore = false;
    ++sample.homeId;
    check(engine.update(sample) && engine.get_cursor().velocity.isZero(), "Home reset");
    engine.reset();
    check(!engine.hasValidOutput(), "explicit reset");
}

// Exercise a surface-only override and wall sliding without drag.
class Ramp : public ConductorEngine {
public:
    void slide() {
        cursor_.position = Vector2(3.99f, 2);
        cursor_.velocity = Vector2(1, 1);
        integrateCursor(Vector2(0, 2), 0.1f);
    }

protected:
    float evaluateSurface(float x, float y) const override { return (x + 2 * y) / 12; }
};

// A direct renderer can bypass cursor physics and surface sampling.
class Pattern : public ConductorEngine {
public:
    bool incomplete = false;

protected:
    void generateHeightMatrix() override {
        if (!incomplete) {
            nextHeightMatrix_.setConstant(2);
        }
        nextHeightMatrix_(0, 0) = -1;
    }
};

void testPatterns() {
    using Mode = TestPatternConductor::Pattern;
    TestPatternConductor p;
    const auto& h = p.get_heightMatrix();
    check(p.setAmplitude(0.5f) && p.setPeriod(1), "configure pattern");
    check(!p.setPeriod(0) && !p.setAmplitude(1.1f) &&
          !p.setAmplitude(std::numeric_limits<float>::quiet_NaN()), "reject invalid pattern settings");
    check(p.update(0) && h.isZero(), "wave starts down");
    check(p.update(200000) && near(h(0, 0), 0.5) && near(h(3, 1), 0), "wave left");
    check(p.update(400000) && near(h(3, 1), 0.5), "wave travels right");
    check(!p.update(400000) && p.update(800000) && near(h(3, 1), 0.5), "pause on gap");

    p.setPattern(Mode::FLAT);
    ConductorEngine& engine = p;
    check(engine.update(MotionData{}) && h.isConstant(0.5f), "flat without orientation");
    p.setPattern(Mode::SEQUENTIAL);
    for (uint32_t i = 0; i <= 16; ++i) {
        check(p.update(0xffff0000u + i * 62500u) && near(h.sum(), 0.5) &&
              near(h((i / 4) % 4, i % 4), 0.5), "row order and timer wrap");
    }
    p.setPattern(Mode::DIAGONAL_WAVE);
    check(p.update(0) && p.update(200000) && h(0, 0) > h(0, 1) &&
          h(0, 1) == h(1, 0) && h(3, 3) == 0, "diagonal front");
    p.setPattern(Mode::RIPPLE);
    check(p.update(0) && p.update(250000) && h(1, 1) > 0 &&
          h(1, 1) == h(2, 2) && h(0, 0) == 0, "ripple from center");
    p.setPattern(Mode::BREATHING);
    check(p.update(0) && p.update(250000) && p.update(500000) &&
          h.isConstant(0.5f), "breathing peak");
    p.reset();
    check(!p.hasValidOutput() && p.update(500000) && h.isZero(), "pattern reset");
}

void testOverrides() {
    Ramp ramp;
    MotionData sample;
    ramp.update(sample);
    check(near(ramp.get_heightMatrix()(0, 0), 7.5 / 12), "high Y first");
    check(near(ramp.get_heightMatrix()(3, 3), 4.5 / 12), "high X last");
    ramp.setPhysics({1, 0});
    ramp.slide();
    check(ramp.get_cursor().position.isApprox(Eigen::Vector2f(4, 2.11f), 1e-5f), "wall");
    check(ramp.get_cursor().velocity.isApprox(Eigen::Vector2f(0, 1.2f), 1e-5f), "slide");

    Pattern pattern;
    ConductorEngine& engine = pattern;
    check(engine.update(sample), "direct matrix");
    const auto frame = engine.get_heightMatrix();
    check(frame(0, 0) == 0 && frame(1, 1) == 1, "clamping");
    pattern.incomplete = true;
    ++sample.timestamp_us;
    check(!engine.update(sample) && engine.get_heightMatrix() == frame, "atomic publish");
}
}  // namespace

// Shared entry point for the Arduino sketch and desktop executable.
int runConductorTests() {
    failures = 0;
    testValley();
    testStream();
    testOverrides();
    testPatterns();
    return failures;
}

#ifndef ARDUINO
int main() {
    const int count = runConductorTests();
    std::printf("Conductor test failures: %d\n", count);
    return count == 0 ? 0 : 1;
}
#endif
