#include "TestPatternConductor.h"

#include <cmath>

namespace {
constexpr float pi = 3.14159265f;

// One smooth rise and fall, as in the Theater Stage web controller.
float bump(float time, float start, float duration) {
    const float x = (time - start) / duration;
    return x <= 0 || x >= 1 ? 0 : std::sin(pi * x);
}
}

bool TestPatternConductor::update(uint32_t timestamp_us) {
    MotionData sample;
    sample.timestamp_us = timestamp_us;
    return ConductorEngine::update(sample);
}

void TestPatternConductor::setPattern(Pattern pattern) {
    pattern_ = pattern;
    reset();
}

bool TestPatternConductor::setAmplitude(float amplitude) {
    if (!std::isfinite(amplitude) || amplitude < 0 || amplitude > 1) return false;
    amplitude_ = amplitude;
    return true;
}

bool TestPatternConductor::setPeriod(float seconds) {
    const double us = std::round(seconds * 1e6);
    if (!std::isfinite(us) || us < 1 || us > UINT32_MAX) return false;
    elapsed_us_ = static_cast<uint32_t>(elapsed_us_ * us / period_us_);
    period_us_ = static_cast<uint32_t>(us);
    return true;
}

void TestPatternConductor::generateHeightMatrix() {
    // Recover whole microseconds so repeated steps land on exact channel boundaries.
    const uint32_t dt_us = std::lround(get_deltaTime() * 1e6f);
    elapsed_us_ = (uint64_t(elapsed_us_) + dt_us) % period_us_;
    const float t = float(elapsed_us_) / period_us_;

    if (pattern_ == Pattern::FLAT) {
        nextHeightMatrix_.setConstant(amplitude_);
        return;
    }
    if (pattern_ == Pattern::SEQUENTIAL) {
        const int index = uint64_t(elapsed_us_) * 16 / period_us_;
        nextHeightMatrix_.setZero();
        nextHeightMatrix_(index / 4, index % 4) = amplitude_;
        return;
    }
    if (pattern_ == Pattern::BREATHING) {
        nextHeightMatrix_.setConstant(amplitude_ * 0.5f * (1 - std::cos(2 * pi * t)));
        return;
    }

    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            float height;
            if (pattern_ == Pattern::WAVE) {
                height = bump(t, col * 0.2f, 0.4f);
            } else if (pattern_ == Pattern::DIAGONAL_WAVE) {
                height = bump(t * 2.6f, (row + col) * 0.25f, 1.0f);
            } else {
                const float x = col - 1.5f;
                const float y = row - 1.5f;
                height = bump(t * 2.1f, std::sqrt(x * x + y * y) * 0.5f, 0.9f);
            }
            nextHeightMatrix_(row, col) = amplitude_ * height;
        }
    }
}
