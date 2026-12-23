#pragma once

#include "ConductorEngine.h"

// Bench patterns need only a timestamp. Call update(micros()) at e.g. 25 Hz.
// The engine pauses the pattern across sample gaps longer than 250 ms.
class TestPatternConductor : public ConductorEngine {
public:
    enum class Pattern { FLAT, SEQUENTIAL, WAVE, DIAGONAL_WAVE, RIPPLE, BREATHING };

    using ConductorEngine::update;
    bool update(uint32_t timestamp_us);

    // Selecting a pattern restarts it. Amplitude and period retain their values.
    void setPattern(Pattern pattern);
    bool setAmplitude(float amplitude);  // Peak normalized height, 0 to 1.
    bool setPeriod(float seconds);       // One full cycle, including all 16 steps.

protected:
    void generateHeightMatrix() override;
    void onReset() override { elapsed_us_ = 0; }

private:
    Pattern pattern_ = Pattern::WAVE;
    float amplitude_ = 0.25f;
    uint32_t period_us_ = 3000000;
    uint32_t elapsed_us_ = 0;
};
