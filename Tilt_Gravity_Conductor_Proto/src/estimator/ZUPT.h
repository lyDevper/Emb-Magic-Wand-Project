#pragma once

#include <ArduinoEigenDense.h>
#include <cmath>

// Detect apparent rest. Smooth constant-speed motion can also look quiet.
class ZUPT {
public:
    struct Config {
        float accelerationThreshold_mps2 = 0.20f;
        float gyroThreshold_degPerSec = 3.0f;
        float minimumRestTime_s = 0.20f;
    };

    // Start a new observation window when thresholds change.
    bool configure(const Config& config) {
        if (!positive(config.accelerationThreshold_mps2) || !positive(config.gyroThreshold_degPerSec)
            || !positive(config.minimumRestTime_s)) {
            return false;
        }
        config_ = config;
        reset();
        return true;
    }

    // Count only intervals bounded by two quiet samples, using unfiltered inputs.
    bool update(const Eigen::Vector3f& acceleration_mps2,
                const Eigen::Vector3f& angularRate_degPerSec, float elapsed_s) {
        const bool quiet = acceleration_mps2.norm() < config_.accelerationThreshold_mps2
                        && angularRate_degPerSec.norm() < config_.gyroThreshold_degPerSec;
        if (!quiet || !std::isfinite(elapsed_s) || elapsed_s < 0.0f) {
            reset();
            return false;
        }

        if (wasQuiet_ && !isStationary()) {
            quietTime_s_ += elapsed_s;
        }
        wasQuiet_ = true;
        return isStationary();
    }

    // Allow half a microsecond for rounding of the driver's integer timestamps.
    bool isStationary() const {
        return wasQuiet_ && quietTime_s_ + 0.5e-6 >= config_.minimumRestTime_s;
    }

    // Discard evidence after motion or a discontinuity.
    void reset() {
        quietTime_s_ = 0.0;
        wasQuiet_ = false;
    }

private:
    static bool positive(float value) {
        return std::isfinite(value) && value > 0.0f;
    }

    Config config_;
    double quietTime_s_ = 0.0;
    bool wasQuiet_ = false;
};
