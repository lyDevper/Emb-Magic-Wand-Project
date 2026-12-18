#pragma once

#include <ArduinoEigenDense.h>
#include <cmath>

// First-order causal Butterworth filter with independent histories on each axis.
class ButterworthFilter {
public:
    enum class Type { LowPass, HighPass };

    // Prewarp the cutoff for the bilinear transform. Reject invalid frequencies.
    bool configure(Type type, float cutoff_Hz, float sampleRate_Hz) {
        if (!std::isfinite(sampleRate_Hz) || !(cutoff_Hz > 0 && cutoff_Hz < sampleRate_Hz * 0.5f)) {
            return false;
        }

        constexpr float pi = 3.14159265f;
        const float k = std::tan(pi * cutoff_Hz / sampleRate_Hz);
        const float denominator = 1.0f + k;
        a1_ = (k - 1.0f) / denominator;
        if (type == Type::LowPass) {
            b0_ = b1_ = k / denominator;
        } else {
            b0_ = 1.0f / denominator;
            b1_ = -b0_;
        }
        reset(Eigen::Vector3f::Zero());
        return true;
    }

    // y[k] = b0 x[k] + b1 x[k-1] - a1 y[k-1].
    Eigen::Vector3f update(const Eigen::Vector3f& input) {
        previousOutput_ = b0_ * input + b1_ * previousInput_ - a1_ * previousOutput_;
        previousInput_ = input;
        return previousOutput_;
    }

    // Seed at steady state. A high-pass filter rejects a constant input.
    void reset(const Eigen::Vector3f& seed) {
        previousInput_ = seed;
        previousOutput_ = seed;
        if (b1_ < 0.0f) {
            previousOutput_.setZero();
        }
    }

private:
    float b0_ = 1.0f;
    float b1_ = 0.0f;
    float a1_ = 0.0f;
    Eigen::Vector3f previousInput_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f previousOutput_ = Eigen::Vector3f::Zero();
};
