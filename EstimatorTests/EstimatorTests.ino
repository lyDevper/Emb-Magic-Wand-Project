// Run Build.ps1 to stage the production estimator with this standalone sketch.
#include "src/estimator/Estimator.h"
#include <cstdio>

namespace {
using Eigen::Vector3f;
using Sample = IMUDriver::SensorData;
int failures = 0;
IMUDriver imu;  // Replay tests never initialize the hardware.

// Keep failures visible even when multiple profiles are tested in one run.
void check(bool passed, int line) {
    if (!passed) {
        ++failures;
        printf("FAIL line %d\n", line);
    }
}
#define CHECK(condition) check((condition), __LINE__)

Sample restingSample() {
    Sample sample;
    sample.linearAccelerationValid = true;
    return sample;
}

// Inject an X acceleration in m/s² at the driver's sensor-axis boundary.
void advance(Estimator& estimator, Sample& sample, float acceleration, uint32_t step_us = 5000) {
    sample.timestamp_us += step_us;
    sample.linearAcceleration_g.x() = acceleration / 9.80665f;
    CHECK(estimator.update(sample));
}

// Closed-form unit step: the transient is multiplied by the pole on every sample.
void testFilters() {
    using Type = ButterworthFilter::Type;
    ButterworthFilter low, high;
    CHECK(!low.configure(Type::LowPass, 50, 100));
    CHECK(!high.configure(Type::HighPass, 0, 200));
    for (int rate : {100, 200}) {
        CHECK(low.configure(Type::LowPass, 15, rate));
        CHECK(high.configure(Type::HighPass, 0.1f, rate));
        const double kLow = std::tan(3.141592653589793 * 15 / rate);
        const double kHigh = std::tan(3.141592653589793 * 0.1 / rate);
        double lowError = 1 / (1 + kLow);
        double highOutput = 1 / (1 + kHigh);
        for (int i = 0; i < rate * 15; ++i) {
            const Vector3f lp = low.update(Vector3f::UnitY());
            const Vector3f hp = high.update(Vector3f::UnitZ());
            CHECK((lp - Vector3f::UnitY() * float(1 - lowError)).norm() < 2e-5f);
            CHECK((hp - Vector3f::UnitZ() * float(highOutput)).norm() < 2e-5f);
            lowError *= (1 - kLow) / (1 + kLow);
            highOutput *= (1 - kHigh) / (1 + kHigh);
        }
        CHECK(highOutput < 0.0001);
    }
}

// An interrupted pause and equality at either threshold must restart the timer.
void testDetector() {
    ZUPT detector;
    const Vector3f still = Vector3f::Zero();
    CHECK(!detector.update(still, still, 0));
    CHECK(!detector.update(still, still, 0.19f));
    CHECK(!detector.update(0.2f * Vector3f::UnitX(), still, 0.01f));
    CHECK(!detector.update(still, still, 0.1f));
    CHECK(!detector.update(still, still, 0.1f));
    CHECK(detector.update(still, still, 0.1f));
    CHECK(!detector.update(still, 3 * Vector3f::UnitZ(), 0.01f));
}

// Check the first integrated step independently, then stop and restart each profile.
void testProfiles() {
    for (int mask = 0; mask < 8; ++mask) {
        Estimator::Config config;
        config.filterSettling_us = 0;
        config.enableLPF = mask & 1;
        config.enableHPF = mask & 2;
        config.enableZUPT = mask & 4;
        Estimator estimator(imu);
        CHECK(estimator.begin(config));
        Sample sample = restingSample();
        for (int i = 0; i < 45; ++i) {
            advance(estimator, sample, 0);
        }
        CHECK(estimator.isStationary() && !estimator.hasValidVelocity() && !estimator.isZUPTApplied());
        CHECK(estimator.confirmStopped());
        advance(estimator, sample, 0);
        CHECK(estimator.get_velocityWorld().isZero());
        advance(estimator, sample, 1);
        const float k = std::tan(3.14159265f * 15 / 200);
        const float accel = config.enableLPF ? k / (1 + k) : 1;
        const float gain = config.enableHPF ? 1 / (1 + std::tan(3.14159265f * 0.1f / 200)) : 1;
        const float firstVelocity = accel * 0.005f * gain;
        CHECK(std::abs(estimator.get_filteredAcceleration().x() - accel) < 1e-6f);
        CHECK(std::abs(estimator.get_velocityWorld().x() - firstVelocity) < 1e-7f);
        CHECK(estimator.setHome());
        CHECK(std::abs(estimator.get_velocityWorld().x() - firstVelocity) < 1e-7f);
        for (int i = 1; i < 200; ++i) {
            advance(estimator, sample, 1);
        }
        if (!config.enableLPF) {
            CHECK(std::abs(estimator.get_integratedVelocity().x() - 1) < 1e-5f);
            if (!config.enableHPF) {
                CHECK(std::abs(estimator.get_velocityWorld().x() - 1) < 1e-5f);
            }
        }

        for (int i = 0; i < 40; ++i) {
            advance(estimator, sample, 0);
            CHECK(!estimator.isStationary());
        }
        advance(estimator, sample, 0);
        CHECK(estimator.isStationary() && estimator.isZUPTApplied() == config.enableZUPT);
        if (!config.enableZUPT) {
            CHECK(estimator.get_velocityWorld().x() > 0.1f);
            CHECK(estimator.confirmStopped());
        }
        CHECK(estimator.get_velocityBeforeStop().x() > 0.1f);
        CHECK(estimator.get_velocityWorld().isZero() && estimator.get_integratedVelocity().isZero());
        advance(estimator, sample, 0);
        CHECK(estimator.get_velocityWorld().isZero() && estimator.isZUPTApplied() == config.enableZUPT);
        advance(estimator, sample, 1);
        CHECK(std::abs(estimator.get_velocityWorld().x() - firstVelocity) < 1e-7f);
    }
}

// Exercise the clock watermark, gap recovery, frame transforms and recapture.
void testLifecycle() {
    Estimator::Config config;
    config.filterSettling_us = 0;
    config.enableLPF = config.enableHPF = false;
    Estimator estimator(imu);
    CHECK(estimator.begin(config));
    Sample sample = restingSample();
    sample.timestamp_us = UINT32_MAX - 2000;
    CHECK(estimator.update(sample) && estimator.confirmStopped());
    advance(estimator, sample, 1, 12000);
    CHECK(std::abs(estimator.get_velocityWorld().x() - 0.012f) < 1e-6f);
    CHECK(!estimator.update(sample));
    --sample.timestamp_us;
    CHECK(!estimator.update(sample));
    ++sample.timestamp_us;
    CHECK(estimator.hasValidVelocity() && !estimator.hasHome());
    CHECK(estimator.setHome() && estimator.hasValidVelocity());
    CHECK(estimator.get_orientationHome().isApprox(Eigen::Quaternionf::Identity(), 1e-5f));
    CHECK(std::abs(estimator.get_velocityHome().x() - 0.012f) < 1e-6f);
    CHECK(estimator.hasHome() && estimator.hasLeveledHome());
    advance(estimator, sample, 0);
    CHECK(estimator.confirmStopped());

    // Aircraft yaw +90 degrees rotates sensor +X to World +Y.
    sample.orientation = Eigen::AngleAxisf(1.57079633f, Vector3f::UnitZ());
    advance(estimator, sample, 1);
    CHECK((estimator.get_linearAccelerationWorld() - Vector3f::UnitY()).norm() < 1e-5f);
    CHECK((estimator.get_velocityWorld() - 0.005f * Vector3f::UnitY()).norm() < 1e-6f);
    CHECK(std::abs(estimator.get_velocityWand().x() - 0.005f) < 1e-6f);
    CHECK(std::abs(estimator.get_velocityHome().y() + 0.005f) < 1e-6f);
    CHECK(std::abs(estimator.get_velocityLeveledHome().y() + 0.005f) < 1e-6f);
    CHECK(estimator.setHome() && estimator.hasValidVelocity());
    CHECK(estimator.get_orientationHome().isApprox(Eigen::Quaternionf::Identity(), 1e-5f));
    CHECK(std::abs(estimator.get_velocityHome().x() - 0.005f) < 1e-6f);
    CHECK(std::abs(estimator.get_velocityWorld().y() - 0.005f) < 1e-6f);
    CHECK(estimator.confirmStopped());
    advance(estimator, sample, 0, config.maximumGap_us + 1);
    CHECK(!estimator.hasValidVelocity() && estimator.confirmStopped());
    estimator.expireIfStale(sample.timestamp_us + config.maximumGap_us + 1);
    CHECK(!estimator.hasValidOrientation() && !estimator.confirmStopped());
    advance(estimator, sample, 0, 110000);
    CHECK(estimator.confirmStopped());
    advance(estimator, sample, NAN);
    CHECK(!estimator.hasValidOrientation() && !estimator.hasValidVelocity());
    sample.linearAccelerationValid = false;
    advance(estimator, sample, 0);
    CHECK(!estimator.confirmStopped());
    sample.linearAccelerationValid = true;
    sample.orientation.coeffs().setZero();
    advance(estimator, sample, 0);
    CHECK(!estimator.hasValidOrientation());
    estimator.reset();
    CHECK(!estimator.hasHome() && !estimator.hasValidVelocity());

    Estimator settling(imu);
    CHECK(settling.begin());
    sample = restingSample();
    CHECK(settling.update(sample) && !settling.confirmStopped());
    for (int i = 0; i < 30; ++i) {
        advance(settling, sample, 0, 100000);
    }
    CHECK(settling.confirmStopped());
}

// Mounting changes Wand axes only. A vertical wand has no horizontal heading.
void testFrameViews() {
    Estimator estimator(imu);
    Sample sample = restingSample();
    CHECK(!estimator.update(sample));
    Estimator::Config config;
    config.filterSettling_us = 0;
    config.accelerationCutoff_Hz = 100;
    CHECK(!estimator.begin(config));
    config.accelerationCutoff_Hz = 15;
    config.qSensorFromWand = Eigen::AngleAxisf(1.57079633f, Vector3f::UnitY());
    CHECK(estimator.begin(config));
    CHECK(!estimator.update());  // Driver has not been started.
    CHECK(estimator.update(sample) && estimator.confirmStopped());
    advance(estimator, sample, 1);
    CHECK(estimator.get_timestamp_us() == sample.timestamp_us);
    CHECK(std::abs(estimator.get_deltaTime() - 0.005f) < 1e-7f);
    CHECK(estimator.get_linearAccelerationWorld().isApprox(Vector3f::UnitX(), 1e-5f));
    CHECK(estimator.get_linearAccelerationWand().isApprox(Vector3f::UnitZ(), 1e-5f));
    CHECK(estimator.get_velocityHome().isZero());
    CHECK(estimator.setHome() && !estimator.hasLeveledHome());
    CHECK(estimator.get_linearAccelerationHome().isApprox(Vector3f::UnitZ(), 1e-5f));
    CHECK(estimator.get_linearAccelerationLeveledHome().isZero());

    sample.orientation = Eigen::AngleAxisf(1.57079633f, Vector3f::UnitY());
    advance(estimator, sample, 1);
    CHECK(estimator.setHome() && estimator.hasLeveledHome());
    CHECK(estimator.get_orientationLeveledHome().isApprox(Eigen::Quaternionf::Identity(), 1e-5f));
    CHECK(estimator.get_linearAccelerationLeveledHome().isApprox(Vector3f::UnitZ(), 1e-5f));
}
}  // namespace

#ifdef ARDUINO
void setup() {
    Serial.begin(115200);
    delay(1500);
#else
int main() {
#endif
    testFilters();
    testDetector();
    testProfiles();
    testLifecycle();
    testFrameViews();
    printf("Estimator V1: %d failures\n", failures);
#ifndef ARDUINO
    return failures != 0;
#endif
}

#ifdef ARDUINO
void loop() {}
#endif
