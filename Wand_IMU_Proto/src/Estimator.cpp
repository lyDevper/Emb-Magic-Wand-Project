#include "Estimator.h"

#include <cmath>

namespace {
constexpr float gravity_mps2 = 9.80665f;
constexpr float secondsPerMicrosecond = 1e-6f;
constexpr float minHorizontalProjection = 0.1f;
constexpr uint32_t halfClockRange_us = uint32_t{1} << 31;

// Reject invalid or effectively zero quaternions before normalizing.
bool isUsableRotation(const Eigen::Quaternionf& rotation) {
    const float squaredNorm = rotation.squaredNorm();
    return std::isfinite(squaredNorm) && squaredNorm > 1e-12f;
}
}  // namespace

Estimator::Estimator() : Estimator(Config{}) {}

Estimator::Estimator(const Config& config) : config_(config) {
    if (isUsableRotation(config_.qSensorFromWand)) {
        config_.qSensorFromWand.normalize();
    }
}

// Update the attitude and acceleration first, then express the integrated velocity.
bool Estimator::update(const IMUDriver::SampleData& sample) {
    const uint32_t elapsed_us = sample.timestamp_us - estimate_.timestamp_us;
    // Unsigned subtraction handles micros() rollover. The upper half denotes older samples.
    if (hasSample_ && (elapsed_us == 0 || elapsed_us >= halfClockRange_us)) {
        return false;
    }
    if (hasSample_ && elapsed_us > config_.maximumGap_us) {
        invalidateAttitude();
    }
    hasSample_ = true;
    estimate_.timestamp_us = sample.timestamp_us;

    if (!sample.linearAccelerationValid || !sample.linearAcceleration_g.allFinite()
        || !isUsableRotation(sample.orientation) || !isUsableRotation(config_.qSensorFromWand)) {
        invalidateAttitude();
        return true;
    }
    if (!settling_) {
        usableSince_us_ = sample.timestamp_us;
        settling_ = true;
    }
    if (!estimate_.attitudeValid && sample.timestamp_us - usableSince_us_ < config_.filterSettling_us) {
        return true;
    }

    // The fork's quaternion expects aircraft body axes. Convert sensor axes
    // (X, Y, Z) to aircraft axes (X, -Y, -Z) by rotating 180 degrees around X.
    const Eigen::Quaternionf qAircraftFromSensor(0.0f, 1.0f, 0.0f, 0.0f);
    const Eigen::Quaternionf qWorldFromSensor = sample.orientation.normalized() * qAircraftFromSensor;
    const Eigen::Vector3f acceleration_mps2 =
        (qWorldFromSensor * sample.linearAcceleration_g) * gravity_mps2;

    estimate_.qWorldFromWand = qWorldFromSensor * config_.qSensorFromWand;
    estimate_.attitudeValid = true;
    integrateVelocity(acceleration_mps2, elapsed_us);
    estimate_.linearAccelWorld_mps2 = acceleration_mps2;
    publishFrameViews();
    return true;
}

// Apply the same gap rule when the driver stops providing samples entirely.
void Estimator::expireIfStale(uint32_t now_us) {
    const uint32_t elapsed_us = now_us - estimate_.timestamp_us;
    if (hasSample_ && elapsed_us > config_.maximumGap_us && elapsed_us < halfClockRange_us) {
        invalidateAttitude();
    }
}

// Keep the full pose and build a second, gravity-aligned basis from the tip direction.
bool Estimator::setHome() {
    if (!estimate_.attitudeValid) {
        return false;
    }
    qWorldFromHome_ = estimate_.qWorldFromWand;
    hasHome_ = true;

    const Eigen::Vector3f forward = qWorldFromHome_ * Eigen::Vector3f::UnitX();
    const Eigen::Vector3f up = -Eigen::Vector3f::UnitZ();  // World Z points down.
    const Eigen::Vector3f horizontalForward = forward - forward.dot(up) * up;
    const float horizontalLength = horizontalForward.norm();
    hasLeveledHome_ = horizontalLength >= minHorizontalProjection;
    if (hasLeveledHome_) {
        Eigen::Matrix3f worldFromLeveledHome;
        worldFromLeveledHome.col(0) = horizontalForward / horizontalLength;
        worldFromLeveledHome.col(1) = up.cross(worldFromLeveledHome.col(0));
        worldFromLeveledHome.col(2) = up;
        qWorldFromLeveledHome_ = Eigen::Quaternionf(worldFromLeveledHome).normalized();
    }
    publishFrameViews();
    return true;
}

// The current acceleration is the first endpoint for the next integration step.
bool Estimator::startVelocityFromRest() {
    if (!estimate_.attitudeValid) {
        return false;
    }
    velocityStarted_us_ = estimate_.timestamp_us;
    estimate_.velocityWorld_mps.setZero();
    estimate_.velocityValid = true;
    publishFrameViews();
    return true;
}

const Estimate& Estimator::latest() const {
    return estimate_;
}

void Estimator::reset() {
    estimate_ = Estimate{};
    hasSample_ = false;
    settling_ = false;
    hasHome_ = false;
    hasLeveledHome_ = false;
}

// Keep the captured references through short dropouts in the same sensor session.
void Estimator::invalidateAttitude() {
    settling_ = false;
    if (!estimate_.attitudeValid) {
        return;
    }
    estimate_.attitudeValid = false;
    estimate_.velocityValid = false;
    estimate_.linearAccelWorld_mps2.setZero();
    estimate_.velocityWorld_mps.setZero();
    publishFrameViews();
}

// Integrate the mean of the previous and current acceleration over the sample interval.
void Estimator::integrateVelocity(const Eigen::Vector3f& acceleration_mps2, uint32_t elapsed_us) {
    if (!estimate_.velocityValid) {
        return;
    }
    if (estimate_.timestamp_us - velocityStarted_us_ > config_.velocityWindow_us) {
        estimate_.velocityValid = false;
        estimate_.velocityWorld_mps.setZero();
        return;
    }
    const float elapsed_s = elapsed_us * secondsPerMicrosecond;
    estimate_.velocityWorld_mps +=
        0.5f * elapsed_s * (estimate_.linearAccelWorld_mps2 + acceleration_mps2);
}

// Rotate the same world velocity into the available frames.
void Estimator::publishFrameViews() {
    estimate_.homeValid = estimate_.attitudeValid && hasHome_;
    estimate_.leveledHomeValid = estimate_.attitudeValid && hasLeveledHome_;
    estimate_.qHomeFromWand.setIdentity();
    estimate_.qLeveledHomeFromWand.setIdentity();
    estimate_.velocityWand_mps.setZero();
    estimate_.velocityHome_mps.setZero();
    estimate_.velocityLeveledHome_mps.setZero();

    if (estimate_.homeValid) {
        estimate_.qHomeFromWand = qWorldFromHome_.conjugate() * estimate_.qWorldFromWand;
    }
    if (estimate_.leveledHomeValid) {
        estimate_.qLeveledHomeFromWand = qWorldFromLeveledHome_.conjugate() * estimate_.qWorldFromWand;
    }
    if (!estimate_.velocityValid) {
        return;
    }
    estimate_.velocityWand_mps = estimate_.qWorldFromWand.conjugate() * estimate_.velocityWorld_mps;
    if (estimate_.homeValid) {
        estimate_.velocityHome_mps = qWorldFromHome_.conjugate() * estimate_.velocityWorld_mps;
    }
    if (estimate_.leveledHomeValid) {
        estimate_.velocityLeveledHome_mps =
            qWorldFromLeveledHome_.conjugate() * estimate_.velocityWorld_mps;
    }
}
