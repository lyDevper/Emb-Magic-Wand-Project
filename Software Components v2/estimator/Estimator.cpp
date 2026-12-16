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
    if (!isUsableRotation(config_.qSensorFromWand)) {
        return;
    }
    config_.qSensorFromWand.normalize();
    using Type = ButterworthFilter::Type;
    configValid_ = detector_.configure(config_.zupt)
        && (!config_.enableLPF || accelerationLPF_.configure(
            Type::LowPass, config_.accelerationCutoff_Hz, config_.sampleRate_Hz))
        && (!config_.enableHPF || velocityHPF_.configure(
            Type::HighPass, config_.velocityCutoff_Hz, config_.sampleRate_Hz));
}

// Consume the driver's AHRS output, predict velocity, and optionally correct at a stop.
bool Estimator::update(const IMUDriver::SensorData& sample) {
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

    if (!configValid_ || !sample.linearAccelerationValid || !sample.linearAcceleration_g.allFinite()
        || !sample.angularRate_degPerSec.allFinite() || !isUsableRotation(sample.orientation)) {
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
    // The driver already removed gravity in sensor axes. Mounting affects the wand pose only.
    const bool firstUsable = !estimate_.attitudeValid;
    estimate_.elapsed_s = firstUsable ? 0.0f : elapsed_us * secondsPerMicrosecond;
    estimate_.qWorldFromWand = qWorldFromSensor * config_.qSensorFromWand;
    estimate_.attitudeValid = true;
    estimate_.linearAccelWorld_mps2 = qWorldFromSensor * (sample.linearAcceleration_g * gravity_mps2);
    estimate_.likelyStopped = detector_.update(estimate_.linearAccelWorld_mps2,
                                               sample.angularRate_degPerSec, estimate_.elapsed_s);

    if (firstUsable) {
        accelerationLPF_.reset(estimate_.linearAccelWorld_mps2);
    }
    estimate_.filteredAccelWorld_mps2 = estimate_.linearAccelWorld_mps2;
    if (config_.enableLPF) {
        estimate_.filteredAccelWorld_mps2 = accelerationLPF_.update(estimate_.linearAccelWorld_mps2);
    }
    if (estimate_.velocityValid) {
        updateVelocity();
    }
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
    zeroVelocity();
    estimate_.velocityValid = false;
    estimate_.velocityMode = VelocityMode::Uninitialized;
    estimate_.zuptApplied = false;
    estimate_.velocityBeforeStopWorld_mps.setZero();
    publishFrameViews();
    return true;
}

// Euler integrates acceleration only. High-pass feedback stays inside the filter.
void Estimator::updateVelocity() {
    estimate_.integratedVelocityWorld_mps += estimate_.filteredAccelWorld_mps2 * estimate_.elapsed_s;
    estimate_.velocityWorld_mps = estimate_.integratedVelocityWorld_mps;
    if (config_.enableHPF) {
        estimate_.velocityWorld_mps = velocityHPF_.update(estimate_.integratedVelocityWorld_mps);
    }

    estimate_.velocityMode = VelocityMode::DeadReckoning;
    estimate_.velocityBeforeStopWorld_mps.setZero();
    estimate_.zuptApplied = config_.enableZUPT && estimate_.likelyStopped;
    if (estimate_.zuptApplied) {
        estimate_.velocityBeforeStopWorld_mps = estimate_.velocityWorld_mps;
        zeroVelocity();
    }
}

// Reset both histories together so a previous gesture cannot leak into the next one.
void Estimator::zeroVelocity() {
    estimate_.integratedVelocityWorld_mps.setZero();
    estimate_.velocityWorld_mps.setZero();
    velocityHPF_.reset(Eigen::Vector3f::Zero());
    accelerationLPF_.reset(estimate_.linearAccelWorld_mps2);
    estimate_.velocityMode = VelocityMode::ZeroVelocityUpdate;
}

// Only explicit confirmation may initialize velocity. Repeated confirmations are idempotent.
bool Estimator::confirmStopped() {
    if (!estimate_.attitudeValid) {
        return false;
    }
    if (estimate_.velocityMode != VelocityMode::ZeroVelocityUpdate) {
        estimate_.velocityBeforeStopWorld_mps = estimate_.velocityWorld_mps;
        zeroVelocity();
        estimate_.velocityValid = true;
        publishFrameViews();
    }
    return true;
}

const Estimate& Estimator::latest() const {
    return estimate_;
}

void Estimator::reset() {
    invalidateAttitude();
    estimate_.timestamp_us = 0;
    hasSample_ = false;
    hasHome_ = false;
    hasLeveledHome_ = false;
}

// Retain the time watermark and captured frames. Filters reseed on recovery and confirmation.
void Estimator::invalidateAttitude() {
    const uint32_t timestamp_us = estimate_.timestamp_us;
    estimate_ = Estimate{};
    estimate_.timestamp_us = timestamp_us;
    settling_ = false;
    detector_.reset();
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
