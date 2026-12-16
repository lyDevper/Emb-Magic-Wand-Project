#include "Estimator.h"

#include <cmath>

namespace {
constexpr float gravity_mps2 = 9.78323f; // g at Bangkok
constexpr float minHorizontalProjection = 0.1f;
constexpr uint32_t halfClockRange_us = uint32_t{1} << 31;

// Normalizing a zero or nonfinite quaternion cannot yield a usable rotation.
bool usableRotation(const Eigen::Quaternionf& rotation) {
    const float normSquared = rotation.squaredNorm();
    return std::isfinite(normSquared) && normSquared > 1e-12f;
}
}  // namespace

// Configure only the enabled filters. The driver keeps its own setup and calibration.
bool Estimator::begin(const Config& config) {
    reset();
    ready_ = false;
    if (!usableRotation(config.qSensorFromWand) || !zupt_.configure(config.zupt)) {
        return false;
    }

    using Type = ButterworthFilter::Type;
    if (config.enableLPF && !accelerationLPF_.configure(
            Type::LowPass, config.accelerationCutoff_Hz, config.sampleRate_Hz)) {
        return false;
    }
    if (config.enableHPF && !velocityHPF_.configure(
            Type::HighPass, config.velocityCutoff_Hz, config.sampleRate_Hz)) {
        return false;
    }

    config_ = config;
    config_.qSensorFromWand.normalize();
    ready_ = true;
    return true;
}

// Read only the four measurements used by the estimator.
bool Estimator::update() {
    if (!ready_) {
        return false;
    }
    if (!imu_.updateRead()) {
        expireIfStale(micros());
        return false;
    }
    return processSample(imu_.get_timestamp_us(), imu_.get_orientation(),
                         imu_.get_linearAcceleration(), imu_.get_angularRate(),
                         imu_.hasValidLinearAcceleration());
}

// Replay uses the same timing, frame conventions and state as a live read.
bool Estimator::update(const IMUDriver::SensorData& sample) {
    if (!ready_) {
        return false;
    }
    return processSample(sample.timestamp_us, sample.orientation, sample.linearAcceleration_g,
                         sample.angularRate_degPerSec, sample.linearAccelerationValid);
}

// Velocity estimation =========================================================

bool Estimator::processSample(uint32_t timestamp_us, const Eigen::Quaternionf& orientation,
                              const Eigen::Vector3f& acceleration_g, const Eigen::Vector3f& gyro_dps,
                              bool accelerationValid) {
    // 1. Unsigned subtraction handles micros() rollover. Ignore old or repeated samples.
    const uint32_t elapsed_us = timestamp_us - timestamp_us_;
    if (hasSample_ && (elapsed_us == 0 || elapsed_us >= halfClockRange_us)) {
        return false;
    }
    if (hasSample_ && elapsed_us > config_.maximumGap_us) {
        invalidateMotion();
    }
    timestamp_us_ = timestamp_us;
    hasSample_ = true;

    // 2. Require continuous valid AHRS output through the settling period.
    if (!accelerationValid || !usableRotation(orientation)
        || !acceleration_g.allFinite() || !gyro_dps.allFinite()) {
        invalidateMotion();
        return true;
    }
    if (!settling_) {
        settlingStarted_us_ = timestamp_us;
        settling_ = true;
    }
    if (!orientationValid_ && timestamp_us - settlingStarted_us_ < config_.filterSettling_us) {
        return true;
    }
    const bool firstReading = !orientationValid_;
    deltaTime_s_ = firstReading ? 0.0f : elapsed_us * 1e-6f;

    // 3. The fork uses aircraft axes (X, -Y, -Z). Mounting only changes Wand axes.
    const Eigen::Quaternionf qAircraftFromSensor(0, 1, 0, 0);
    const Eigen::Quaternionf qWorldFromSensor = orientation.normalized() * qAircraftFromSensor;
    qWorldFromWand_ = qWorldFromSensor * config_.qSensorFromWand;
    orientationValid_ = true;

    // 4. The driver already removed gravity. Rotate sensor g into World m/s².
    accelerationWorld_ = qWorldFromSensor * (acceleration_g * gravity_mps2);

    // 5. Detect rest before smoothing, even when automatic correction is disabled.
    zupt_.update(accelerationWorld_, gyro_dps, deltaTime_s_);

    // 6. Seed the low-pass filter from the first usable measurement.
    filteredAccelerationWorld_ = accelerationWorld_;
    if (config_.enableLPF) {
        if (firstReading) {
            accelerationLPF_.reset(accelerationWorld_);
        }
        filteredAccelerationWorld_ = accelerationLPF_.update(accelerationWorld_);
    }
    if (!velocityValid_) {
        return true;  // Only confirmStopped() establishes the initial condition.
    }

    // 7. Euler integration uses measured time, independent of the filter sample rate.
    integratedVelocityWorld_ += filteredAccelerationWorld_ * deltaTime_s_;

    // 8. High-pass filtering affects the output only. Never feed it into the integral.
    velocityWorld_ = integratedVelocityWorld_;
    if (config_.enableHPF) {
        velocityWorld_ = velocityHPF_.update(integratedVelocityWorld_);
    }

    // 9. Hold zero on every confirmed quiet sample.
    velocityBeforeStopWorld_.setZero();
    zuptApplied_ = config_.enableZUPT && zupt_.isStationary();
    if (zuptApplied_) {
        applyZeroVelocityUpdate();
    }
    return true;
}

// Stop and recovery ==========================================================

// Initialize at known rest or correct a manual stop without losing a prior automatic prediction.
bool Estimator::confirmStopped() {
    if (!orientationValid_) {
        return false;
    }
    if (!zuptApplied_) {
        applyZeroVelocityUpdate();
    }
    velocityValid_ = true;
    return true;
}

// Reseed both histories so the previous gesture cannot reappear after a stop.
void Estimator::applyZeroVelocityUpdate() {
    velocityBeforeStopWorld_ = velocityWorld_;
    integratedVelocityWorld_.setZero();
    velocityWorld_.setZero();
    velocityHPF_.reset(Eigen::Vector3f::Zero());
    accelerationLPF_.reset(accelerationWorld_);
}

// Check freshness even when the driver has no new sample.
void Estimator::expireIfStale(uint32_t now_us) {
    const uint32_t age_us = now_us - timestamp_us_;
    if (settling_ && age_us > config_.maximumGap_us && age_us < halfClockRange_us) {
        invalidateMotion();
    }
}

// Keep the time watermark and captured references through a temporary dropout.
void Estimator::invalidateMotion() {
    settling_ = false;
    orientationValid_ = false;
    velocityValid_ = false;
    zuptApplied_ = false;
    deltaTime_s_ = 0.0f;
    qWorldFromWand_.setIdentity();
    accelerationWorld_.setZero();
    filteredAccelerationWorld_.setZero();
    integratedVelocityWorld_.setZero();
    velocityWorld_.setZero();
    velocityBeforeStopWorld_.setZero();
    zupt_.reset();
}

// A driver restart changes the fusion reference. Keep the filter configuration.
void Estimator::reset() {
    invalidateMotion();
    timestamp_us_ = 0;
    hasSample_ = false;
    homeSet_ = false;
    leveledHomeSet_ = false;
}

// Reference frames ===========================================================

// Keep the full pose and build a second, gravity-aligned basis from the tip direction.
bool Estimator::setHome() {
    if (!orientationValid_) {
        return false;
    }
    qWorldFromHome_ = qWorldFromWand_;
    homeSet_ = true;

    const Eigen::Vector3f forward = qWorldFromHome_ * Eigen::Vector3f::UnitX();
    const Eigen::Vector3f up = -Eigen::Vector3f::UnitZ();  // World Z points down.
    const Eigen::Vector3f horizontalForward = forward - forward.dot(up) * up;
    const float horizontalLength = horizontalForward.norm();
    leveledHomeSet_ = horizontalLength >= minHorizontalProjection;
    if (leveledHomeSet_) {
        Eigen::Matrix3f worldFromLeveledHome;
        worldFromLeveledHome.col(0) = horizontalForward / horizontalLength;
        worldFromLeveledHome.col(1) = up.cross(worldFromLeveledHome.col(0));
        worldFromLeveledHome.col(2) = up;
        qWorldFromLeveledHome_ = Eigen::Quaternionf(worldFromLeveledHome).normalized();
    }
    return true;
}

// Inverse reference rotations express Wand orientation in the captured basis.
Eigen::Quaternionf Estimator::get_orientationHome() const {
    if (!hasHome()) return Eigen::Quaternionf::Identity();
    return qWorldFromHome_.conjugate() * qWorldFromWand_;
}

Eigen::Quaternionf Estimator::get_orientationLeveledHome() const {
    if (!hasLeveledHome()) return Eigen::Quaternionf::Identity();
    return qWorldFromLeveledHome_.conjugate() * qWorldFromWand_;
}

// Rotate World vectors only when the application requests a local view.
Eigen::Vector3f Estimator::get_linearAccelerationWand() const {
    return qWorldFromWand_.conjugate() * accelerationWorld_;
}

Eigen::Vector3f Estimator::get_linearAccelerationHome() const {
    if (!hasHome()) return Eigen::Vector3f::Zero();
    return qWorldFromHome_.conjugate() * accelerationWorld_;
}

Eigen::Vector3f Estimator::get_linearAccelerationLeveledHome() const {
    if (!hasLeveledHome()) return Eigen::Vector3f::Zero();
    return qWorldFromLeveledHome_.conjugate() * accelerationWorld_;
}

Eigen::Vector3f Estimator::get_velocityWand() const {
    return qWorldFromWand_.conjugate() * velocityWorld_;
}

Eigen::Vector3f Estimator::get_velocityHome() const {
    if (!hasHome()) return Eigen::Vector3f::Zero();
    return qWorldFromHome_.conjugate() * velocityWorld_;
}

Eigen::Vector3f Estimator::get_velocityLeveledHome() const {
    if (!hasLeveledHome()) return Eigen::Vector3f::Zero();
    return qWorldFromLeveledHome_.conjugate() * velocityWorld_;
}
