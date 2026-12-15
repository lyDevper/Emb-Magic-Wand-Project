#include "Estimator.h"

#include <cmath>

namespace {
constexpr float gravity_mps2 = 9.80665f;
constexpr float secondsPerMicrosecond = 1e-6f;
constexpr float minHorizontalProjection = 0.1f;
constexpr uint32_t halfClockRange_us = uint32_t{1} << 31;
constexpr uint32_t minRestSamples = 5;
constexpr float accelNoiseDensity = 0.12f;  // m/s^2 per sqrt(Hz), continuous-time model
constexpr float biasWalkDensity = 0.02f;    // m/s^2 per sqrt(s)
constexpr float initialBiasStdDev_mps2 = 0.25f;
constexpr float stopStdDev_mps = 0.03f;
constexpr float stopVariance = stopStdDev_mps * stopStdDev_mps;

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

    // The fork's linear-acceleration validity bit also signals fresh AHRS output.
    // Use specific force below and apply gravity compensation exactly once.
    if (!sample.linearAccelerationValid || !sample.acceleration_g.allFinite()
        || !sample.angularRate_degPerSec.allFinite()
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
    worldFromSensor_ = qWorldFromSensor.toRotationMatrix();
    specificForceSensor_mps2_ = sample.acceleration_g * gravity_mps2;
    estimate_.qWorldFromWand = qWorldFromSensor * config_.qSensorFromWand;
    estimate_.attitudeValid = true;
    estimate_.velocityBeforeStopWorld_mps.setZero();
    publishAcceleration();
    if (estimate_.velocityValid) {
        predictVelocity(elapsed_us * secondsPerMicrosecond);
        estimate_.velocityMode = VelocityMode::DeadReckoning;
    }
    if (updateRestWindow(sample) && config_.automaticStops) {
        confirmStopped();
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
    publishFrameViews();
    return true;
}

// Initialize from known rest or take a finite-noise zero-velocity measurement.
bool Estimator::confirmStopped() {
    if (!estimate_.attitudeValid) {
        return false;
    }
    if (estimate_.velocityMode == VelocityMode::ZeroVelocityUpdate) {
        return true;  // Apply at most one measurement to each sample.
    }
    if (!estimate_.velocityValid) {
        estimate_.velocityWorld_mps.setZero();
        covariance_.setZero();
        covariance_.diagonal().head<3>().setConstant(stopVariance);
        covariance_.diagonal().tail<3>().setConstant(initialBiasStdDev_mps2 * initialBiasStdDev_mps2);
        estimate_.velocityValid = true;
    } else if (!correctAtStop()) {
        return false;
    }
    estimate_.velocityMode = VelocityMode::ZeroVelocityUpdate;
    publishAcceleration();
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
    covariance_.setZero();
    clearRestWindow();
}

// Keep the captured references through short dropouts in the same sensor session.
void Estimator::invalidateAttitude() {
    settling_ = false;
    clearRestWindow();
    estimate_.likelyStopped = false;
    estimate_.attitudeValid = false;
    estimate_.velocityValid = false;
    estimate_.velocityMode = VelocityMode::Uninitialized;
    estimate_.linearAccelWorld_mps2.setZero();
    estimate_.velocityWorld_mps.setZero();
    estimate_.velocityBeforeStopWorld_mps.setZero();
    estimate_.accelBiasSensor_mps2.setZero();
    covariance_.setZero();
    publishFrameViews();
}

// Rotate bias-corrected specific force to the down-positive AHRS world frame.
void Estimator::publishAcceleration() {
    estimate_.linearAccelWorld_mps2 =
        worldFromSensor_ * (specificForceSensor_mps2_ - estimate_.accelBiasSensor_mps2);
    estimate_.linearAccelWorld_mps2.z() += gravity_mps2;
}

// Hold attitude across this step and discretize white acceleration noise and bias walk.
void Estimator::predictVelocity(float elapsed_s) {
    estimate_.velocityWorld_mps += elapsed_s * estimate_.linearAccelWorld_mps2;
    Matrix6f transition = Matrix6f::Identity();
    transition.topRightCorner<3, 3>() = -elapsed_s * worldFromSensor_;
    covariance_ = (transition * covariance_ * transition.transpose()).eval();

    const float biasVariance = biasWalkDensity * biasWalkDensity;
    const float elapsedSquared = elapsed_s * elapsed_s;
    covariance_.diagonal().head<3>().array() +=
        accelNoiseDensity * accelNoiseDensity * elapsed_s
        + biasVariance * elapsedSquared * elapsed_s / 3.0f;
    covariance_.diagonal().tail<3>().array() += biasVariance * elapsed_s;
    const Eigen::Matrix3f crossNoise = -0.5f * biasVariance * elapsedSquared * worldFromSensor_;
    covariance_.topRightCorner<3, 3>() += crossNoise;
    covariance_.bottomLeftCorner<3, 3>() += crossNoise.transpose();
    covariance_ = (0.5f * (covariance_ + covariance_.transpose())).eval();
}

// Observe v = 0. The velocity/bias cross-covariance lets the correction learn bias.
bool Estimator::correctAtStop() {
    Eigen::Matrix3f innovationCovariance = covariance_.topLeftCorner<3, 3>();
    innovationCovariance.diagonal().array() += stopVariance;
    const Eigen::LDLT<Eigen::Matrix3f> solver(innovationCovariance);
    if (solver.info() != Eigen::Success || !solver.isPositive()) {
        return false;
    }
    const Eigen::Matrix<float, 6, 3> gain =
        solver.solve(covariance_.leftCols<3>().transpose()).transpose();
    if (!gain.allFinite()) {
        return false;
    }
    estimate_.velocityBeforeStopWorld_mps = estimate_.velocityWorld_mps;
    const Eigen::Matrix<float, 6, 1> correction = -gain * estimate_.velocityWorld_mps;
    estimate_.velocityWorld_mps += correction.head<3>();
    estimate_.accelBiasSensor_mps2 += correction.tail<3>();

    // Joseph covariance update with H = [I, 0] and measurement covariance stopVariance * I.
    Matrix6f residualMap = Matrix6f::Identity();
    residualMap.leftCols<3>() -= gain;
    covariance_ = (residualMap * covariance_ * residualMap.transpose()
        + stopVariance * gain * gain.transpose()).eval();
    covariance_ = (0.5f * (covariance_ + covariance_.transpose())).eval();
    return true;
}

// Accumulate non-overlapping quiet windows using Welford's vector variance update.
bool Estimator::updateRestWindow(const IMUDriver::SensorData& sample) {
    if (sample.angularRate_degPerSec.norm() > config_.restGyroLimit_degPerSec
        || std::abs(sample.acceleration_g.norm() - 1.0f) > config_.restAccelTolerance_g) {
        estimate_.likelyStopped = false;
        clearRestWindow();
        return false;
    }
    if (restSamples_ == 0) {
        restStarted_us_ = sample.timestamp_us;
    }
    ++restSamples_;
    const Eigen::Vector3f delta = sample.acceleration_g - restAccelMean_g_;
    restAccelMean_g_ += delta / static_cast<float>(restSamples_);
    restAccelSquaredDeviation_g2_ += delta.dot(sample.acceleration_g - restAccelMean_g_);
    if (restSamples_ < minRestSamples || sample.timestamp_us - restStarted_us_ < config_.restWindow_us) {
        return false;
    }
    const float variance_g2 = restAccelSquaredDeviation_g2_ / static_cast<float>(restSamples_ - 1);
    estimate_.likelyStopped = variance_g2 <= config_.restAccelStdDev_g * config_.restAccelStdDev_g;
    clearRestWindow();
    return estimate_.likelyStopped;
}

// Drop partial evidence after a motion gate failure or a gap.
void Estimator::clearRestWindow() {
    restSamples_ = 0;
    restAccelMean_g_.setZero();
    restAccelSquaredDeviation_g2_ = 0.0f;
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
