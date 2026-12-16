#pragma once

#include "../IMUDriver.h"
#include "ButterworthFilter.h"
#include "ZUPT.h"

// Estimate motion in World. The caller owns, initializes and calibrates the IMU.
class Estimator {
public:
    struct Config {
        Eigen::Quaternionf qSensorFromWand = Eigen::Quaternionf::Identity();
        uint32_t filterSettling_us = 3000000;
        uint32_t maximumGap_us = 100000;

        float sampleRate_Hz = 200.0f;
        float accelerationCutoff_Hz = 15.0f;
        float velocityCutoff_Hz = 0.1f;
        bool enableLPF = true;
        bool enableHPF = true;
        bool enableZUPT = false;
        ZUPT::Config zupt;
    };

    // The driver must outlive this estimator. Call begin after imu.begin().
    explicit Estimator(IMUDriver& imu) : imu_(imu) {}
    bool begin() { return begin(Config{}); }
    bool begin(const Config& config);

    // Read once from the IMU, or replay a snapshot without touching hardware.
    // True means a new timestamp was accepted. Check validity before using results.
    bool update();
    bool update(const IMUDriver::SensorData& sample);
    void expireIfStale(uint32_t now_us);

    // Reset after calibration or restart. Home capture alone preserves motion.
    void reset();
    bool setHome();
    bool confirmStopped();

    // Orientation maps Wand vectors into the named frame. Missing views return identity.
    Eigen::Quaternionf get_orientationWorld() const { return qWorldFromWand_; }
    Eigen::Quaternionf get_orientationHome() const;
    Eigen::Quaternionf get_orientationLeveledHome() const;

    // Unfiltered linear acceleration (m/s²). Missing vector views return zero.
    Eigen::Vector3f get_linearAccelerationWorld() const { return accelerationWorld_; }
    Eigen::Vector3f get_linearAccelerationWand() const;
    Eigen::Vector3f get_linearAccelerationHome() const;
    Eigen::Vector3f get_linearAccelerationLeveledHome() const;

    // Velocity (m/s). Only the requested view incurs a rotation.
    Eigen::Vector3f get_velocityWorld() const { return velocityWorld_; }
    Eigen::Vector3f get_velocityWand() const;
    Eigen::Vector3f get_velocityHome() const;
    Eigen::Vector3f get_velocityLeveledHome() const;

    // World diagnostics. Pre-stop velocity is retained until the next accepted sample.
    Eigen::Vector3f get_filteredAcceleration() const { return filteredAccelerationWorld_; }
    Eigen::Vector3f get_integratedVelocity() const { return integratedVelocityWorld_; }
    Eigen::Vector3f get_velocityBeforeStop() const { return velocityBeforeStopWorld_; }
    float get_deltaTime() const { return deltaTime_s_; }
    uint32_t get_timestamp_us() const { return timestamp_us_; }

    // A quiet sample window alone cannot initialize velocity.
    bool hasValidOrientation() const { return orientationValid_; }
    bool hasValidVelocity() const { return velocityValid_; }
    bool hasHome() const { return orientationValid_ && homeSet_; }
    bool hasLeveledHome() const { return orientationValid_ && leveledHomeSet_; }
    bool isStationary() const { return zupt_.isStationary(); }
    bool isZUPTApplied() const { return zuptApplied_; }

private:
    bool processSample(uint32_t timestamp_us, const Eigen::Quaternionf& orientation,
                       const Eigen::Vector3f& acceleration_g, const Eigen::Vector3f& gyro_dps,
                       bool accelerationValid);
    void invalidateMotion();
    void applyZeroVelocityUpdate();

    IMUDriver& imu_;
    Config config_;
    ButterworthFilter accelerationLPF_;
    ButterworthFilter velocityHPF_;
    ZUPT zupt_;

    Eigen::Quaternionf qWorldFromWand_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qWorldFromHome_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qWorldFromLeveledHome_ = Eigen::Quaternionf::Identity();

    Eigen::Vector3f accelerationWorld_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f filteredAccelerationWorld_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f integratedVelocityWorld_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityWorld_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityBeforeStopWorld_ = Eigen::Vector3f::Zero();

    uint32_t timestamp_us_ = 0;
    uint32_t settlingStarted_us_ = 0;
    float deltaTime_s_ = 0.0f;
    bool ready_ = false;
    bool hasSample_ = false;
    bool settling_ = false;
    bool orientationValid_ = false;
    bool velocityValid_ = false;
    bool homeSet_ = false;
    bool leveledHomeSet_ = false;
    bool zuptApplied_ = false;
};
