#pragma once

#include "../IMUDriver.h"
#include "ButterworthFilter.h"
#include "ZUPT.h"

enum class VelocityMode { Uninitialized, DeadReckoning, ZeroVelocityUpdate };

// Outputs for the most recent accepted sample. Check validity before using a value.
struct Estimate {
    uint32_t timestamp_us = 0;
    Eigen::Quaternionf qWorldFromWand = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qHomeFromWand = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qLeveledHomeFromWand = Eigen::Quaternionf::Identity();
    Eigen::Vector3f linearAccelWorld_mps2 = Eigen::Vector3f::Zero();
    Eigen::Vector3f filteredAccelWorld_mps2 = Eigen::Vector3f::Zero();
    Eigen::Vector3f integratedVelocityWorld_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityWorld_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityWand_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityHome_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityLeveledHome_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityBeforeStopWorld_mps = Eigen::Vector3f::Zero();
    VelocityMode velocityMode = VelocityMode::Uninitialized;
    float elapsed_s = 0.0f;
    bool zuptApplied = false;
    bool likelyStopped = false;
    bool attitudeValid = false;
    bool homeValid = false;
    bool leveledHomeValid = false;
    bool velocityValid = false;
};

// Converts the driver's fusion output into motion estimates and user-set references.
class Estimator {
public:
    struct Config {
        // Maps wand axes into the accelerometer axes. Identity assumes sensor +X
        // already points at the tip and sensor +Z defines the top of the wand.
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

    // Set the mounting rotation and timing for this prototype.
    Estimator();
    explicit Estimator(const Config& config);

    // Consume a fresh sample. Returns false for duplicate or out-of-order time.
    bool update(const IMUDriver::SensorData& sample);

    // Expire the current reading during a dropout. Use the same clock as the driver.
    void expireIfStale(uint32_t now_us);

    // Capture Home and LeveledHome and require a new stop confirmation.
    bool setHome();

    // Confirm zero speed at the latest accepted sample. The caller supplies the evidence.
    bool confirmStopped();

    // Access the current result, including validity and the source timestamp.
    const Estimate& latest() const;

    // Clear timing, estimates and Home references after sensor restart or recalibration.
    void reset();

private:
    void invalidateAttitude();
    void updateVelocity();
    void zeroVelocity();
    void publishFrameViews();

    Config config_;
    Estimate estimate_;
    Eigen::Quaternionf qWorldFromHome_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qWorldFromLeveledHome_ = Eigen::Quaternionf::Identity();
    ButterworthFilter accelerationLPF_;
    ButterworthFilter velocityHPF_;
    ZUPT detector_;
    bool configValid_ = false;
    uint32_t usableSince_us_ = 0;
    bool hasSample_ = false;
    bool settling_ = false;
    bool hasHome_ = false;
    bool hasLeveledHome_ = false;
};
