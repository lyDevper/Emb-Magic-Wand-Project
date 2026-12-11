#pragma once

#include "IMUDriver.h"

// Outputs for the most recent accepted sample. Check validity before using a value.
struct Estimate {
    uint32_t timestamp_us = 0;
    Eigen::Quaternionf qWorldFromWand = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qHomeFromWand = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qLeveledHomeFromWand = Eigen::Quaternionf::Identity();
    Eigen::Vector3f linearAccelWorld_mps2 = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityWorld_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityWand_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityHome_mps = Eigen::Vector3f::Zero();
    Eigen::Vector3f velocityLeveledHome_mps = Eigen::Vector3f::Zero();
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
        uint32_t velocityWindow_us = 1000000;
    };

    // Set the mounting rotation and timing for this prototype.
    Estimator();
    explicit Estimator(const Config& config);

    // Consume a fresh sample. Returns false for duplicate or out-of-order time.
    bool update(const IMUDriver::SampleData& sample);

    // Expire the current reading during a dropout. Use the same clock as the driver.
    void expireIfStale(uint32_t now_us);

    // Capture full and leveled Home from the current attitude. True means full Home was saved.
    bool setHome();

    // Zero velocity and start a short integration window. The caller confirms rest.
    bool startVelocityFromRest();

    // Access the current result, including validity and the source timestamp.
    const Estimate& latest() const;

    // Clear timing, estimates and Home references after sensor restart or recalibration.
    void reset();

private:
    void invalidateAttitude();
    void integrateVelocity(const Eigen::Vector3f& acceleration_mps2, uint32_t elapsed_us);
    void publishFrameViews();

    Config config_;
    Estimate estimate_;
    Eigen::Quaternionf qWorldFromHome_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qWorldFromLeveledHome_ = Eigen::Quaternionf::Identity();
    uint32_t usableSince_us_ = 0;
    uint32_t velocityStarted_us_ = 0;
    bool hasSample_ = false;
    bool settling_ = false;
    bool hasHome_ = false;
    bool hasLeveledHome_ = false;
};
