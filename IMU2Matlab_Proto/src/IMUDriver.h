#pragma once

#include <ArduinoEigenDense.h>
#include <MPU9250_fixed.h>
#include <Wire.h>

// One MPU9250 and its calibration. Use the instance from a single sketch or task.
class IMUDriver {
public:
    struct Config {
        int sdaPin = 8;
        int sclPin = 9;
        uint32_t i2cClock_Hz = 400000;
        uint8_t i2cAddress = 0x68;
        MPU9250Setting sensorSettings;
        bool initializeWire = true;  // Set false when the caller has started the bus.
    };

    enum class CalibrationSource { Defaults, Restored, Measured };
    enum class CalibrationStep { KeepLevelAndStill, RotateThroughAllAxes };
    using CalibrationPrompt = void (*)(CalibrationStep step);

    IMUDriver() = default;
    IMUDriver(const IMUDriver&) = delete;
    IMUDriver& operator=(const IMUDriver&) = delete;

    // Connect with the ESP32-S3 bench configuration or supply explicit settings.
    bool begin();
    bool begin(const Config& config, TwoWire& wire = Wire);

    // Snapshot of one successful sensor read. Orientation and linear acceleration
    // use the fork's aircraft convention and sensor axes respectively.
    struct SampleData {
        uint32_t timestamp_us = 0;
        Eigen::Vector3f acceleration_g = Eigen::Vector3f::Zero();
        Eigen::Vector3f angularRate_degPerSec = Eigen::Vector3f::Zero();
        Eigen::Vector3f magneticField_mG = Eigen::Vector3f::Zero();
        Eigen::Vector3f linearAcceleration_g = Eigen::Vector3f::Zero();
        Eigen::Vector3f eulerXyz_deg = Eigen::Vector3f::Zero();
        Eigen::Vector3f rollPitchYaw_deg = Eigen::Vector3f::Zero();
        Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
        float temperature_C = 0.0f;
        bool linearAccelerationValid = false;
    };

    // Refresh the cached sample. A false result preserves the previous sample.
    bool updateRead();

    // Inspect the cache after a successful read. Copy it before retaining it across reads.
    const SampleData& sample() const;

    // Report where the currently applied calibration came from after a successful begin().
    CalibrationSource calibrationSource() const;

    // Run both blocking calibration phases. The prompt callback should only present instructions.
    bool calibrate(CalibrationPrompt prompt);

    // Persist a measured or restored calibration. Defaults are never written.
    bool saveCalibration() const;

private:
    // This field order is the on-flash layout. Bias units match the MPU9250 setters.
    struct CalibrationData {
        float accelerometerBias[3] = {0.0f, 0.0f, 0.0f};
        float gyroscopeBias[3] = {0.0f, 0.0f, 0.0f};
        float magnetometerBias[3] = {0.0f, 0.0f, 0.0f};
        float magnetometerScale[3] = {1.0f, 1.0f, 1.0f};
    };
    static_assert(sizeof(CalibrationData) == 48, "Unexpected calibration record layout");

    bool initializeSensor();
    bool measureCalibration(CalibrationPrompt prompt, CalibrationData& measured);
    bool applyCalibration(const CalibrationData& calibration);
    static bool loadCalibration(CalibrationData& calibration);
    static bool isValidCalibration(const CalibrationData& calibration);

    MPU9250 sensor_{};
    Config config_{};
    TwoWire* wire_ = nullptr;
    SampleData sampleData{};
    CalibrationData calibration_{};
    CalibrationSource calibrationSource_ = CalibrationSource::Defaults;
    bool ready_ = false;
};
