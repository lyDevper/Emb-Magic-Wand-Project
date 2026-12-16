#pragma once

#include <ArduinoEigenDense.h>
#include <MPU9250_fixed.h>
#include <Print.h>
#include <Wire.h>

// One MPU9250 and its calibration. Use the instance from a single sketch or task.
class IMUDriver {
public:
    // Bus and sensor settings used at startup and during calibration resets.
    struct Config {
        int sdaPin = 8;
        int sclPin = 9;
        uint32_t i2cClock_Hz = 400000;
        uint8_t i2cAddress = 0x68;
        MPU9250Setting sensorSettings;
        bool initializeWire = true;  // Set false when the caller has started the bus.
    };

    // Snapshot of one successful sensor read. Orientation and linear acceleration
    // use the fork's aircraft convention and sensor axes respectively.
    struct SensorData {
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

    IMUDriver() = default;
    IMUDriver(const IMUDriver&) = delete;
    IMUDriver& operator=(const IMUDriver&) = delete;

    // Restore saved calibration by default. Missing or invalid data leaves sensor defaults.
    bool begin();
    bool begin(const Config& config, TwoWire& wire = Wire, bool loadSavedData = true);

    // Advance the MPU9250 once. Read the fields you need after a successful update.
    bool updateRead();

    // These getters read the library's latest values without another I2C transaction.
    uint32_t get_timestamp_us() const { return timestamp_us_; }
    float get_temperature() const { return sensor_.getTemperature(); }  // Celsius
    bool hasValidLinearAcceleration() const { return sensor_.hasValidLinearAcceleration(); }

    // Sensor axes, including gravity (g).
    Eigen::Vector3f get_acceleration() const {
        return {sensor_.getAccX(), sensor_.getAccY(), sensor_.getAccZ()};
    }

    // Gyroscope rates in degrees per second.
    Eigen::Vector3f get_angularRate() const {
        return {sensor_.getGyroX(), sensor_.getGyroY(), sensor_.getGyroZ()};
    }

    // The magnetometer updates independently and may repeat its last reading (mG).
    Eigen::Vector3f get_magneticField() const {
        return {sensor_.getMagX(), sensor_.getMagY(), sensor_.getMagZ()};
    }

    // Gravity-compensated acceleration in sensor axes (g).
    Eigen::Vector3f get_linearAcceleration() const {
        return {sensor_.getLinearAccX(), sensor_.getLinearAccY(), sensor_.getLinearAccZ()};
    }

    // The fork reverses pitch and yaw signs for XYZ Euler angles (degrees).
    Eigen::Vector3f get_eulerXyz() const {
        return {sensor_.getEulerX(), sensor_.getEulerY(), sensor_.getEulerZ()};
    }

    // Aircraft roll, pitch and yaw in degrees.
    Eigen::Vector3f get_rollPitchYaw() const {
        return {sensor_.getRoll(), sensor_.getPitch(), sensor_.getYaw()};
    }

    // Eigen's quaternion constructor takes the scalar component first.
    Eigen::Quaternionf get_orientation() const {
        return Eigen::Quaternionf(sensor_.getQuaternionW(), sensor_.getQuaternionX(),
                                  sensor_.getQuaternionY(), sensor_.getQuaternionZ());
    }

    // Pack all fields only when a complete snapshot is needed.
    SensorData get_sensorData() const;

    // Calibration =============================================================
    // Keep the IMU level and still. Preserves the current magnetometer correction.
    void calibrateAccelGyro();

    // Rotate through all axes in figure eights until this blocking call returns.
    void calibrateMagnetometer();

    // Guide both blocking steps over Serial. Returns true once the new calibration is saved.
    bool calibrateAndSave(Print& serial);

    // Save all current coefficients, including unchanged axes after a partial calibration.
    bool saveCalibration();

    // Reload calibration on demand. Missing or invalid records leave the IMU alone.
    bool loadCalibration();

private:
    // This field order is the on-flash layout. Bias units match the MPU9250 setters.
    struct CalibrationData {
        float accelerometerBias[3] = {0.0f, 0.0f, 0.0f};
        float gyroscopeBias[3] = {0.0f, 0.0f, 0.0f};
        float magnetometerBias[3] = {0.0f, 0.0f, 0.0f};
        float magnetometerScale[3] = {1.0f, 1.0f, 1.0f};
    };
    static_assert(sizeof(CalibrationData) == 48, "Unexpected calibration record layout");

    // The returned snapshot is overwritten by the next getter or setter call.
    const CalibrationData& get_calibrationData();
    bool set_calibrationData(const CalibrationData& data);
    static bool readSavedCalibration(CalibrationData& data);
    bool resetSensor();
    static bool isValidCalibration(const CalibrationData& calibration);

    MPU9250 sensor_{};
    Config config_{};
    TwoWire* wire_ = nullptr;
    uint32_t timestamp_us_ = 0;
    CalibrationData calibration_{};
    bool ready_ = false;
};
