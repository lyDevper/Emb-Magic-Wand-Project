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

    enum class CalibrationSource { Defaults, Restored, Measured };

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

    // Connect with the ESP32-S3 bench configuration or supply explicit settings.
    bool begin();
    bool begin(const Config& config, TwoWire& wire = Wire);

    // Advance the MPU9250 once. Read the fields you need after a successful update.
    bool updateRead();

    // These getters read the library's latest values without another I2C transaction.
    uint32_t getTimestamp_us() const { return timestamp_us_; }
    float getTemperature() const { return sensor_.getTemperature(); }  // Celsius
    bool hasValidLinearAcceleration() const { return sensor_.hasValidLinearAcceleration(); }

    // Sensor axes, including gravity (g).
    Eigen::Vector3f getAcceleration() const {
        return {sensor_.getAccX(), sensor_.getAccY(), sensor_.getAccZ()};
    }

    // Gyroscope rates in degrees per second.
    Eigen::Vector3f getAngularRate() const {
        return {sensor_.getGyroX(), sensor_.getGyroY(), sensor_.getGyroZ()};
    }

    // The magnetometer updates independently and may repeat its last reading (mG).
    Eigen::Vector3f getMagneticField() const {
        return {sensor_.getMagX(), sensor_.getMagY(), sensor_.getMagZ()};
    }

    // Gravity-compensated acceleration in sensor axes (g).
    Eigen::Vector3f getLinearAcceleration() const {
        return {sensor_.getLinearAccX(), sensor_.getLinearAccY(), sensor_.getLinearAccZ()};
    }

    // The fork reverses pitch and yaw signs for XYZ Euler angles (degrees).
    Eigen::Vector3f getEulerXyz() const {
        return {sensor_.getEulerX(), sensor_.getEulerY(), sensor_.getEulerZ()};
    }

    // Aircraft roll, pitch and yaw in degrees.
    Eigen::Vector3f getRollPitchYaw() const {
        return {sensor_.getRoll(), sensor_.getPitch(), sensor_.getYaw()};
    }

    // Eigen's quaternion constructor takes the scalar component first.
    Eigen::Quaternionf getOrientation() const {
        return Eigen::Quaternionf(sensor_.getQuaternionW(), sensor_.getQuaternionX(),
                                  sensor_.getQuaternionY(), sensor_.getQuaternionZ());
    }

    // Pack all fields only when a complete snapshot is needed.
    SensorData getSensorData() const;

    // Report where the currently applied calibration came from after a successful begin().
    CalibrationSource calibrationSource() const { return calibrationSource_; }

    // Guide both blocking steps over Serial. Returns true once the new calibration is saved.
    bool calibrateAndSave(Print& serial);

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

    bool resetSensor(const CalibrationData* calibration = nullptr);
    void calibrateAccelGyro(CalibrationData& measured);
    void calibrateMagnetometer(CalibrationData& measured);
    void restorePreviousCalibration(Print& serial);

    static bool loadCalibration(CalibrationData& calibration);
    static bool isValidCalibration(const CalibrationData& calibration);

    MPU9250 sensor_{};
    Config config_{};
    TwoWire* wire_ = nullptr;
    uint32_t timestamp_us_ = 0;
    CalibrationData calibration_{};
    CalibrationSource calibrationSource_ = CalibrationSource::Defaults;
    bool ready_ = false;
};
