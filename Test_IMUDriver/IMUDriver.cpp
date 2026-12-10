#include "IMUDriver.h"

#include <Preferences.h>

#include <cmath>
#include <limits>

namespace {
constexpr char calibrationNamespace[] = "wand-imu-cal";
constexpr char calibrationKey[] = "calibration";
constexpr unsigned long stationarySetup_ms = 5000;

// The fork casts these two biases to int16_t before writing hardware offsets.
bool isValidHardwareBias(float bias) {
    return std::isfinite(bias)
        && bias >= std::numeric_limits<int16_t>::min()
        && bias <= std::numeric_limits<int16_t>::max();
}
}  // namespace

// Startup and sensor setup
bool IMUDriver::begin() {
    return begin(Config{});
}

bool IMUDriver::begin(const Config& config, TwoWire& wire) {
    ready_ = false;
    sampleData = SampleData{};
    config_ = config;
    wire_ = &wire;
    calibration_ = CalibrationData{};
    calibrationSource_ = CalibrationSource::Defaults;

    if (config_.initializeWire && !wire.begin(config_.sdaPin, config_.sclPin, config_.i2cClock_Hz)) {
        return false;
    }
    if (!initializeSensor()) {
        return false;
    }

    CalibrationData saved;
    if (loadCalibration(saved)) {
        if (!applyCalibration(saved)) {
            return false;
        }
        calibration_ = saved;
        calibrationSource_ = CalibrationSource::Restored;
    }
    // Fresh sensor setup leaves the factory trim and neutral user corrections in effect.
    ready_ = true;
    return true;
}

// Reset to factory hardware offsets and clear the fork's bias accumulators and filter state.
bool IMUDriver::initializeSensor() {
    sensor_ = MPU9250{};
    return sensor_.setup(config_.i2cAddress, config_.sensorSettings, *wire_);
}

// Sampling and getters
bool IMUDriver::read() {
    if (!ready_ || !sensor_.update()) {
        return false;
    }

    // Timestamp read completion on the ESP32's local microsecond clock.
    sampleData.timestamp_us = micros();
    sampleData.acceleration_g = Eigen::Vector3f(sensor_.getAccX(), sensor_.getAccY(), sensor_.getAccZ());
    sampleData.angularRate_degPerSec = Eigen::Vector3f(sensor_.getGyroX(), sensor_.getGyroY(), sensor_.getGyroZ());
    // The AK8963 runs independently and may carry forward its last reading.
    sampleData.magneticField_mG = Eigen::Vector3f(sensor_.getMagX(), sensor_.getMagY(), sensor_.getMagZ());
    sampleData.temperature_C = sensor_.getTemperature();

    // Preserve the fork's sensor-frame acceleration and its orientation conventions.
    sampleData.linearAcceleration_g = Eigen::Vector3f(
        sensor_.getLinearAccX(), sensor_.getLinearAccY(), sensor_.getLinearAccZ());
    sampleData.linearAccelerationValid = sensor_.hasValidLinearAcceleration();
    sampleData.eulerXyz_deg = Eigen::Vector3f(sensor_.getEulerX(), sensor_.getEulerY(), sensor_.getEulerZ());
    sampleData.rollPitchYaw_deg = Eigen::Vector3f(sensor_.getRoll(), sensor_.getPitch(), sensor_.getYaw());
    sampleData.orientation = Eigen::Quaternionf(
        sensor_.getQuaternionW(), sensor_.getQuaternionX(), sensor_.getQuaternionY(), sensor_.getQuaternionZ());
    return true;
}

uint32_t IMUDriver::getTimestamp_us() const {
    return sampleData.timestamp_us;
}

Eigen::Vector3f IMUDriver::getAcceleration_g() const {
    return sampleData.acceleration_g;
}

Eigen::Vector3f IMUDriver::getAngularRate_degPerSec() const {
    return sampleData.angularRate_degPerSec;
}

Eigen::Vector3f IMUDriver::getMagneticField_mG() const {
    return sampleData.magneticField_mG;
}

Eigen::Vector3f IMUDriver::getLinearAcceleration_g() const {
    return sampleData.linearAcceleration_g;
}

Eigen::Vector3f IMUDriver::getEulerXyz_deg() const {
    return sampleData.eulerXyz_deg;
}

Eigen::Vector3f IMUDriver::getRollPitchYaw_deg() const {
    return sampleData.rollPitchYaw_deg;
}

Eigen::Quaternionf IMUDriver::getOrientation() const {
    return sampleData.orientation;
}

float IMUDriver::getTemperature_C() const {
    return sampleData.temperature_C;
}

bool IMUDriver::hasValidLinearAcceleration() const {
    return sampleData.linearAccelerationValid;
}

// Calibration on the sensor
IMUDriver::CalibrationSource IMUDriver::calibrationSource() const {
    return calibrationSource_;
}

bool IMUDriver::calibrate(CalibrationPrompt prompt) {
    if (!ready_ || prompt == nullptr) {
        return false;
    }
    ready_ = false;
    sampleData = SampleData{};

    CalibrationData measured;
    if (initializeSensor() && measureCalibration(prompt, measured)
        && initializeSensor() && applyCalibration(measured)) {
        calibration_ = measured;
        calibrationSource_ = CalibrationSource::Measured;
        ready_ = true;
        return true;
    }

    // Calibration changes registers in place. Reset them before restoring the prior coefficients.
    ready_ = initializeSensor() && applyCalibration(calibration_);
    return false;
}

// Check the connection around the fork's blocking, void-returning calibration calls.
bool IMUDriver::measureCalibration(CalibrationPrompt prompt, CalibrationData& measured) {
    prompt(CalibrationStep::KeepLevelAndStill);
    delay(stationarySetup_ms);
    if (!sensor_.isConnected()) {
        return false;
    }
    sensor_.calibrateAccelGyro();
    if (!sensor_.isConnected()) {
        return false;
    }

    prompt(CalibrationStep::RotateThroughAllAxes);
    if (!sensor_.isConnected()) {
        return false;
    }
    sensor_.calibrateMag();
    if (!sensor_.isConnected()) {
        return false;
    }

    for (uint8_t axis = 0; axis < 3; ++axis) {
        measured.accelerometerBias[axis] = sensor_.getAccBias(axis);
        measured.gyroscopeBias[axis] = sensor_.getGyroBias(axis);
        measured.magnetometerBias[axis] = sensor_.getMagBias(axis);
        measured.magnetometerScale[axis] = sensor_.getMagScale(axis);
    }
    return isValidCalibration(measured);
}

// Apply only after a reset. The fork's accelerometer setter modifies the current hardware trim.
bool IMUDriver::applyCalibration(const CalibrationData& calibration) {
    const auto& acc = calibration.accelerometerBias;
    const auto& gyro = calibration.gyroscopeBias;
    const auto& mag = calibration.magnetometerBias;
    const auto& scale = calibration.magnetometerScale;
    sensor_.setAccBias(acc[0], acc[1], acc[2]);
    sensor_.setGyroBias(gyro[0], gyro[1], gyro[2]);
    sensor_.setMagBias(mag[0], mag[1], mag[2]);
    sensor_.setMagScale(scale[0], scale[1], scale[2]);
    return sensor_.isConnected();
}

// Calibration storage and validation
bool IMUDriver::saveCalibration() const {
    if (!ready_ || calibrationSource_ == CalibrationSource::Defaults) {
        return false;
    }

    Preferences preferences;
    if (!preferences.begin(calibrationNamespace, false)) {
        return false;
    }

    const size_t bytesWritten = preferences.putBytes(calibrationKey, &calibration_, sizeof(calibration_));
    preferences.end();
    return bytesWritten == sizeof(calibration_);
}

// Treat any unreadable or malformed record as absent. Opening read-only never creates the namespace.
bool IMUDriver::loadCalibration(CalibrationData& calibration) {
    Preferences preferences;
    if (!preferences.begin(calibrationNamespace, true)) {
        return false;
    }

    const bool readRecord = preferences.getBytesLength(calibrationKey) == sizeof(calibration)
        && preferences.getBytes(calibrationKey, &calibration, sizeof(calibration)) == sizeof(calibration);
    preferences.end();
    return readRecord && isValidCalibration(calibration);
}

// Use the same checks for freshly measured coefficients and records read from flash.
bool IMUDriver::isValidCalibration(const CalibrationData& calibration) {
    for (uint8_t axis = 0; axis < 3; ++axis) {
        const float scale = calibration.magnetometerScale[axis];
        if (!isValidHardwareBias(calibration.accelerometerBias[axis])
            || !isValidHardwareBias(calibration.gyroscopeBias[axis])
            || !std::isfinite(calibration.magnetometerBias[axis])
            || !std::isfinite(scale) || scale <= 0.0f) {
            return false;
        }
    }
    return true;
}
