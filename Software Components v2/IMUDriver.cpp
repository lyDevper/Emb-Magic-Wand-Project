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
    return bias >= std::numeric_limits<int16_t>::min()
        && bias <= std::numeric_limits<int16_t>::max();
}
}  // namespace

// Startup and sensor setup
bool IMUDriver::begin() {
    Config config;
    // =============== Default settings for resolution ========

    // Measurement ranges
    config.sensorSettings.accel_fs_sel = ACCEL_FS_SEL::A8G;
    config.sensorSettings.gyro_fs_sel = GYRO_FS_SEL::G1000DPS;
    config.sensorSettings.mag_output_bits = MAG_OUTPUT_BITS::M16BITS;

    // Sampling frequency
    config.sensorSettings.fifo_sample_rate = FIFO_SAMPLE_RATE::SMPL_200HZ;

    // Digital low-pass filters
    config.sensorSettings.accel_dlpf_cfg = ACCEL_DLPF_CFG::DLPF_45HZ;
    config.sensorSettings.gyro_dlpf_cfg = GYRO_DLPF_CFG::DLPF_41HZ;

    return begin(config);
}

bool IMUDriver::begin(const Config& config, TwoWire& wire) {
    ready_ = false;
    config_ = config;
    wire_ = &wire;
    calibration_ = CalibrationData{};
    calibrationSource_ = CalibrationSource::Defaults;

    if (config_.initializeWire && !wire.begin(config_.sdaPin, config_.sclPin, config_.i2cClock_Hz)) {
        return false;
    }

    CalibrationData saved;
    const bool hasSavedCalibration = loadCalibration(saved);
    ready_ = resetSensor(hasSavedCalibration ? &saved : nullptr);
    if (ready_ && hasSavedCalibration) {
        calibration_ = saved;
        calibrationSource_ = CalibrationSource::Restored;
    }
    return ready_;
}

// Reset the filter and factory trim before applying offsets. The accelerometer
// setter adjusts the existing trim, so applying it twice would accumulate bias.
bool IMUDriver::resetSensor(const CalibrationData* calibration) {
    timestamp_us_ = 0;
    sensor_ = MPU9250{};
    if (!sensor_.setup(config_.i2cAddress, config_.sensorSettings, *wire_)) {
        return false;
    }
    if (!calibration) {
        return true;
    }

    const auto& acc = calibration->accelerometerBias;
    const auto& gyro = calibration->gyroscopeBias;
    const auto& mag = calibration->magnetometerBias;
    const auto& scale = calibration->magnetometerScale;
    sensor_.setAccBias(acc[0], acc[1], acc[2]);
    sensor_.setGyroBias(gyro[0], gyro[1], gyro[2]);
    sensor_.setMagBias(mag[0], mag[1], mag[2]);
    sensor_.setMagScale(scale[0], scale[1], scale[2]);
    return sensor_.isConnected();
}

// Keep the read time stable even if the caller requests data later in the loop.
bool IMUDriver::updateRead() {
    if (!ready_ || !sensor_.update()) {
        return false;
    }

    timestamp_us_ = micros();
    return true;
}

// Assemble a snapshot from the same getters used for individual readings.
IMUDriver::SensorData IMUDriver::getSensorData() const {
    SensorData data;
    data.timestamp_us = getTimestamp_us();
    data.acceleration_g = getAcceleration();
    data.angularRate_degPerSec = getAngularRate();
    data.magneticField_mG = getMagneticField();
    data.linearAcceleration_g = getLinearAcceleration();
    data.eulerXyz_deg = getEulerXyz();
    data.rollPitchYaw_deg = getRollPitchYaw();
    data.orientation = getOrientation();
    data.temperature_C = getTemperature();
    data.linearAccelerationValid = hasValidLinearAcceleration();
    return data;
}

// Guided calibration =========================================================
bool IMUDriver::calibrateAndSave(Print& serial) {
    if (!ready_) {
        serial.println("IMU unavailable. Call begin() before calibration.");
        return false;
    }

    CalibrationData measured;
    serial.println("1/2 Accelerometer and gyro: place the IMU level and keep it still.");
    delay(stationarySetup_ms);

    // Start with factory trim so previous offsets do not affect the measurement.
    if (!resetSensor()) {
        restorePreviousCalibration(serial);
        return false;
    }
    calibrateAccelGyro(measured);
    if (!sensor_.isConnected()) {
        restorePreviousCalibration(serial);
        return false;
    }

    serial.println("2/2 Magnetometer: move in figure eights, rotating through all axes until done.");
    calibrateMagnetometer(measured);
    serial.println("Movement complete. You can stop.");

    // Keep the previous record until the whole new set is valid and applied.
    if (!sensor_.isConnected() || !isValidCalibration(measured) || !resetSensor(&measured)) {
        restorePreviousCalibration(serial);
        return false;
    }
    calibration_ = measured;
    calibrationSource_ = CalibrationSource::Measured;

    if (!saveCalibration()) {
        serial.println("Calibration active but not saved. Retry saveCalibration().");
        return false;
    }
    serial.println("Calibration saved.");
    return true;
}

// Measure stationary accelerometer and gyroscope offsets.
void IMUDriver::calibrateAccelGyro(CalibrationData& measured) {
    sensor_.calibrateAccelGyro();
    for (uint8_t axis = 0; axis < 3; ++axis) {
        measured.accelerometerBias[axis] = sensor_.getAccBias(axis);
        measured.gyroscopeBias[axis] = sensor_.getGyroBias(axis);
    }
}

// The library collects field extremes during rotation to estimate bias and scale.
void IMUDriver::calibrateMagnetometer(CalibrationData& measured) {
    sensor_.calibrateMag();
    for (uint8_t axis = 0; axis < 3; ++axis) {
        measured.magnetometerBias[axis] = sensor_.getMagBias(axis);
        measured.magnetometerScale[axis] = sensor_.getMagScale(axis);
    }
}

// Both phases change the sensor in place. Leave flash untouched on failure.
void IMUDriver::restorePreviousCalibration(Print& serial) {
    ready_ = resetSensor(&calibration_);
    if (ready_) {
        serial.println("Calibration failed. Previous settings restored.");
    } else {
        serial.println("Calibration failed. Check the IMU connection and call begin() again.");
    }
}

// Calibration storage ========================================================
// Only persist coefficients that were successfully applied.
bool IMUDriver::saveCalibration() const {
    if (!ready_ || calibrationSource_ == CalibrationSource::Defaults) {
        return false;
    }

    Preferences preferences;
    if (!preferences.begin(calibrationNamespace, false)) {
        return false;
    }

    return preferences.putBytes(calibrationKey, &calibration_, sizeof(calibration_)) == sizeof(calibration_);
}

// Treat any unreadable or malformed record as absent. Opening read-only never creates the namespace.
bool IMUDriver::loadCalibration(CalibrationData& calibration) {
    Preferences preferences;
    if (!preferences.begin(calibrationNamespace, true)) {
        return false;
    }

    // getBytes rejects oversized records and returns the actual size for shorter ones.
    const size_t bytesRead = preferences.getBytes(calibrationKey, &calibration, sizeof(calibration));
    return bytesRead == sizeof(calibration) && isValidCalibration(calibration);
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
