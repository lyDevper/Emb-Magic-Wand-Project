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

    // =============== Default settings for sensor resolution ========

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

bool IMUDriver::begin(const Config& config, TwoWire& wire, bool loadSavedData) {
    ready_ = false;
    config_ = config;
    wire_ = &wire;

    if (config_.initializeWire && !wire.begin(config_.sdaPin, config_.sclPin, config_.i2cClock_Hz)) {
        return false;
    }

    // The setter already resets the sensor, so startup needs only one hardware setup.
    if (loadSavedData) {
        CalibrationData saved;
        if (readSavedCalibration(saved)) {
            return set_calibrationData(saved);
        }
    }
    return resetSensor();
}

// Clear the library's bias accumulators and restart the hardware and filter.
bool IMUDriver::resetSensor() {
    timestamp_us_ = 0;
    sensor_ = MPU9250{};
    ready_ = sensor_.setup(config_.i2cAddress, config_.sensorSettings, *wire_);
    return ready_;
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
IMUDriver::SensorData IMUDriver::get_sensorData() const {
    SensorData data;
    data.timestamp_us = get_timestamp_us();
    data.acceleration_g = get_acceleration();
    data.angularRate_degPerSec = get_angularRate();
    data.magneticField_mG = get_magneticField();
    data.linearAcceleration_g = get_linearAcceleration();
    data.eulerXyz_deg = get_eulerXyz();
    data.rollPitchYaw_deg = get_rollPitchYaw();
    data.orientation = get_orientation();
    data.temperature_C = get_temperature();
    data.linearAccelerationValid = hasValidLinearAcceleration();
    return data;
}

// Calibration data ===========================================================
// Getter and Setter =========================================================
// Refresh the shared snapshot from the library before every read.
const IMUDriver::CalibrationData& IMUDriver::get_calibrationData() {
    for (uint8_t axis = 0; axis < 3; ++axis) {
        calibration_.accelerometerBias[axis] = sensor_.getAccBias(axis);
        calibration_.gyroscopeBias[axis] = sensor_.getGyroBias(axis);
        calibration_.magnetometerBias[axis] = sensor_.getMagBias(axis);
        calibration_.magnetometerScale[axis] = sensor_.getMagScale(axis);
    }
    return calibration_;
}

// setAccBias adjusts the existing hardware trim. Reset before applying a full record
// so a second load starts from the same baseline as the first.
bool IMUDriver::set_calibrationData(const CalibrationData& data) {
    if (!isValidCalibration(data) || !resetSensor()) {
        return false;
    }

    const auto& acc = data.accelerometerBias;
    const auto& gyro = data.gyroscopeBias;
    const auto& mag = data.magnetometerBias;
    const auto& scale = data.magnetometerScale;
    sensor_.setAccBias(acc[0], acc[1], acc[2]);
    sensor_.setGyroBias(gyro[0], gyro[1], gyro[2]);
    sensor_.setMagBias(mag[0], mag[1], mag[2]);
    sensor_.setMagScale(scale[0], scale[1], scale[2]);

    ready_ = sensor_.isConnected();
    if (ready_) {
        calibration_ = data;
    }
    return ready_;
}

// Calibration procedures =====================================================
// Copy the old snapshot because the next getter overwrites it after the reset.
void IMUDriver::calibrateAccelGyro() {
    if (!ready_) {
        return;
    }

    CalibrationData data = get_calibrationData();
    if (!resetSensor()) {
        return;
    }

    sensor_.calibrateAccelGyro();
    const CalibrationData& measured = get_calibrationData();
    for (uint8_t axis = 0; axis < 3; ++axis) {
        data.accelerometerBias[axis] = measured.accelerometerBias[axis];
        data.gyroscopeBias[axis] = measured.gyroscopeBias[axis];
    }

    // Reapply both groups after the library's internal hardware reset.
    ready_ = sensor_.isConnected() && set_calibrationData(data);
}

// The library applies magnetometer bias and scale in software during calibration.
void IMUDriver::calibrateMagnetometer() {
    if (!ready_) {
        return;
    }

    sensor_.calibrateMag();
    ready_ = sensor_.isConnected() && isValidCalibration(get_calibrationData());
}

// Guide both blocking measurements and write flash only after both succeed.
bool IMUDriver::calibrateAndSave(Print& serial) {
    if (!ready_) {
        serial.println("IMU unavailable. Call begin() before calibration.");
        return false;
    }

    serial.println("1/2 Accelerometer and gyro: place the IMU level and keep it still.");
    delay(stationarySetup_ms);
    calibrateAccelGyro();
    if (!ready_) {
        serial.println("Accel/gyro calibration failed. Call begin() and retry.");
        return false;
    }

    serial.println("2/2 Magnetometer: move in figure eights, rotating through all axes until done.");
    calibrateMagnetometer();
    serial.println("Movement complete. You can stop.");
    if (!ready_) {
        serial.println("Magnetometer calibration failed. Call begin() and retry.");
        return false;
    }

    if (!saveCalibration()) {
        serial.println("Calibration active but not saved. Retry saveCalibration().");
        return false;
    }
    serial.println("Calibration saved.");
    return true;
}

// Calibration storage ========================================================
// Save the current library values in the existing 48-byte flash format.
bool IMUDriver::saveCalibration() {
    if (!ready_) {
        return false;
    }

    const CalibrationData& data = get_calibrationData();
    if (!isValidCalibration(data)) {
        return false;
    }

    Preferences preferences;
    if (!preferences.begin(calibrationNamespace, false)) {
        return false;
    }

    const size_t written = preferences.putBytes(calibrationKey, &data, sizeof(data));
    preferences.end();
    return written == sizeof(data);
}

// Reload without disturbing the running sensor if the flash record is unusable.
bool IMUDriver::loadCalibration() {
    CalibrationData saved;
    return ready_ && readSavedCalibration(saved) && set_calibrationData(saved);
}

// Check the record before choosing between saved calibration and startup defaults.
bool IMUDriver::readSavedCalibration(CalibrationData& data) {
    Preferences preferences;
    if (!preferences.begin(calibrationNamespace, true)) {
        return false;
    }

    const size_t bytesRead = preferences.getBytes(calibrationKey, &data, sizeof(data));
    preferences.end();
    return bytesRead == sizeof(data) && isValidCalibration(data);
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
