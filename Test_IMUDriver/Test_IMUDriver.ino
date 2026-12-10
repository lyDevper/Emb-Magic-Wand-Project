#include "IMUDriver.h"

namespace {
constexpr uint32_t printInterval_us = 50000;
IMUDriver driver;
bool driverReady = false;
uint32_t lastPrint_us = 0;

void printCalibrationSource() {
    switch (driver.calibrationSource()) {
        case IMUDriver::CalibrationSource::Defaults:
            Serial.println("# Calibration: Defaults (uncalibrated)");
            break;
        case IMUDriver::CalibrationSource::Restored:
            Serial.println("# Calibration: Restored");
            break;
        case IMUDriver::CalibrationSource::Measured:
            Serial.println("# Calibration: Measured");
            break;
    }
}

void promptCalibration(IMUDriver::CalibrationStep step) {
    switch (step) {
        case IMUDriver::CalibrationStep::KeepLevelAndStill:
            Serial.println("# Place the IMU level and keep it still until the next prompt.");
            break;
        case IMUDriver::CalibrationStep::RotateThroughAllAxes:
            Serial.println("# Rotate the IMU through all three axes until calibration ends.");
            break;
    }
}

void calibrateAndSave() {
    if (!driver.calibrate(promptCalibration)) {
        Serial.println("# Calibration failed. No calibration was saved.");
        return;
    }

    printCalibrationSource();
    if (driver.saveCalibration()) {
        Serial.println("# Calibration saved to flash.");
    } else {
        Serial.println("# Flash save failed. Measured calibration is active in RAM.");
    }
}

// Append the three axes as separate CSV columns.
void printVector(const Eigen::Vector3f& vector) {
    for (int axis = 0; axis < 3; ++axis) {
        Serial.print(',');
        Serial.print(vector[axis], 4);
    }
}

// Read the cached values in the order used by the CSV header.
void printSample(const IMUDriver& imu) {
    Serial.print(imu.getTimestamp_us());
    printVector(imu.getAcceleration_g());
    printVector(imu.getAngularRate_degPerSec());
    printVector(imu.getMagneticField_mG());
    printVector(imu.getLinearAcceleration_g());
    printVector(imu.getEulerXyz_deg());
    printVector(imu.getRollPitchYaw_deg());

    const Eigen::Quaternionf orientation = imu.getOrientation();
    Serial.printf(",%.5f,%.5f,%.5f,%.5f,%.2f,%d\n",
                  orientation.w(), orientation.x(), orientation.y(), orientation.z(),
                  imu.getTemperature_C(), imu.hasValidLinearAcceleration());
}
}  // namespace

void setup() {
    Serial.begin(115200);
    driverReady = driver.begin();
    if (!driverReady) {
        Serial.println("# MPU9250 setup failed. Check address, wiring, and AK8963.");
        return;
    }

    printCalibrationSource();
    Serial.println("# Send c to calibrate and save.");
    Serial.println("t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mx_mG,my_mG,mz_mG,"
                   "lin_x_g,lin_y_g,lin_z_g,euler_x_deg,euler_y_deg,euler_z_deg,"
                   "roll_deg,pitch_deg,yaw_deg,qw,qx,qy,qz,temp_c,linear_valid");
}

void loop() {
    if (!driverReady) {
        delay(20);
        return;
    }

    if (Serial.available() > 0 && Serial.read() == 'c') {
        calibrateAndSave();
    }
    // Poll at the sensor rate and limit only the serial output.
    if (!driver.read()) {
        return;
    }

    const uint32_t timestamp_us = driver.getTimestamp_us();
    if (timestamp_us - lastPrint_us < printInterval_us) {
        return;
    }

    lastPrint_us = timestamp_us;
    printSample(driver);
}
