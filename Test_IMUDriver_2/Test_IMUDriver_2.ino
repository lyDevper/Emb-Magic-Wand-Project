#include <Arduino.h>
#include "IMUDriver.h"

namespace {
constexpr int bootButtonPin = 0;
constexpr uint32_t calibrationWindow_ms = 3000;
constexpr uint32_t buttonDebounce_ms = 20;
constexpr uint32_t printInterval_us = 800000;

IMUDriver driver;
bool driverReady = false;
uint32_t lastPrint_us = 0;

// Accept a press after reset, when GPIO0 is available as an input.
bool calibrationRequestedAtStartup() {
    pinMode(bootButtonPin, INPUT_PULLUP);
    Serial.println("Press BOOT within 3 seconds to calibrate the IMU.");

    const uint32_t startedAt_ms = millis();
    while (millis() - startedAt_ms < calibrationWindow_ms) {
        if (digitalRead(bootButtonPin) == LOW) {
            delay(buttonDebounce_ms);
            if (digitalRead(bootButtonPin) == LOW) {
                return true;
            }
        }
        delay(1);
    }
    return false;
}

// Give the operator instructions before each blocking calibration phase.
void promptCalibration(IMUDriver::CalibrationStep step) {
    switch (step) {
        case IMUDriver::CalibrationStep::KeepLevelAndStill:
            Serial.println("Place the IMU level and keep it still until the next prompt.");
            break;
        case IMUDriver::CalibrationStep::RotateThroughAllAxes:
            Serial.println("Rotate the IMU through all three axes until calibration ends.");
            break;
    }
}

// Report the coefficients currently applied by the driver.
void printCalibrationSource() {
    switch (driver.calibrationSource()) {
        case IMUDriver::CalibrationSource::Defaults:
            Serial.println("Calibration: defaults (uncalibrated)");
            break;
        case IMUDriver::CalibrationSource::Restored:
            Serial.println("Calibration: restored from flash");
            break;
        case IMUDriver::CalibrationSource::Measured:
            Serial.println("Calibration: measured during this startup");
            break;
    }
}

// Print a vector in the same component order returned by the driver.
void printVector(const char* label, const char* unit, const char* first,
                 const char* second, const char* third, const Eigen::Vector3f& vector) {
    Serial.printf("  %s (%s): %s=%+.4f  %s=%+.4f  %s=%+.4f\n",
                  label, unit, first, vector.x(), second, vector.y(), third, vector.z());
}

// Print every field from a single successful sensor read.
void printSample(const IMUDriver& imu) {
    Serial.println();
    Serial.print("Sample time (us since startup): ");
    Serial.println(imu.getTimestamp_us());
    printVector("Acceleration", "g", "X", "Y", "Z", imu.getAcceleration_g());
    printVector("Angular rate", "deg/s", "X", "Y", "Z", imu.getAngularRate_degPerSec());
    printVector("Magnetic field", "mG", "X", "Y", "Z", imu.getMagneticField_mG());
    printVector("Linear acceleration", "g", "X", "Y", "Z", imu.getLinearAcceleration_g());
    Serial.print("  Linear acceleration valid: ");
    Serial.println(imu.hasValidLinearAcceleration() ? "yes" : "no");
    printVector("Euler XYZ", "deg", "X", "Y", "Z", imu.getEulerXyz_deg());
    printVector("Roll, pitch, yaw", "deg", "roll", "pitch", "yaw", imu.getRollPitchYaw_deg());

    const Eigen::Quaternionf orientation = imu.getOrientation();
    Serial.printf("  Orientation quaternion: W=%+.5f  X=%+.5f  Y=%+.5f  Z=%+.5f\n",
                  orientation.w(), orientation.x(), orientation.y(), orientation.z());
    Serial.printf("  Temperature (C): %.2f\n", imu.getTemperature_C());
}
}  // namespace

// Select startup calibration before initializing the sensor.
void setup() {
    Serial.begin(115200);
    const bool shouldCalibrate = calibrationRequestedAtStartup();

    driverReady = driver.begin();
    if (!driverReady) {
        Serial.println("MPU9250 setup failed. Check SDA GPIO8, SCL GPIO9, and address 0x68.");
        return;
    }

    if (shouldCalibrate) {
        if (!driver.calibrate(promptCalibration)) {
            Serial.println("Calibration failed. Reinitializing with the saved calibration or defaults.");
            driverReady = driver.begin();
            if (!driverReady) {
                Serial.println("MPU9250 setup failed after calibration.");
                return;
            }
        } else if (driver.saveCalibration()) {
            Serial.println("Calibration saved to flash.");
        } else {
            Serial.println("Could not save calibration to flash. Measured calibration is active in RAM.");
        }
    }
    printCalibrationSource();
}

// Keep polling the IMU at its own rate while limiting serial output to 5 Hz.
void loop() {
    if (!driverReady || !driver.read()) {
        delay(1);
        return;
    }

    const uint32_t timestamp_us = driver.getTimestamp_us();
    if (timestamp_us - lastPrint_us >= printInterval_us) {
        lastPrint_us = timestamp_us;
        printSample(driver);
    }
}
