#include <Wire.h>
#include <MPU9250.h>
#include <Preferences.h>

MPU9250 imu;
Preferences preferences;

constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;

// Calibration parameters
struct CalibrationData {
    float accBias[3];
    float gyroBias[3];
    float magBias[3];
    float magScale[3];
};

CalibrationData calibration;

void retrieveCalibration() {

    for (int i = 0; i < 3; i++) {

        calibration.accBias[i]  = imu.getAccBias(i);
        calibration.gyroBias[i] = imu.getGyroBias(i);
        calibration.magBias[i]  = imu.getMagBias(i);
        calibration.magScale[i] = imu.getMagScale(i);
    }
}

bool saveCalibration() {

    preferences.begin("imu-cal", false);

    size_t written = preferences.putBytes(
        "calibration",
        &calibration,
        sizeof(calibration)
    );

    preferences.end();

    return written == sizeof(calibration);
}

bool loadCalibration() {

    if (!preferences.begin("imu-cal", true)) {
        return false;
    }

    if (preferences.getBytesLength("calibration")
        != sizeof(calibration)) {

        preferences.end();
        return false;
    }

    size_t received = preferences.getBytes(
        "calibration",
        &calibration,
        sizeof(calibration)
    );

    preferences.end();

    if (received != sizeof(calibration)) {
        return false;
    }

    // Basic validation
    for (int i = 0; i < 3; i++) {

        if (!isfinite(calibration.accBias[i]) ||
            !isfinite(calibration.gyroBias[i]) ||
            !isfinite(calibration.magBias[i]) ||
            !isfinite(calibration.magScale[i]) ||
            calibration.magScale[i] <= 0) {

            return false;
        }
    }

    return true;
}

void applyCalibration() {

    imu.setAccBias(
        calibration.accBias[0],
        calibration.accBias[1],
        calibration.accBias[2]
    );

    imu.setGyroBias(
        calibration.gyroBias[0],
        calibration.gyroBias[1],
        calibration.gyroBias[2]
    );

    imu.setMagBias(
        calibration.magBias[0],
        calibration.magBias[1],
        calibration.magBias[2]
    );

    imu.setMagScale(
        calibration.magScale[0],
        calibration.magScale[1],
        calibration.magScale[2]
    );
}

void calibrateIMU() {

    imu.verbose(true);

    // ----- Accelerometer and gyroscope -----

    Serial.println("Place IMU horizontally.");
    Serial.println("Keep IMU stationary.");

    delay(5000);

    imu.calibrateAccelGyro();

    Serial.println("Accel/Gyro calibration done.");


    // ----- Magnetometer -----

    Serial.println("Prepare to rotate the IMU.");
    Serial.println("Rotate around all three axes.");

    delay(3000);

    imu.calibrateMag();

    Serial.println("Mag calibration done.");


    // ----- Retrieve and save -----

    retrieveCalibration();

    for (int i = 0; i < 3; i++) {
        if (!isfinite(calibration.magScale[i]) ||
            calibration.magScale[i] <= 0) {
            Serial.println("Invalid magnetometer calibration.");
            imu.verbose(false);
            return;
        }
    }

    if (saveCalibration()) {
        Serial.println("Calibration saved!");
    } else {
        Serial.println("Calibration save failed!");
    }

    imu.verbose(false);
}

//                    
void setup() {

    Serial.begin(115200);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    delay(2000);

    if (!imu.setup(0x68)) {

        Serial.println("MPU9250 connection failed.");

        while (true) {
            delay(1000);
        }
    }

    calibrateIMU();
    if (loadCalibration()) {

        applyCalibration();

        Serial.println("Calibration loaded from flash.");

    } else {

        Serial.println("No saved calibration found.");

        calibrateIMU();
    }

    Serial.println("Send 'c' to recalibrate.");
}

void loop() {

    // Manual recalibration
    if (Serial.available()) {

        char command = Serial.read();

        if (command == 'c') {

            // Reinitialize before a new calibration
            if (imu.setup(0x68)) {
                calibrateIMU();
            }
        }
    }

    // Read new IMU measurements
    if (imu.update()) {

        // Print at 20 Hz without slowing sensor fusion
        static uint32_t lastPrint = 0;

        if (millis() - lastPrint >= 50) {

            lastPrint = millis();

            Serial.printf(
                "%.3f,%.3f,%.3f\n",
                imu.getLinearAccX(),
                imu.getLinearAccY(),
                imu.getLinearAccZ()
            );
        }
    }
}




