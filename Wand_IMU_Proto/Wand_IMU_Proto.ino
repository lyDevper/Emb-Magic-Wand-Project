#include "src/Estimator.h"

namespace {
// Set to a free GPIO to enable an active-low button wired to ground.
constexpr int homeButtonPin = -1;
constexpr uint32_t debounce_ms = 25;
constexpr uint32_t printInterval_us = 50000;
constexpr uint32_t commandTimeout_us = 100000;

IMUDriver driver;
Estimator estimator;
bool driverReady = false;
uint32_t lastPrint_us = 0;
bool buttonRaw = HIGH;
bool buttonStable = HIGH;
uint32_t buttonChanged_ms = 0;
bool homePending = false;
bool velocityPending = false;
uint32_t homeRequested_us = 0;
uint32_t velocityRequested_us = 0;

// Emit one press event after the input has stayed low through the debounce interval.
bool homeButtonPressed() {
    if (homeButtonPin < 0) {
        return false;
    }
    const bool reading = digitalRead(homeButtonPin);
    const uint32_t now_ms = millis();
    if (reading != buttonRaw) {
        buttonRaw = reading;
        buttonChanged_ms = now_ms;
    }
    if (buttonRaw == buttonStable || now_ms - buttonChanged_ms < debounce_ms) {
        return false;
    }
    buttonStable = buttonRaw;
    return buttonStable == LOW;
}

// Guide the operator through the driver's two blocking calibration phases.
void promptCalibration(IMUDriver::CalibrationStep step) {
    if (step == IMUDriver::CalibrationStep::KeepLevelAndStill) {
        Serial.println("# Place the IMU level and keep it still.");
    } else {
        Serial.println("# Rotate the IMU through all three axes.");
    }
}

// Clear application state whenever the driver resets the fusion reference.
void resetEstimate() {
    estimator.reset();
    homePending = false;
    velocityPending = false;
}

// Poll commands before the sensor read so capture uses a sample taken after the press.
void pollControls() {
    if (homeButtonPressed()) {
        homePending = true;
        homeRequested_us = micros();
    }
    const int command = Serial.read();
    switch (command) {
        case 'h':
            homePending = true;
            homeRequested_us = micros();
            break;
        case 'v':
            velocityPending = true;
            velocityRequested_us = micros();
            break;
        case 'c':
            if (driverReady) {
                resetEstimate();
                if (driver.calibrate(promptCalibration)) {
                    Serial.println(driver.saveCalibration()
                        ? "# Calibration saved." : "# Calibration active. Flash save failed.");
                } else {
                    Serial.println("# Calibration failed. Send r if readings do not resume.");
                }
            }
            break;
        case 'r':
            resetEstimate();
            driverReady = driver.begin();
            Serial.println(driverReady ? "# Sensor ready. Wait for attitude to settle."
                                       : "# Sensor setup failed. Check wiring and address.");
            break;
    }
}

// Capture only a recent sample after a pending command. Reissue commands after settling.
void applyPendingCommands(uint32_t timestamp_us) {
    if (homePending) {
        homePending = false;
        if (timestamp_us - homeRequested_us > commandTimeout_us || !estimator.setHome()) {
            Serial.println("# Home unavailable. Wait for a fresh, settled attitude.");
        } else if (estimator.latest().leveledHomeValid) {
            Serial.println("# Home and LeveledHome captured.");
        } else {
            Serial.println("# Home captured. Aim closer to horizontal to capture LeveledHome.");
        }
    }
    if (velocityPending) {
        velocityPending = false;
        if (timestamp_us - velocityRequested_us > commandTimeout_us || !estimator.startVelocityFromRest()) {
            Serial.println("# Velocity start unavailable. Wait for a fresh, settled attitude.");
        } else {
            Serial.println("# Velocity window started from rest.");
        }
    }
}

// Append a vector to the current CSV row.
void printVector(const Eigen::Vector3f& vector) {
    Serial.printf(",%.4f,%.4f,%.4f", vector.x(), vector.y(), vector.z());
}

// Append a quaternion in W, X, Y, Z order.
void printRotation(const Eigen::Quaternionf& rotation) {
    Serial.printf(",%.5f,%.5f,%.5f,%.5f", rotation.w(), rotation.x(), rotation.y(), rotation.z());
}

// Emit the fields in the same order as the header. Flags distinguish unavailable estimates.
void printEstimate(const Estimate& estimate) {
    Serial.print(estimate.timestamp_us);
    Serial.printf(",%d,%d,%d,%d", estimate.attitudeValid, estimate.homeValid,
                  estimate.leveledHomeValid, estimate.velocityValid);
    printRotation(estimate.qWorldFromWand);
    printRotation(estimate.qHomeFromWand);
    printRotation(estimate.qLeveledHomeFromWand);
    printVector(estimate.linearAccelWorld_mps2);
    printVector(estimate.velocityWorld_mps);
    printVector(estimate.velocityWand_mps);
    printVector(estimate.velocityHome_mps);
    printVector(estimate.velocityLeveledHome_mps);
    Serial.println();
}
}  // namespace

// Initialize the bench interface and the existing MPU9250 hardware configuration.
void setup() {
    Serial.begin(115200);
    if (homeButtonPin >= 0) {
        pinMode(homeButtonPin, INPUT_PULLUP);
    }
    driverReady = driver.begin();
    Serial.println(driverReady ? "# Sensor ready. Wait for attitude to settle."
                               : "# Sensor setup failed. Check wiring and address, then send r.");
    Serial.println("# h: set Home; v: start velocity while held still; c: calibrate; r: restart");
    Serial.println("t_us,attitude_valid,home_valid,leveled_home_valid,velocity_valid,"
                   "q_world_w,q_world_x,q_world_y,q_world_z,"
                   "q_home_w,q_home_x,q_home_y,q_home_z,"
                   "q_leveled_w,q_leveled_x,q_leveled_y,q_leveled_z,"
                   "a_world_x,a_world_y,a_world_z,v_world_x,v_world_y,v_world_z,"
                   "v_wand_x,v_wand_y,v_wand_z,v_home_x,v_home_y,v_home_z,"
                   "v_leveled_x,v_leveled_y,v_leveled_z");
}

// Poll at the sensor rate; CSV logging has its own slower cadence.
void loop() {
    pollControls();
    if (!driverReady) {
        Serial.println("Driver failed.");
        delay(10);
        return;
    }
    if (driver.updateRead() && estimator.update(driver.sample())) {
        applyPendingCommands(driver.sample().timestamp_us);
    }

    const uint32_t now_us = micros();
    estimator.expireIfStale(now_us);
    if (now_us - lastPrint_us >= printInterval_us) {
        lastPrint_us = now_us;
        printEstimate(estimator.latest());
    }
}

