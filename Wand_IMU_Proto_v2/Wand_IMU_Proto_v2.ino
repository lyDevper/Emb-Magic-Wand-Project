#include "src/Estimator.h"

namespace {
// Set to a free GPIO to enable an active-low button wired to ground.
constexpr int homeButtonPin = -1;
constexpr uint32_t debounce_ms = 25;
constexpr uint32_t printInterval_us = 800000;
constexpr uint32_t commandTimeout_us = 100000;
// Enable only for trials that can tolerate a false stop during smooth motion.
constexpr bool enableAutomaticStops = false;

Estimator::Config estimatorConfig() {
    Estimator::Config config;
    config.automaticStops = enableAutomaticStops;
    return config;
}

IMUDriver driver;
Estimator estimator(estimatorConfig());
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
            Serial.println("# Home captured.");
            Serial.println("# Aim closer to horizontal to capture LeveledHome.");
        }
    }
    if (velocityPending) {
        velocityPending = false;
        if (timestamp_us - velocityRequested_us > commandTimeout_us || !estimator.confirmStopped()) {
            Serial.println("# Stop confirmation unavailable. Wait for a fresh, settled attitude.");
        } else {
            Serial.println("# Stop confirmed.");
        }
    }
}

// Print a vector with units and axis names, including roll, pitch, and yaw.
void printVector(const char* label, const char* unit, const Eigen::Vector3f& vector,
                 const char* axisX = "X", const char* axisY = "Y", const char* axisZ = "Z") {
    Serial.printf("  %s (%s): %s=%+.4f  %s=%+.4f  %s=%+.4f\n",
                  label, unit, axisX, vector.x(), axisY, vector.y(), axisZ, vector.z());
}

// Print a labeled quaternion in W, X, Y, Z order.
void printRotation(const char* label, const Eigen::Quaternionf& rotation) {
    Serial.printf("  %s: W=%+.5f  X=%+.5f  Y=%+.5f  Z=%+.5f\n",
                  label, rotation.w(), rotation.x(), rotation.y(), rotation.z());
}

// Render the per-sample filter phase for the bench snapshot.
const char* velocityModeName(VelocityMode mode) {
    switch (mode) {
        case VelocityMode::Uninitialized: return "uninitialized";
        case VelocityMode::DeadReckoning: return "dead reckoning";
        case VelocityMode::ZeroVelocityUpdate: return "zero-velocity update";
    }
    return "unknown";
}

// Display the driver snapshot and the estimate produced from that same reading.
void printSample(const IMUDriver::SampleData& sample, const Estimate& estimate) {
    Serial.println();
    Serial.print("Sample time (us since startup): ");
    Serial.println(sample.timestamp_us);
    Serial.println("IMU");
    printVector("Acceleration", "g", sample.acceleration_g);
    printVector("Angular rate", "deg/s", sample.angularRate_degPerSec);
    printVector("Magnetic field", "mG", sample.magneticField_mG);
    printVector("Linear acceleration", "g", sample.linearAcceleration_g);
    Serial.printf("  Linear acceleration valid: %s\n", sample.linearAccelerationValid ? "yes" : "no");
    printVector("Euler XYZ", "deg", sample.eulerXyz_deg);
    printVector("Roll, pitch, yaw", "deg", sample.rollPitchYaw_deg, "roll", "pitch", "yaw");
    printRotation("Orientation quaternion", sample.orientation);
    Serial.printf("  Temperature (C): %.2f\n", sample.temperature_C);

    Serial.println("Estimator");
    Serial.printf("  Valid: Attitude=%s  Home=%s  LeveledHome=%s  Velocity=%s\n",
                  estimate.attitudeValid ? "yes" : "no", estimate.homeValid ? "yes" : "no",
                  estimate.leveledHomeValid ? "yes" : "no", estimate.velocityValid ? "yes" : "no");
    printRotation("World from Wand", estimate.qWorldFromWand);
    printRotation("Home from Wand", estimate.qHomeFromWand);
    printRotation("LeveledHome from Wand", estimate.qLeveledHomeFromWand);
    printVector("Linear acceleration in World", "m/s^2", estimate.linearAccelWorld_mps2);
    printVector("Residual acceleration bias in Sensor", "m/s^2", estimate.accelBiasSensor_mps2);
    Serial.printf("  Velocity mode: %s  Quiet window: %s\n",
                  velocityModeName(estimate.velocityMode), estimate.likelyStopped ? "yes" : "no");
    printVector("Velocity in World", "m/s", estimate.velocityWorld_mps);
    printVector("Velocity in Wand", "m/s", estimate.velocityWand_mps);
    printVector("Velocity in Home", "m/s", estimate.velocityHome_mps);
    printVector("Velocity in LeveledHome", "m/s", estimate.velocityLeveledHome_mps);
}
}  // namespace

// Initialize the bench interface and the existing MPU9250 hardware configuration.
void setup() {
#if !ARDUINO_USB_CDC_ON_BOOT
    // Queue a full report on UART so printing does not hold up sensor polling.
    Serial.setTxBufferSize(2048);
#endif
    Serial.begin(115200);
    if (homeButtonPin >= 0) {
        pinMode(homeButtonPin, INPUT_PULLUP);
    }
    driverReady = driver.begin();
    Serial.println(driverReady ? "# Sensor ready. Wait for attitude to settle."
                               : "# Sensor setup failed. Check wiring and address, then send r.");
    Serial.println("# h: capture Home. v: confirm a physical stop and initialize or correct velocity.");
    Serial.println(enableAutomaticStops ? "# Automatic stop correction enabled."
                                        : "# Automatic stop correction disabled.");
    Serial.println("# c: calibrate; r: restart");
}

// Poll at the sensor rate and print only fresh readings at the slower display cadence.
void loop() {
    pollControls();
    if (!driverReady) {
        Serial.println("Driver failed.");
        delay(10);
        return;
    }
    if (!driver.updateRead()) {
        estimator.expireIfStale(micros());
        return;
    }
    const IMUDriver::SampleData& sample = driver.sample();
    if (!estimator.update(sample)) {
        estimator.expireIfStale(micros());
        return;
    }
    applyPendingCommands(sample.timestamp_us);
    // Emit each stop event even when the slower human-readable report skips that sample.
    const Estimate& estimate = estimator.latest();
    if (estimate.velocityMode == VelocityMode::ZeroVelocityUpdate) {
        printVector("Velocity before stop update in World", "m/s", estimate.velocityBeforeStopWorld_mps);
        printVector("Velocity after stop update in World", "m/s", estimate.velocityWorld_mps);
    }
    if (sample.timestamp_us - lastPrint_us >= printInterval_us) {
        lastPrint_us = sample.timestamp_us;
        printSample(sample, estimate);
    }
}

