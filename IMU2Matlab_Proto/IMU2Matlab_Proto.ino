#include "src/Estimator.h"
#include "src/SerialTransmitter.h"

namespace {
// The ESP32-S3 board's BOOT button pulls GPIO0 low while the sketch is running.
constexpr int homeButtonPin = 0;
constexpr uint32_t debounce_ms = 25;
constexpr uint32_t transmitInterval_us = 50000;  // 20 Hz telemetry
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
SerialTransmitter transmitter(Serial);
bool driverReady = false;
uint32_t lastTransmit_us = 0;
uint32_t sequence = 0;
uint32_t homeId = 0;
bool stopUpdatePending = false;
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
    ++homeId;
    stopUpdatePending = false;
    homePending = false;
    velocityPending = false;
}

// Poll commands before the sensor read so capture uses a sample taken after the press.
void pollControls() {
    const int command = Serial.read();
    if (homeButtonPressed() || command == 'h') {
        homePending = true;
        homeRequested_us = micros();
    }
    switch (command) {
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
        } else {
            ++homeId;
            Serial.println("# Home captured.");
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

// Name the phase of the velocity estimate for the dashboard status line.
const char* velocityModeName(VelocityMode mode) {
    switch (mode) {
        case VelocityMode::Uninitialized: return "uninitialized";
        case VelocityMode::DeadReckoning: return "dead reckoning";
        case VelocityMode::ZeroVelocityUpdate: return "zero-velocity update";
    }
    return "unknown";
}

// Convert one matching driver and estimator snapshot to the MATLAB wire schema.
void sendIMUData(const IMUDriver::SampleData& sample, const Estimate& estimate) {
    transmitter.packData("v", 1);
    transmitter.packData("type", "imu");
    transmitter.packData("seq", sequence++);
    transmitter.packData("home_id", homeId);
    transmitter.packData("velocity_mode", velocityModeName(estimate.velocityMode));
    transmitter.packData("stop_update", stopUpdatePending);

    transmitter.packVector3("gyro_sensor_dps", sample.angularRate_degPerSec);
    transmitter.packVector3("accel_sensor_g", sample.acceleration_g);
    if (sample.linearAccelerationValid) {
        transmitter.packVector3("linacc_sensor_g", sample.linearAcceleration_g);
    } else {
        transmitter.packNull("linacc_sensor_g");
    }

    if (estimate.attitudeValid) {
        transmitter.packQuaternion("q_world_from_wand_wxyz", estimate.qWorldFromWand);
    } else {
        transmitter.packNull("q_world_from_wand_wxyz");
    }
    if (estimate.homeValid) {
        transmitter.packQuaternion("q_home_from_wand_wxyz", estimate.qHomeFromWand);
        // Compose World -> Wand -> Home. The estimator already removed gravity.
        const Eigen::Quaternionf qHomeFromWorld =
            estimate.qHomeFromWand * estimate.qWorldFromWand.conjugate();
        transmitter.packVector3("linacc_home_mps2",
                                qHomeFromWorld * estimate.linearAccelWorld_mps2);
    } else {
        transmitter.packNull("q_home_from_wand_wxyz");
        transmitter.packNull("linacc_home_mps2");
    }
    if (estimate.homeValid && estimate.velocityValid) {
        transmitter.packVector3("vel_home_mps", estimate.velocityHome_mps);
    } else {
        transmitter.packNull("vel_home_mps");
    }

    transmitter.sendPacket(sample.timestamp_us);
    stopUpdatePending = false;
}
}  // namespace

// Initialize the same hardware and calibration path as the v2 prototype.
void setup() {
#if !ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxBufferSize(2048);
#endif
    Serial.begin(115200);
    if (homeButtonPin >= 0) {
        pinMode(homeButtonPin, INPUT_PULLUP);
    }
    driverReady = driver.begin();
    Serial.println(driverReady ? "# Sensor ready. Wait for attitude to settle."
                               : "# Sensor setup failed. Check wiring and address, then send r.");
    Serial.println("# BOOT or h: capture Home; v: confirm rest; c: calibrate; r: restart");
}

// Run the estimator on every fresh sample and publish at the display cadence.
void loop() {
    pollControls();
    if (!driverReady) {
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

    const Estimate& estimate = estimator.latest();
    // Keep one-sample corrections visible even between telemetry frames.
    stopUpdatePending |= estimate.velocityMode == VelocityMode::ZeroVelocityUpdate;
    if (sample.timestamp_us - lastTransmit_us >= transmitInterval_us) {
        lastTransmit_us = sample.timestamp_us;
        sendIMUData(sample, estimate);
    }
}
