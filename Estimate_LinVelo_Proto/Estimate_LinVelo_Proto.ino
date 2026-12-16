#include "src/estimator/Estimator.h"
#include "src/SerialTransmitter.h"

namespace {
constexpr int homeButtonPin = 0;  // ESP32-S3 BOOT, active low
constexpr uint32_t transmitInterval_us = 50000;  // 20 Hz dashboard, 200 Hz IMU
constexpr uint32_t commandTimeout_us = 100000;

IMUDriver imu;
Estimator estimator(imu);
SerialTransmitter transmitter(Serial);

enum class State { Starting, Streaming, Paused, Calibrating, Fault };
State state = State::Starting;

uint32_t sequence = 0;
uint32_t homeId = 0;
uint32_t lastTransmit_us = 0;
bool stopPending = false;

// Both commands may arrive before the next IMU sample. Expire them independently.
struct Request {
    bool pending = false;
    uint32_t requested_us = 0;

    void queue() {
        requested_us = micros();
        pending = true;
    }

    bool consume(uint32_t timestamp_us) {
        if (!pending) return false;
        pending = false;
        return timestamp_us - requested_us <= commandTimeout_us;
    }
};

Request homeRequest;
Request restRequest;

// Emit one Home event per debounced press.
bool homePressed() {
    static bool previous = HIGH;
    static bool stable = HIGH;
    static uint32_t changed_ms = 0;
    const bool reading = digitalRead(homeButtonPin);
    if (reading != previous) {
        previous = reading;
        changed_ms = millis();
    }
    if (reading == stable || millis() - changed_ms < 25) return false;

    stable = reading;
    return stable == LOW;
}

// Command input ===============================================================

// Restart is available even when setup failed. Ignore line endings from Serial Monitor.
void pollCommands() {
    if (state == State::Starting || state == State::Calibrating) return;

    const int command = Serial.read();
    if (command == 'r') {
        state = State::Starting;
        return;
    }
    if (state == State::Fault) return;

    if (homePressed()) homeRequest.queue();
    switch (command) {
        case 'h': homeRequest.queue(); break;
        case 'v': restRequest.queue(); break;
        case 'p': state = State::Paused; break;
        case 's': state = State::Streaming; break;
        case 'c': state = State::Calibrating; break;
    }
}

// Use a fresh sample for both commands. Home changes axes without zeroing velocity.
void applyRequests(uint32_t timestamp_us) {
    if (homeRequest.consume(timestamp_us)) {
        if (estimator.setHome()) {
            ++homeId;
            Serial.println("# Home captured.");
        } else {
            Serial.println("# Wait for orientation to settle, then send h.");
        }
    }
    if (restRequest.consume(timestamp_us)) {
        if (estimator.confirmStopped()) {
            stopPending = true;
            Serial.println("# Rest confirmed.");
        } else {
            Serial.println("# Hold still after settling, then send v.");
        }
    }
}

// MATLAB telemetry ============================================================

// Pack the same tagged v1 schema as IMU2Matlab_Proto. Never plot an invalid zero.
void sendDashboardPacket(uint32_t timestamp_us) {
    const char* mode = "uninitialized";
    if (estimator.hasValidVelocity()) {
        mode = stopPending ? "zero-velocity update" : "dead reckoning";
    }

    transmitter.packData("v", 1);
    transmitter.packData("type", "imu");
    transmitter.packData("seq", sequence++);
    transmitter.packData("home_id", homeId);
    transmitter.packData("velocity_mode", mode);
    transmitter.packData("stop_update", stopPending);

    transmitter.packVector3("gyro_sensor_dps", imu.get_angularRate());
    transmitter.packVector3("accel_sensor_g", imu.get_acceleration());
    if (imu.hasValidLinearAcceleration()) {
        transmitter.packVector3("linacc_sensor_g", imu.get_linearAcceleration());
    } else {
        transmitter.packNull("linacc_sensor_g");
    }

    if (estimator.hasValidOrientation()) {
        transmitter.packQuaternion("q_world_from_wand_wxyz", estimator.get_orientationWorld());
    } else {
        transmitter.packNull("q_world_from_wand_wxyz");
    }
    if (estimator.hasHome()) {
        transmitter.packQuaternion("q_home_from_wand_wxyz", estimator.get_orientationHome());
        transmitter.packVector3("linacc_home_mps2", estimator.get_linearAccelerationHome());
    } else {
        transmitter.packNull("q_home_from_wand_wxyz");
        transmitter.packNull("linacc_home_mps2");
    }
    if (estimator.hasHome() && estimator.hasValidVelocity()) {
        transmitter.packVector3("vel_home_mps", estimator.get_velocityHome());
    } else {
        transmitter.packNull("vel_home_mps");
    }

    transmitter.sendPacket(timestamp_us);
    stopPending = false;
}

// State actions ===============================================================

// A restart or calibration invalidates the previous fusion reference.
void startSession(bool sensorReady) {
    ++homeId;
    homeRequest.pending = false;
    restRequest.pending = false;
    stopPending = false;
    lastTransmit_us = micros();
    if (!sensorReady || !estimator.begin()) {
        state = State::Fault;
        Serial.println("# Setup or calibration failed. Send r to retry.");
        return;
    }
    state = State::Streaming;
    Serial.println("# Settling for 3 s. BOOT/h Home, v rest, p pause, s stream, c calibrate, r restart.");
}

// The estimator owns the only sensor read. Pause suppresses packets, not sampling.
void sampleMotion() {
    if (!estimator.update()) return;

    const uint32_t now_us = estimator.get_timestamp_us();
    applyRequests(now_us);
    if (!estimator.hasValidVelocity()) stopPending = false;
    if (estimator.isZUPTApplied()) stopPending = true;
    if (state == State::Paused || now_us - lastTransmit_us < transmitInterval_us) return;

#if !ARDUINO_USB_CDC_ON_BOOT
    // Skip a display frame instead of blocking the IMU when the UART queue fills.
    if (Serial.availableForWrite() < 768) return;
#endif
    lastTransmit_us = now_us;
    sendDashboardPacket(now_us);
}
}  // namespace

void setup() {
#if !ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxBufferSize(2048);
#endif
    Serial.begin(115200);
    pinMode(homeButtonPin, INPUT_PULLUP);
}

// Poll first so a command can change the action taken on this pass.
void loop() {
    pollCommands();
    switch (state) {
        case State::Starting:
            startSession(imu.begin());
            break;
        case State::Streaming:
        case State::Paused:
            sampleMotion();
            break;
        case State::Calibrating:
            // The v2 driver guides both calibration stages and blocks until complete.
            startSession(imu.calibrateAndSave(Serial));
            break;
        case State::Fault:
            delay(10);
            break;
    }
}
