// Build.ps1 stages the current v2 sources under src for Arduino.
#include "src/estimator/Estimator.h"
#include "src/conductor/TiltGravityConductor.h"

IMUDriver imu;
Estimator estimator(imu);
TiltGravityConductor conductor;
bool ready = false;
bool homePending = false;
bool announcedReady = false;
uint32_t homeId = 0;
uint32_t lastFrame_us = 0;

void setup() {
    Serial.setTxBufferSize(1024);
    Serial.begin(115200);
    ready = imu.begin() && estimator.begin();
    Serial.println(ready ? "# Settling. Hold still for Home (h). Calibrate with c."
                         : "# Startup failed. Check IMU wiring and reset.");
}

void handleCommand() {
    switch (Serial.read()) {
        case 'h': case 'H':
            homePending = true;
            break;
        case 'c': case 'C':
            homePending = false;
            imu.calibrateAndSave(Serial);  // Blocking, prints both prompts and save result.
            estimator.reset();
            conductor.reset();
            announcedReady = false;
            while (Serial.available()) Serial.read(); // Discard commands sent during movement.
            break;
    }
}

void sendHeights(const Eigen::Matrix4f& heights) {
    // Explicit row order, independent of Eigen's storage layout.
    Serial.print("H");
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            Serial.print(',');
            Serial.print(heights(row, col), 4);
        }
    }
    Serial.println();
}

void loop() {
    if (!ready) {
        delay(1000);
        Serial.println("# Startup failed. Check IMU wiring and reset.");
        return;
    }
    handleCommand();
    // One IMUDriver::updateRead() per attempt. Run filters at the sensor rate.
    if (!estimator.update()) return;
    if (estimator.hasValidOrientation() && !announcedReady) {
        announcedReady = true;
        Serial.println("# Ready. Hold still and press Set Home (h).");
    }
    if (homePending) {
        homePending = false;
        if (estimator.setHome()) {
            estimator.confirmStopped(); // Exercise velocity integration only.
            ++homeId;
            Serial.println("# Home captured. Streaming heights.");
        } else {
            Serial.println("# Still settling. Retry Set Home in a few seconds.");
        }
    }

    MotionData motion;
    motion.timestamp_us = estimator.get_timestamp_us();
    motion.homeId = homeId;
    motion.orientationValid = estimator.hasHome();
    motion.orientationHome = estimator.get_orientationHome();
    if (!conductor.update(motion)) return;

    // Limit only the serial output to 25 Hz (115 bytes per frame).
    if (motion.timestamp_us - lastFrame_us >= 40000) {
        lastFrame_us = motion.timestamp_us;
        sendHeights(conductor.get_heightMatrix());
    }
}
