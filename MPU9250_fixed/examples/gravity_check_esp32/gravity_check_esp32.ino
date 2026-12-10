// Compare measured acceleration, the estimated stationary component, and linear acceleration.
#include <MPU9250_fixed.h>

constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;
constexpr uint32_t PRINT_INTERVAL_US = 50000;

MPU9250 imu;
bool imuReady = false;
uint32_t lastPrintUs = 0;

void setup() {
    Serial.begin(115200);
    Wire.begin(SDA_PIN, SCL_PIN);
    imuReady = imu.setup(0x68);
    if (!imuReady) {
        Serial.println("MPU9250 setup failed. Check the I2C address, wiring, and AK8963.");
        return;
    }
    Serial.println("t_us,ax_g,ay_g,az_g,rest_x_g,rest_y_g,rest_z_g,lin_x_g,lin_y_g,lin_z_g");
}

void loop() {
    // Poll at the sensor rate and limit only serial output.
    if (!imuReady || !imu.update() || !imu.hasValidLinearAcceleration()) return;

    const uint32_t now = micros();
    if (now - lastPrintUs < PRINT_INTERVAL_US) return;
    lastPrintUs = now;

    const float ax = imu.getAccX();
    const float ay = imu.getAccY();
    const float az = imu.getAccZ();
    const float lx = imu.getLinearAccX();
    const float ly = imu.getLinearAccY();
    const float lz = imu.getLinearAccZ();
    Serial.printf("%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                  static_cast<unsigned long>(now), ax, ay, az,
                  ax - lx, ay - ly, az - lz, lx, ly, lz);
}
