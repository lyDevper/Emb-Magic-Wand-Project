#include <Wire.h>
#include <MPU9250.h>

#define CALIBRATE true

constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;

MPU9250 imu;

void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  delay(1000);

  if (!imu.setup(0x68)) {
    Serial.println("MPU9250 connection failed!");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("MPU9250 connected!");

  // Calibration --------------------------------
  if (CALIBRATE) {

    imu.verbose(true);

    Serial.println("Keep the IMU stationary and level.");
    delay(5000);

    imu.calibrateAccelGyro();

    // Retrieve calculated biases
    float ab[3];
    float gb[3];

    for (int i = 0; i < 3; i++) {
      ab[i] = imu.getAccBias(i);
      gb[i] = imu.getGyroBias(i);
    }

    Serial.printf("Acc Bias: %.3f, %.3f, %.3f\n",
                  ab[0], ab[1], ab[2]);

    Serial.printf("Gyro Bias: %.3f, %.3f, %.3f\n",
                  gb[0], gb[1], gb[2]);

    // Reinitialize to establish a fresh register state
    if (!imu.setup(0x68)) {
      Serial.println("Reinitialization failed.");
      while (true) delay(1000);
    }

    // Explicitly restore the calculated offsets
    imu.setAccBias(ab[0], ab[1], ab[2]);
    imu.setGyroBias(gb[0], gb[1], gb[2]);

    Serial.println("Accel/Gyro calibration applied.");

    // Temporarily skip magnetometer calibration
    // so we can isolate the problem.

    imu.verbose(false);
  }
}

void loop() {

  if (imu.update()) {

    float ax = imu.getAccX();
    float ay = imu.getAccY();
    float az = imu.getAccZ();

    float gx = imu.getGyroX();
    float gy = imu.getGyroY();
    float gz = imu.getGyroZ();

    Serial.printf(
      "Acc: %.3f, %.3f, %.3f | Gyro: %.3f, %.3f, %.3f\n",
      ax, ay, az, gx, gy, gz);
  }
  delay(10);
}