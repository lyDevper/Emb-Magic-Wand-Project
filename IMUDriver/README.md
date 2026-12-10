# IMUDriver

An Arduino ESP32 driver for the wand project's MPU9250. Add this directory and the
workspace's `MPU9250_fixed` directory as Arduino libraries. Install `Eigen` version
`0.3.2` from Arduino Library Manager with its `ArxTypeTraits` dependency. The Arduino
CLI command below passes both local libraries explicitly. Run it from the workspace root.

```powershell
arduino-cli lib install 'Eigen@0.3.2'
arduino-cli compile --fqbn esp32:esp32:esp32s3 --library '.\IMUDriver' --library '.\MPU9250_fixed' '.\IMUDriver\examples\IMUDriverBench'
```

## Call from a sketch

Create an `IMUDriver` instance, call `begin()` in `setup()`, then poll
`read()` in `loop()`. The driver stores the sample internally. Call getters
after `read()` returns `true` to consume fresh data. A failed read preserves
the previous values. Both startup and recalibration clear the cached sample.

```cpp
if (driver.read()) {
    Serial.println(driver.getAcceleration_g().z(), 3);
}
```

The ESP32-S3 bench defaults are SDA 8, SCL 9, 400 kHz, and address `0x68`.
Pass an `IMUDriver::Config` to set different pins, address, `i2cClock_Hz`, or
`MPU9250Setting` values. For a shared bus the application already started,
set `config.initializeWire = false` and pass the bus to `begin(config, wire)`.
Use each driver instance from one task. Retry a failed initialization with `begin()`.

Accelerometer and gyro use the MPU9250 sensor axes. The magnetic-field vector
uses the AK8963 axes exposed by the fork and may carry its last reading forward.
The quaternion and roll/pitch/yaw use the fork's aircraft convention with positive
Z down. Euler XYZ follows the fork's sensor convention. Linear acceleration is in
the moving accelerometer axes. Check `hasValidLinearAcceleration()` before consuming it
and allow time for the attitude filter to settle after setup or recalibration.
`getTimestamp_us()` returns the local `micros()` at read completion. Use unsigned
subtraction for elapsed time.

## Bench calibration

Open `IMUDriverBench` at 115200 baud. `Defaults (uncalibrated)` indicates compiled-in
zero biases and unit magnetometer scales. Send `c` while the bench is attended.
Keep the IMU level and still for the first phase, then rotate it through all three
axes when prompted. The example requests a save after the full calibration succeeds.
Reboot to check that the status is `Restored`. The driver uses the `wand-imu-cal`
namespace and `calibration` key on this ESP32. Recalibrate after moving the module
to a different assembly or replacing the sensor.

After the filter settles, compare the CSV at rest in level, pitched, rolled, and
inverted poses. The acceleration magnitude should be near 1 g and the compensated
vector near zero. Each `linear_valid` value identifies whether the corresponding
compensated vector was computed for that sample.
