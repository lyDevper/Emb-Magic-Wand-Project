# Tilt_Gravity_Consuctor_Proto

This ESP32-S3 example uses the v2 IMUDriver defaults (MPU9250 at 0x68, SDA 8, SCL 9, 200 Hz). Install ArduinoEigen and the project's MPU9250_fixed library in Arduino IDE.

## Run

1. Open PowerShell in this folder. Run `./Build.ps1` to compile or `./Build.ps1 -Port COM9` to compile and flash. Substitute your board's port. The script stages the current v2 sources in a temporary sketch, so opening the .ino directly skips required files.
2. Close Serial Monitor. In MATLAB, change to this folder and run `Run_Tilt_Gravity_Consuctor_Proto("COM9")`. Use `"demo"` for a static test pattern without a board. Close the figure to release the port.
3. Wait for the sensor to settle for at least three seconds. Hold the wand still at the neutral angle and click **Set Home**. Tilt to move the valley. Set Home again to recenter it and restart velocity from zero.
4. For calibration, click **Calibrate**. Keep the sensor level and still, then follow the figure-eight prompt until movement is complete. The driver saves calibration to flash. Wait for settling and set Home again.

## Serial interface

At 115200 baud, send `h` for Home or `c` for calibration. The sketch accepts either case and ignores line endings. Calibration blocks sampling. Text lines report status.

Each matrix line starts with `H,` and contains 16 comma-separated heights in [0, 1], row by row from the upper left, ending in CRLF. Row 1 is high Y. The 3D plot connects the same 16 samples shown on the heatmap. The board computes all heights and sends up to 25 frames/s.

Estimator.update() reads the IMU once per attempt. The conductor consumes only the timestamp, Home orientation and validity, plus a Home counter. Velocity integration runs after a stationary Home capture and has no effect on heights.
