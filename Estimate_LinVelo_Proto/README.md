# Estimate_LinVelo_Proto

This standalone ESP32-S3 sketch uses copies of the v2 IMUDriver and Estimator with the v1 SerialTransmitter. Editing these copies does not update the shared components.

## Run with MATLAB

1. Connect the MPU9250 at 0x68 with SDA on GPIO 8 and SCL on GPIO 9. Upload [Estimate_LinVelo_Proto.ino](Estimate_LinVelo_Proto.ino) using the board's serial settings.
2. Close Serial Monitor. In [Run_WandDashboard.m](../Matlab/Wand%20IMU%20Dashboard/Run_WandDashboard.m), select serial mode, the board's COM port and 115200 baud. Run the script.
3. Allow three seconds of valid readings for orientation to settle. Aim the wand and click **Set Home**. Hold still and click **Confirm Rest** to initialize velocity.
4. Move the wand. The dashboard shows full Home axes, including the captured tilt. Recenter whenever needed. Confirm rest again after an interruption or when physically stopped.

## Serial commands

The loop reads one ASCII character per pass. Newlines are optional. Use a serial terminal with MATLAB disconnected for commands beyond the two dashboard buttons.

| Command | Effect |
| --- | --- |
| h or BOOT | Capture Home and LeveledHome on the next fresh sample. Preserve velocity. |
| v | Confirm a physical stop and zero velocity on the next fresh sample. |
| p | Pause transmission while the estimator continues sampling. |
| s | Resume streaming. |
| c | Run the driver's blocking calibration and save it. Follow the terminal prompts. On success streaming restarts with a new reference. |
| r | Restart the IMU and estimator, including recovery from Fault. |

Starting enters Streaming on success. Setup or calibration failure enters Fault, where only r is accepted. Reissue h and v after a restart or calibration. MATLAB's **Pause View** freezes the display locally and does not send p.

The estimator uses its default 200 Hz configuration with 15 Hz acceleration LPF, 0.1 Hz velocity HPF and manual stops. The sketch targets 20 tagged JSON packets per second. UART congestion can reduce that rate. Unavailable signals are sent as null. No second IMU read is performed for telemetry.
