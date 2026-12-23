# Conductor to Stage · LOLIN32 Lite

This sketch runs without a wand. Use one browser tab to control the stage and MATLAB to compare the requested 4×4 surface against the angle commands after speed limiting. The servos provide no position feedback.

## Board and wiring

Use **WEMOS LOLIN32 Lite** under Espressif Arduino ESP32 3.x. The sketch uses Eigen (ArduinoEigenDense.h), Adafruit BusIO, Adafruit PWM Servo Driver Library and WebSockets by Markus Sattler.

| Connection | Assignment |
|---|---|
| PCA9685 SDA / SCL | GPIO 19 / 23 |
| PCA9685 address / PWM | 0x40 / 50 Hz |
| External status LED | GPIO 25 through a series resistor |
| Serial | USB UART, 230400 baud, LF |
| Servo channels | 0–3 top row, 4–7 next, 8–11 next, 12–15 bottom |

Use a separate servo supply and common ground. Verify the linkage with one unloaded servo before connecting the full assembly. **Every reset sends 0% (157°) to channels 0 through 15, staggered by 150 ms. Opening a serial port can reset the board.** Normal full height is 80°. The original assembly override that requested 0° is omitted. Home sends the normal 0% target.

## Run

1. Open Conductor2Stage_Proto.ino in the Arduino IDE, select the board and port, then upload. Alternatively run `./Build.ps1` from this folder in PowerShell to compile. Add `-Port COM9` to upload to that port.
2. Close Serial Monitor. In MATLAB change to this folder and run `Run_Conductor2Stage_Proto("COM9")` with the board's port. Omit the argument for one available port. Use `"demo"` for simulated data or `"test"` for hidden plot checks.
3. After startup, join **MagicalStage** with password **12345678** and open http://192.168.4.1/ . The firmware also prints the AP address. A rapidly blinking LED at boot means the PCA9685 probe failed. Check power, pins and address, then reset.
4. Choose **TestPatternConductor**, select **Sequential**, set height to 10% and period to 16 seconds, then Start. Check one channel per second from top left to bottom right. Compare the two MATLAB plots. Try Wave at 25% and 3 seconds. The diagonal and ripple timings match the web patterns at 2.6 and 2.1 seconds respectively.
5. Pause freezes pattern time. The servo controller finishes approaching that target. Reset requests the pattern's first frame, which can be above zero for Flat and Sequential. Home stops playback and requests zero. Release disables pulses. Resume restores the last commanded angles and leaves playback stopped. Ensure clearance before resuming.
6. In Web mode, drag a cell or select a browser animation. Browser frames arrive every 50 ms after interaction. A 500 ms timeout holds the current command. Switching sources holds the stage until new input. **An active board pattern keeps running if the browser disconnects.** Reconnect to stop it. Loading the page alone sends no heights.

## Data path

The control task owns the web server and TestPatternConductor. An overwrite queue carries the latest complete grid and control flags together. The servo task consumes it every 20 ms and applies the existing synchronized stepping algorithm (300°/s limit). Each completed cycle, including stationary cycles, produces one paired sample. The initial staggered startup precedes this stream.

A 16-record FIFO feeds a dedicated serial task. Each line has 38 comma-separated fields.

```text
S,sequence,millis,dropped,status,source,target0,...,target15,command0,...,command15
```

- Both grids are integers in hundredths of one percent (0–10000). MATLAB divides by 100 for display. The requested grid is the active target accepted by the servo task. Hold and timeout use the held command as the target. Commands are calculated from the trajectory angles before PWM pulse quantization.
- Status 0 active, 1 web timeout, 2 released, 3 PCA fault. Source 0 web, 1 Conductor. During release or a detected fault the command grid retains the last angles. The driver is probed every second and outputs are restored when it returns.
- Sequence and millis are wrapping unsigned 32-bit counters. Dropped counts samples discarded on the board if the FIFO fills. MATLAB counts missing sequence numbers separately. The two counts can overlap.
- MATLAB parses all complete samples, refreshes graphics up to 20 Hz and reports the largest absolute difference between the grids. Non-data lines are ignored.

## Checks

Run `node tests/web.cjs` from this folder for browser logic checks with a simulated socket. The MATLAB test uses synthetic records. For bench verification, check the channel order, transition from Web to Conductor, pause and resume, a browser reconnect and a minute of live data with zero missing samples. A physical test is required to verify servo travel, power and timing.
