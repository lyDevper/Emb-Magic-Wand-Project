# Theater Stage Lab

MATLAB R2025a desktop client for Theater_Stage_Proto. From this directory run

```matlab
Run_Theater_Stage_Proto("demo")  % interactive synthetic display (demo)
```
To run:
Disconnect the ESP32 from another program. Open MATLAB to execute
```matlab
serialportlist("available") % check for the ESP32 port
```
```matlab
Run_Theater_Stage_Proto          % select a port and connect
Run_Theater_Stage_Proto("COM9")  % connect, specifying the port, then press Start
```

For live testing enable SIM_WAND_DATA and SIM_SERVO_OUTPUT on the ESP32. Close any other serial client. Opening the port can reset the board. With physical PWM enabled, the stage moves on boot and sends no S records. The app cannot detect firmware flags. With physical wand input and simulated output, connect and leave TX stopped to monitor only.

## Controls

- Drag the pad or use sliders and numeric fields. Right is positive pitch and up is negative roll. The pad limits the roll/pitch vector to 50 degrees. The small inner ring indicates the firmware's 3 degree deadband. Spring return centers on mouse release.
- Center returns to the existing reference. Set Home stores the current pose, increments homeId and resets the relative controls. The next valid W sample gives the Conductor a new reference. Neither button sends a stage motor command.
- Step alternates level and positive pitch. Sine drives pitch. Circle rotates the input vector. Amplitude is in degrees and period in seconds. Manual edits override a pattern.
- Stop pauses W transmission while incoming telemetry continues. Start restarts pattern phase. Invalid pose clears the validity bit. Drop skips every fifth sample while advancing the sequence. Continuous loss or invalid input lets the firmware hold after 500 ms.
- Drag the plot to rotate. Toggle layers or choose Top, 3D or Reset. Wider cyan blocks represent targets (width 0.94, opacity 20%). Blue blocks represent commanded angles converted to heights (width 0.76, opacity 95%). These are software commands without mechanical feedback.
- The dropdown changes numeric map labels. Color and block height always represent percent. Max and RMS are differences in percentage points. STALE means no S line arrived for 500 ms, independent of the firmware's input timeout.

## Data flow

```mermaid
flowchart LR
  Pad[Pad or pattern] --> W[WandSimulator]
  W -->|Home-relative WXYZ| UART[StageSerial]
  UART -->|W| ESP[ESP32 Conductor and servo task]
  ESP -->|S| UART
  UART -->|Latest complete snapshot| V[StageViewer]
```

Run_Theater_Stage_Proto owns the window and two drop-on-busy timers. The 20 ms timer uses actual elapsed microseconds. A line callback handles incoming serial data independently of the 50 ms display timer. Rates are measured, not guaranteed. Closing the window deletes timers and closes the port.

460800 baud, 8N1, ASCII CSV, LF. See [firmware protocol](../Theater_Stage_Proto/README.md#serial-protocol-v1).

```text
W,seq,t_us,homeId,valid,qw,qx,qy,qz
S,t_ms,target_deg[16],current_deg[16],target_pct[16],current_pct[16]
```

S contains 66 fields. Each row-major group is transposed after MATLAB reshape. Channel 0 is upper left, channel 15 lower right. Keep counters increasing within a session. If restarting the app without a board reset, reset the receiver before streaming from the new counters.

Demo uses a synthetic Gaussian valley and delayed heights to exercise the display. It does not run the embedded physics, radio, UART or timeout logic. Demo RX counts synthetic rendering samples.

## Checks

```matlab
addpath tests
TestApp
```

The offline checks include quaternion and packet cases, an animated demo, block geometry, screenshot export and cleanup. On hardware check rightward pitch and upward pad movement, then stop TX and verify continuing S records. Confirm rates on the target computer.

