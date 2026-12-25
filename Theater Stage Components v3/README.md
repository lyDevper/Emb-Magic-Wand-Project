# Theater Stage Components v3

The ESP32 runs the 4 × 4 stage independently. Python provides optional USB control and diagnostics. No network, web server or browser is used.

[Illustrated OpenDocument guide](docs/Stage-v3.odt) · [PDF copy](docs/Stage-v3.pdf) · [Protocol](docs/protocol.md) · [Hardware checklist](docs/bench.md)

![Stage control in simulation](docs/dashboard.png)

## Run the dashboard

From this folder on Windows, use Python 3.10+ with pip. This checkout includes local test dependencies for the installed Python 3.13. For a clean installation use the following commands.

```powershell
cd dashboard
python -m venv .venv
.\.venv\Scripts\python -m pip install .
.\run.bat --mock
```

Use **run.bat** without arguments for a real board. Select the COM port and Connect. Close the Arduino serial monitor first. Simulation uses an approximate model and cannot exercise the driver. For a packaged installation the console entry point is `theater-stage`.

## Build the ESP32 sketch

Open [Magical_Theater_Stage.ino](firmware/Magical_Theater_Stage/Magical_Theater_Stage.ino) in Arduino IDE. Select WEMOS LOLIN32 Lite. Install Espressif ESP32 3.x, ArduinoJson 7, Adafruit PWM Servo Driver Library and Adafruit BusIO. Keep all sketch tabs together. CLI equivalent from the v3 directory:

```powershell
arduino-cli compile --fqbn esp32:esp32:lolin32-lite firmware/Magical_Theater_Stage
```

Review [bench checks](docs/bench.md) before uploading. **Boot commands all channels to home** over approximately 2.4 s. The dashboard sends no movement on connect, but USB control lines can reset a board. Assembly Up is intentionally unavailable.

## Developer map

![Stage control path](docs/architecture.png)

- [StageEngine](firmware/Magical_Theater_Stage/StageEngine.h) arbitrates inputs. Add future wand selection here. [PatternGenerator](firmware/Magical_Theater_Stage/PatternGenerator.h) computes the four effects.
- [StageQueue](firmware/Magical_Theater_Stage/StageQueue.h) exposes sendMotorFrame, receiveMotorFrame, sendMotorCommand and receiveMotorCommand. Keep one producer. A full grid replaces the pending target. Only ServoController consumes it.
- [SerialController](firmware/Magical_Theater_Stage/SerialController.cpp) handles bounded NDJSON and publishes snapshots. [ServoController](firmware/Magical_Theater_Stage/ServoController.cpp) owns I²C, calibration and trajectory steps.
- [Dashboard](dashboard/theater_stage/app.py) connects [Qt widgets](dashboard/theater_stage/widgets.py) to the [serial worker](dashboard/theater_stage/link.py) or [simulator](dashboard/theater_stage/mock.py).
- From dashboard, install pytest into the same environment, then run `.\.venv\Scripts\python -m pytest ..\tests -q`. These tests use simulated data. The firmware still requires bench verification.

![Motion samples](docs/patterns.png)

