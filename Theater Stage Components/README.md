# Theater Stage | A guide for the next developer

Open [Magical_Theater_Stage.ino](Magical_Theater_Stage/Magical_Theater_Stage.ino) in Arduino IDE. It starts three tasks on a WEMOS LOLIN32 Lite. The browser decides **which heights to request**, the ESP32 decides **how quickly to move**, and the PCA9685 generates **the pulses for 16 servos**. There is no wand receiver or measured platform height in this sketch.

> **Before trying the assembly controls** — The Thai setup panel says **70°** for ขึ้นสุด, but `SETUP_UP_ANGLE` in [ServoController.cpp](Magical_Theater_Stage/ServoController.cpp) is **0°**. Normal full height is **80°**. The split preserves the original discrepancy. Leave Setup Up unused until the intended angle and linkage clearance are verified. Even opening the page sends zero-height targets.

## First run

1. Select **WEMOS LOLIN32 Lite** under the Espressif ESP32 core. The sketch uses the 3.x LEDC API. Install **Adafruit PWM Servo Driver Library**, **Adafruit BusIO** and **WebSockets** by Markus Sattler. All source tabs must stay together in the sketch folder.
2. Check the stage wiring against [Config.h](Magical_Theater_Stage/Config.h). SDA is GPIO 19, SCL is GPIO 23, and the driver must answer at I²C address `0x40`. The indicator uses GPIO 25 through a 220–330 Ω resistor to the LED, then ground. Servo supply sizing and mechanical limits are outside the sketch.
3. Open Serial Monitor at **115200 baud**. On startup the LED comes on and the board probes the driver. If it fails, the LED blinks rapidly and startup stops **before Wi-Fi starts**. Check the bus, then reset.
4. Join **MagicalStage** with the default password `12345678` and open [the stage controller](http://192.168.4.1). The actual IP is also printed over serial. Use one active control tab. Once the mechanism is ready, start with a small manual change to one cell.

## Follow one movement

```text
Phone or laptop                         ESP32
  GET /  ---------------- HTTP 80 ----> webTask on core 0
  Page   <----------------------------- handleRoot() serves WebPage.h
  Drag or pattern
       |                               handleWebMessage()
       +---- WebSocket 81, text ------>    |             |
                                     heights          commands
                                        v                v
                                   qFrame [1]        qCmd [4]
                                        |                |
                                        +------ + -------+
                                                v
                                        servoTask on core 1
                                          |             |
                                I²C over SDA/SCL    stageStatus
                                          v             v
                                   PCA9685 0x40    ledTask on core 0
                                          |             |
                                   16 PWM outputs    GPIO 25
```

The grid is numbered across each row, starting at the upper left in the browser. The physical layout follows the channel wiring.

```text
 0   1   2   3
 4   5   6   7      channel = row * 4 + column
 8   9  10  11      row and column start at zero
12  13  14  15
```

Drag the second cell in the second row halfway up while the others are down. The page sends this text over WebSocket every 50 ms while connected and able to send.

```text
0,0,0,0,0,50,0,0,0,0,0,0,0,0,0,0
```

1. `handleWebMessage()` reads 16 values. `sendServoFrame()` copies them, adds a sequence number and timestamp, and replaces the pending frame.
2. At the next servo update, channel 5 gets a target of **118.5°**. Starting at 157°, its first step is to 151° if it has the farthest to travel.
3. Each step sends a new pulse width to the driver. After seven updates the commanded angle reaches 118.5°, or about **1,832 µs** per pulse. Mechanical travel can lag. The browser displays 50 as soon as you drag because it shows its own request.

## Where to read or edit

Inside [the sketch folder](Magical_Theater_Stage/), headers describe what other files can use. The corresponding `.cpp` files contain the implementation. Start with the main sketch, then follow the operation you care about.

| File | Responsibility and entry points |
|---|---|
| [Magical_Theater_Stage.ino](Magical_Theater_Stage/Magical_Theater_Stage.ino) | Startup order, task priorities, stack sizes and core assignments |
| [Config.h](Magical_Theater_Stage/Config.h) | Network, LED, I²C pins, driver address, PWM frequency and cell count |
| [StageTypes.h](Magical_Theater_Stage/StageTypes.h) | Shared `ServoFrame`, `ServoCmdType` and `ServoCmd` definitions |
| [StageQueue.h](Magical_Theater_Stage/StageQueue.h) / [implementation](Magical_Theater_Stage/StageQueue.cpp) | `initStageQueues()`, `sendServoFrame()`, `sendServoCmd()` and both queue handles |
| [StatusLED.h](Magical_Theater_Stage/StatusLED.h) / [implementation](Magical_Theater_Stage/StatusLED.cpp) | `initStatusLED()`, status codes, `stageStatus` and `ledTask()` |
| [ServoController.h](Magical_Theater_Stage/ServoController.h) / [implementation](Magical_Theater_Stage/ServoController.cpp) | `initServoController()`, calibration arrays, angle conversion, synchronized steps and `servoTask()` |
| [WebController.h](Magical_Theater_Stage/WebController.h) / [implementation](Magical_Theater_Stage/WebController.cpp) | `initWebController()`, HTTP route, WebSocket callbacks, text parsing and `webTask()` |
| [WebPage.h](Magical_Theater_Stage/WebPage.h) | HTML, CSS and JavaScript. Find `patternValue()` for wave, plus/cross, ripple and spiral. Find `setInterval` for frame timing. |

The grid size is also embedded in the JavaScript, pattern arrays, CSS and calibration tables. Changing `NUM_CELLS` alone will not resize the stage.

## How the two cores share work

`setup()` starts serial, LED, driver, queues and network in that order. It then creates tasks pinned to specific cores. FreeRTOS schedules each ready task on its assigned core. A delay lets another task run. The two cores can work concurrently. `loop()` deletes its own Arduino task with `vTaskDelete(NULL)`. The three application tasks continue.

| Task | Core | Priority | Stack bytes | Work and timing |
|---|---:|---:|---:|---|
| `webTask` | 0 | 1 | 6144 | Services HTTP and WebSocket, then waits 2 ms |
| `ledTask` | 0 | 1 | 2048 | Reads status, calculates brightness, waits 20 ms |
| `servoTask` | 1 | 3 | 4096 | Uses `vTaskDelayUntil` to aim for a fixed 20 ms cycle |

Priority affects ready tasks on the same core. The web and LED tasks take turns alongside system work. The first servo cycle is special. It commands channels 0–15 to home one by one with 150 ms between writes, spending about **2.4 seconds** in initialization. The web page may already be available during that time.

In each normal cycle the servo task drains commands, takes at most one frame, checks for timeout and driver health, advances the commanded angles, then reports status. A frame can change the target in the same cycle as a command. The frame timestamp is recorded for reference. Timeout uses the local time when the task consumes a frame.

## Software API and communication

From a normal FreeRTOS task after queue initialization, include `StageQueue.h`. The following function illustrates the same grid as the browser example. It sends one complete target and leaves the other 15 cells commanded down.

```cpp
#include "StageQueue.h"

void requestHalfHeightOnChannel5() {
  uint8_t heights[NUM_CELLS] = {};
  heights[5] = 50;
  sendServoFrame(heights);
}
```

- **Frames** — `void sendServoFrame(const uint8_t pct[NUM_CELLS])` expects 16 bytes in the range 0–100. The caller must supply the full array. The function copies it before returning. The one-slot queue favors the latest pose, so slow consumers skip intermediate poses.
- **Commands** — `void sendServoCmd(ServoCmdType t)` queues a discrete action, for example `sendServoCmd(CMD_RELEASE);`. Four entries fit in order. A full queue can cause a send to fail after a 10 ms wait. The original function ignores the return code. Neither API acknowledges physical completion.
- **Browser messages** — Use plain text, not binary C++ structs. Send exactly 16 comma-separated integers. The parser clamps values to 0–100, ignores messages of 128 bytes or more and drops short lists. It uses `atoi` and stops after 16 tokens, so malformed tokens can become zero and extra fields are ignored.

| Browser action | WebSocket text | Internal action |
|---|---|---|
| Lower all | 16 zeros | The page leaves setup if needed and sends zero frames. There is no web token for `CMD_HOME`. |
| Release | `CMD:R` | `CMD_RELEASE` stops PWM pulses. Power stays connected. |
| Resume | `CMD:G` | `CMD_RESUME` rewrites the stored commanded angles and resumes stepping. |
| Assembly up | `CMD:UP` | `CMD_SETUP_UP` selects 0° on every channel. See warning above. |
| Assembly down | `CMD:DOWN` | `CMD_SETUP_DOWN` selects normal 0% height, currently 157°. |
| Exit assembly | `CMD:RUN` | `CMD_RUN` allows incoming frames to set targets again. |

Setup commands also cancel release. During setup, frames refresh the timeout clock but their heights are ignored. During release, ordinary frames can still update targets. The internal `CMD_HOME` clears release and targets zero height, but does not exit setup or prevent another frame from replacing the target.

**Adding a wand later** — Pick one active controller before sending frames. An idle browser keeps transmitting every 50 ms, and two producers would also share an unprotected sequence counter. Route inputs through a single task that chooses the source and calls the queue API. Keep motor writes in `servoTask`. No ESP-NOW receiver is included here.

## Motor driving and calibration

The browser sends up to 20 poses per second. The ESP32 updates its motion plan 50 times per second. The PCA9685 independently repeats each programmed pulse at 50 Hz, even between I²C writes. These are three separate timing mechanisms.

| Function in ServoController.cpp | Calculation |
|---|---|
| `pctToAngle()` | Clamp the requested height, then interpolate from `angleAt0[ch]` to `angleAt100[ch]`. With the reversed linkage, angle = 157 − 0.77 × height percent. |
| `computeSyncSteps()` | Maximum change = 300°/s × 0.020 s = 6° per update. Scale each channel by its distance divided by the largest distance, with a 0.05° minimum step. The last step is limited to the remaining distance. |
| `writeAngle()` | Clamp to 0–180°, then map linearly from `minUs[ch]` to `maxUs[ch]`, currently 450–2550 µs. The driver library translates microseconds to timer counts. |

Use `angleAt0` and `angleAt100` for each linkage’s normal working endpoints. The pulse arrays define the servo signal conversion. These are different adjustments. A halfway angle does not guarantee halfway vertical travel. The code has no sensor to detect binding, missed motion or drift after release.

## Diagnosing a stationary stage

| Indicator | What to check |
|---|---|
| Fast blinking | Check I²C first. At boot the software waits for reset. During operation it probes once per second and reinitializes a returning driver, restoring stored positions unless released. |
| Two flashes every 1.5 s | Outputs are released. Use Resume when ready. |
| Slow blinking | No frame consumed for over 500 ms. Keep the page active and check its connection. During normal motion the target freezes at the last commanded step. The stage does not automatically lower or release. |
| Solid after startup | Frames are arriving. Check setup mode, channel mapping and the physical mechanism. The indicator cannot confirm movement. |

The browser retries a closed WebSocket after 1.5 seconds. A pattern runs once, sends zeros and returns to manual mode. A backgrounded tab may stop sending regularly. The status LED reports the highest-priority condition in the table, with driver failure first.

## Verification record

Both the [original sketch](../From%20Grich/Magical_Theater_Stage/Magical_Theater_Stage.ino) and this version compiled for `esp32:esp32:lolin32-lite` using Espressif core 3.3.11, Adafruit PWM Servo Driver Library 3.0.3, Adafruit BusIO 1.17.4 and WebSockets 2.7.2. The libraries were supplied from a temporary build directory. Install them through Library Manager to reproduce the build in the IDE.

| Build | Flash bytes | Global RAM bytes |
|---|---:|---:|
| Original | 989,534 | 50,400 |
| Modular | 989,610 | 50,400 |

The embedded webpage matched the original byte for byte. With simulated browser controls and a mock WebSocket, each of the four patterns generated 16 values in range and ended at zero. The manual channel 5 example also matched. No firmware was uploaded. Live Wi-Fi, task timing, LED behavior and servo travel remain unverified on hardware.
