# Theater Stage Prototype

Run the stage on a dual-core WEMOS LOLIN32 Lite with only a USB cable. Both simulation flags are enabled in Config.h. The ESP32 performs the real tilt dynamics, 4 x 4 surface generation, calibration and synchronized movement. The serial client supplies Home-relative orientation and receives commanded trajectories. There is no desktop UI or physical position feedback.

## Build and run

1. Install Arduino-ESP32 3.x (tested toolchain 3.3.11) and ArduinoEigen providing ArduinoEigenDense.h. Physical PWM builds also need Adafruit PWM Servo Driver Library and Adafruit BusIO. WiFi and ESP-NOW come with the ESP32 core.
2. Open Theater_Stage_Proto.ino and select WEMOS LOLIN32 Lite, or run the commands below in PowerShell from this directory. Build.ps1 accepts -Cli and -Config for other Arduino CLI installations.
3. Select the two switches in Config.h and rebuild after changes. A defined flag enables simulation even if defined as 0. Comment it out to disable it.
4. Upload to the stage board. Open one serial client at 460800 baud, 8N1, LF. Opening the port may reset the board. Wait for startup before streaming.

```powershell
./Build.ps1                 # compile only
./Build.ps1 -Port COM9      # compile and upload to your chosen port
```

| SIM_WAND_DATA | SIM_SERVO_OUTPUT | Input | Output |
|---|---|---|---|
| Defined | Defined | W lines | S lines, no PCA9685 |
| Defined | Off | W lines | PCA9685 |
| Off | Defined | ESP-NOW | S lines, no PCA9685 |
| Off | Off | ESP-NOW | PCA9685 |

**Physical output moves on boot.** With SIM_SERVO_OUTPUT off, the driver requests 0% (157 degrees) on channels 0 through 15, staggered by 150 ms each. Check clearance and linkage before enabling hardware. PCA9685 uses address 0x40, SDA 19, SCL 23 and 50 Hz PWM. The external status LED uses GPIO 25. A missing PCA at physical startup stops initialization with a fast blink. Simulation skips the PCA probe and startup delays.

## Design

```mermaid
flowchart LR
  PC[Serial client]
  Radio[Wand]
  subgraph Core0[Core 0]
    RX[SerialSimulator.readMotion]
    ESP[WandReceiver]
    C[TiltGravityConductor]
    TX[SerialSimulator.sendPendingServoState]
    LED[StatusLED.update]
  end
  PC -->|W| RX
  Radio -->|ESP-NOW| ESP
  RX -->|MotionData| C
  ESP -->|MotionData| C
  C -->|row-major percentages| F[ServoFrame queue]
  subgraph Core1[Core 1]
    S[ServoController.run]
    U[updateTrajectory]
    S --> U
  end
  F --> S
  S -->|atomic status| LED
  U -->|physical| PWM[PCA9685]
  U -->|simulation| Q[ServoState queue]
  Q --> TX
  TX -->|S| PC
```

| Source | Responsibility |
|---|---|
| Theater_Stage_Proto.ino | Initialize queues, select input, create tasks and convert the matrix to a frame |
| Config.h | Mode switches, UART rate, radio channel and pins |
| SerialSimulator.h/.cpp | Bounded line reception, motion decoding and partial UART writes |
| src/Conductor/ | Unmodified copy of Software Components v2/Conductor, including TestPatternConductor for future use |
| src/HardwareDriver/ | Updated v2-1 controller, queues, types and LED plus WandReceiver and WandPacket |
| tests/check_serial.py | Offline protocol examples and optional live serial smoke test |

Arduino builds the source subdirectories recursively under src. The sketch has no build-time dependency on the original project folders.

### Scheduling and ownership

| Task | Core | Priority | Stack bytes | Schedule |
|---|---:|---:|---:|---|
| conductorTask | 0 | 2 | 8192 | Poll input and service output, yield one tick |
| ledTask | 0 | 1 | 2048 | 20 ms |
| servoTask | 1 | 3 | 4096 | 20 ms with vTaskDelayUntil |

1. The selected receiver supplies MotionData. TiltGravityConductor.update consumes the source timestamp and Home-relative quaternion. Invalid poses produce no new servo frame. A Home ID change resets dynamics. Missing samples prime the next integration step with zero elapsed time.
2. On successful update, publishHeightMatrix reads height(row,col) explicitly, multiplies by 100 and rounds to uint8_t. Channel = 4 * row + col, starting at the top left. A new frame overwrites the one pending frame.
3. Core 1 processes commands, accepts the newest frame, checks timeout and PCA availability, advances the trajectory and updates LED status. Only Core 1 accesses the trajectory arrays.
4. Simulated output copies a whole ServoState into a one-element overwrite queue every cycle, including stationary cycles. Core 0 finishes any partial line before taking another snapshot. Slow transmission may skip snapshots without blocking Core 1.

```mermaid
sequenceDiagram
  participant Host
  participant Input as Core 0
  participant Frame as ServoQueue
  participant Servo as Core 1
  Host->>Input: W sample
  Input->>Input: Decode, update Conductor, round heights
  Input->>Frame: sendServoFrame
  loop Every 20 ms
    Servo->>Frame: receiveFrame if available
    Servo->>Servo: Compute synchronized movement
    Servo->>Frame: sendServoState in simulation
  end
  Input->>Frame: receiveServoState
  Input->>Host: S line in UART-sized chunks
```

## Servo changes from Theater Stage Components v2-1

The starting point is Magical_Theater_Stage in v2-1. The copied driver retains processCommands, processFrame, computeSyncSteps, updateTrajectory, timeout behavior, LED patterns and the four-entry command FIFO. The original files are unchanged.

- ServoController.h/.cpp conditionally exclude the Adafruit member, I2C initialization, PCA checks and recovery, direct release pulses, PWM writes and the physical startup delays. Simulation still initializes every channel at 0%. Controller debug prints were removed to keep protocol lines intact.
- ServoTypes.h adds the following 260-byte snapshot. ServoQueue.h adds sendServoState and receiveServoState only for simulated output. No command packet is exposed on serial.
- publishServoState runs after trajectory advancement. angleToPct inverts the existing per-channel calibration without clamping. Keep distinct 0% and 100% endpoints. The internal assembly setup command can request 0 degrees, outside normal travel.

```cpp
struct ServoState {
    uint32_t t_ms;
    float target_deg[NUM_CELLS];
    float current_deg[NUM_CELLS];
    float target_pct[NUM_CELLS];
    float current_pct[NUM_CELLS];
};
```

Normal calibration maps 0% to 157 degrees and 100% to 80 degrees. For either angle array the inverse is 100 * (angle - angleAt0[ch]) / (angleAt100[ch] - angleAt0[ch]). The largest channel error sets the movement scale. At 300 degrees/s and 20 ms the largest step is 6 degrees. Other channels scale proportionally with a 0.05 degree minimum step, limited by remaining travel.

After more than 500 ms without a frame, normal operation holds the current command. If still moving, the controller replaces the target with the current angle. The LED blinks slowly even if already stationary. Telemetry continues and contains no explicit timeout flag. A new valid frame resumes tracking.

## Serial protocol v1

ASCII CSV, decimal point, 460800 baud, 8 data bits, no parity, 1 stop bit. Terminate each record with LF. Input also accepts CRLF. Use one port for both directions. Ignore boot text and lines without the expected prefix. There are only two record types, no checksum, commands or acknowledgements.

### W — host to stage, SIM_WAND_DATA enabled

```text
W,seq,t_us,homeId,valid,qw,qx,qy,qz
```

| Index | Type | Meaning |
|---|---|---|
| 0 | W | Uppercase identifier |
| 1 | uint32 | Sequence, increment by one per sample |
| 2 | uint32 | Source time in microseconds, increasing |
| 3 | uint32 | Home generation, change when recentering |
| 4 | 0 or 1 | Home-relative orientation validity |
| 5–8 | float | Home-from-wand quaternion, scalar first |

Start at 50 samples/s. Send these lines 20 ms apart, then continue with increasing sequence and time. The first pose is neutral, the next two tilt 15 degrees around X, then an invalid pose and a new Home follow.

```text
W,1,20000,1,1,1,0,0,0
W,2,40000,1,1,0.991445,0.130526,0,0
W,3,60000,1,1,0.991445,0.130526,0,0
W,4,80000,1,0,1,0,0,0
W,5,100000,2,1,1,0,0,0
```

- Limit the line to 127 bytes before LF, counting an optional CR. Oversized lines are discarded through LF. Missing fields, nonfinite numbers, duplicate or backward counters and degenerate valid poses are silently rejected. Valid poses are normalized.
- Unsigned differences accept natural rollover. Keep both counters advancing across pauses. Reset the stage before restarting counters from zero. A new Home ID alone does not restart timestamps.
- A sequence gap or more than 500 ms between accepted packets marks a gap. Invalid orientation still advances the stream counters. Stop sending to exercise the stage timeout.

### S — stage to host, SIM_SERVO_OUTPUT enabled

```text
S,t_ms,target_deg[0..15],current_deg[0..15],target_pct[0..15],current_pct[0..15]
```

Brackets describe expanded fields. Each line contains **66 fields** including the identifier. Time is unsigned ESP32 milliseconds at publication, independent of W time. All 64 values use two decimal places. Allow 640 bytes per line. Expect up to 50 snapshots/s.

| Zero-based fields | Meaning |
|---|---|
| 0 | S |
| 1 | t_ms |
| 2–17 | Accepted target angles in degrees |
| 18–33 | Speed-limited commanded angles in degrees |
| 34–49 | Target heights in percent |
| 50–65 | Commanded heights in percent |

Each group uses the same channel layout.

```text
 0  1  2  3
 4  5  6  7
 8  9 10 11
12 13 14 15
```

For a full-height request starting at 0%, the first step for that channel is target 80.00 degrees, current 151.00 degrees, target 100.00%, current 7.79%. Current describes the software command before PWM quantization. The firmware cannot measure shaft movement, load or backlash.

## Physical wand compatibility

WandPacket.h comes from From Meen's/Embeded_Miniproject_code-main/Wand_RX. The receiver expects that packed 50-byte layout on WAND_CHANNEL (default 1). The Wi-Fi callback enqueues matching-size packets without waiting. Core 0 reads seq, t_us, state and quat in WXYZ order. Acceleration and velocity are unused. Wand_TX/WandStateMachine.cpp sets flag bit 2 for valid orientation, although the packet header omits that detail. Only WS_RUNNING with bit 2 set and a usable quaternion supplies valid orientation.

The packet has no Home ID. The adapter increments a local generation on entry to WS_SET_HOME. A missed transition cannot be recovered from this packet. The existing Wand_TX can rehome while remaining in WS_RUNNING, so this event cannot reset the receiver dynamics. The radio pose is LeveledHome. Serial W samples use explicit Home IDs. Restart the receiver if the transmitter resets its counters. The prototype accepts any sender with the matching packet size on the channel. Use an isolated bench setup.

## Verification

```powershell
python tests/check_serial.py         # offline example and malformed record checks
python -m pip install pyserial       # only needed for live testing
python tests/check_serial.py COM9    # freshly reset board, both flags enabled
```

The offline check exercises the host decoder against synthetic data. The live check sends malformed lines, neutral samples and tilt, then stops sending. It checks field count, calibration, movement bounds on consecutive cycles, changing targets and a stationary tail. Close other port clients first.

For hardware commissioning, compile each flag combination. Test radio with simulated output first, then physical output with controlled W samples. Check channel order, startup motion, LED timeout and recovery, and PCA reconnection before combining both devices. Physical output builds do not emit S records.
