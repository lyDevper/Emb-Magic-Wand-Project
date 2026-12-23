# Conductor V1 · From wand tilt to 16 motor heights

**Tilt the wand to move a depression across the stage.** The tilt applies a downhill force to a virtual cursor. The cursor carries the lowest point of a smooth surface. When the wand levels, the force fades and drag slows the cursor. It can stop anywhere on the stage because there is no centering spring.

The implemented C++ component takes a decoded Home orientation and produces a normalized 4×4 height matrix. Desktop tests passed and the ESP32-S3 test sketch compiled. Wireless decoding, physical motor calibration and live hardware testing remain separate integration work.

## Bench test without a wand

Use [TestPatternConductor](../conductor/TestPatternConductor.h) with the same
4×4 matrix consumer as the tilt conductor. This Arduino example prints the
top-left cell at 25 Hz. It sends no servo commands.

```cpp
#include "TestPatternConductor.h"

TestPatternConductor conductor;

void setup() {
    Serial.begin(115200);
    conductor.setPattern(TestPatternConductor::Pattern::WAVE);
    conductor.setAmplitude(0.25f);
    conductor.setPeriod(3.0f);
}

void loop() {
    static uint32_t last = 0;
    const uint32_t now = micros();
    if (now - last < 40000) return;
    last = now;
    if (conductor.update(now)) {
        Serial.println(conductor.get_heightMatrix()(0, 0), 4);
    }
}
```

The example shows the defaults. Amplitude is the maximum normalized height
from 0 to 1. Period is the full cycle in seconds, rounded to whole microseconds
and stored in a positive 32-bit unsigned interval. Invalid settings return
`false` and leave the previous value unchanged.

| Pattern | Movement |
|---|---|
| `FLAT` | Hold all cells at the selected amplitude. |
| `SEQUENTIAL` | Raise one cell at a time in row order. A 16-second period gives each cell one second. |
| `WAVE` | Travel from left to right, one column after another. |
| `DIAGONAL_WAVE` | Travel from top left to bottom right. Use 2.6 seconds for the web page timing. |
| `RIPPLE` | Spread from the center toward the corners. Use 2.1 seconds for the web page timing. |
| `BREATHING` | Raise and lower all cells together. |

Selecting a pattern or calling `reset()` restarts the cycle on the next sample.
The inherited `update(MotionData)` also works without a valid orientation.
As in the tilt engine, duplicate or old timestamps are rejected and gaps over
250 ms pause the cycle for that update.

## 1. One sample through the pipeline

```mermaid
flowchart TD
    A["MotionData · Home pose and sample time"] --> B{"New timestamp?"}
    B -- No --> X["Ignore sample"]
    B -- Yes --> C["Check Home and gaps · compute dt"]
    C --> D["TiltGravityConductor · validate pose and filter tilt"]
    D -- Invalid --> Y["Skip publication"]
    D -- Valid --> E["Compute downhill force"]
    E --> F["Advance cursor · drag and wall contact"]
    F --> G["Sample Gaussian valley at 16 motor centers"]
    G --> H{"All 16 values finite?"}
    H -- No --> Y
    H -- Yes --> I["Clamp to 0–1 and publish the full matrix"]
```

The **cursor** is a point in a virtual square four cells wide and four cells deep. It starts at (2, 2) with zero velocity. The **surface** gives the desired height at any point. The **matrix** samples that surface only where motors exist. The engine never needs a dense 3D mesh.

![Continuous valley, motor matrix and a cross-section through row 1](ValleySampling.svg)

*Worked example.* The orange point is the cursor at (2.8, 2.5). The orange line crosses row 1. Its lowest point lies between motors. The closest motor, at (2.5, 2.5), receives **H(1, 2) = 0.068** after rounding. At startup the four central motors instead share the minimum of about 0.323.

## 2. Mathematics and algorithm

### Project the wand into Home coordinates

Use the normalized Home-from-wand quaternion **q** in W, X, Y, Z order. Rotate the wand’s local +Z axis into Home coordinates to obtain the unit normal **n**. Its XY projection gives the downhill direction for this simulator.

```text
n = (2(xz + wy), 2(yz − wx), 1 − 2(x² + y²))
r = length(n.x, n.y)
tilt = min(limit, atan2(r, n.z) in degrees) × (n.x, n.y) / r
```

If r ≤ 10⁻¹⁰, use zero tilt. Positive pitch drives the cursor right (+X). Positive roll drives it toward lower Y, which increases the matrix row index. Pure yaw with a level wand produces no drive.

### Smooth the direction and apply gravity

Filter the two tilt components together. This avoids angle jumps as direction crosses ±180°. For elapsed time Δt in seconds and smoothing time τ in seconds, use the following update.

```text
weight = 1 − exp(−Δt / τ)
filteredTilt += weight × (tilt − filteredTilt)
```

Use the current tilt directly on the first sample, when Δt is zero, or when smoothing is disabled. Let θ be the length of the filtered vector. Inside the deadband B, force is zero. Above B, stretch the remaining range up to the limit L so maximum tilt still gives maximum drive.

```text
effectiveAngle = (min(θ, L) − B) × L / (L − B)
force = mass × gravity × sin(effectiveAngle in radians) × filteredTilt / θ
```

For example, 40° of pitch saturates at 35°. With the default settings and the filter settled, the initial acceleration from rest is approximately 11.47 cells/s² along +X.

### Advance the cursor

The engine solves **m dv/dt = F − b v** and **dp/dt = v**. Here p is position, v is velocity and b is viscosity. It holds force constant over a sample and uses equal substeps of at most 10 ms to resolve contact with the walls.

For each substep of length h, compute both updates using the velocity at the start of the substep.

```text
k = b / m                       a = F / m − k v
A = (1 − exp(−k h)) / k         B = (h − A) / k
p_next = p + h v + B a          v_next = v + A a
```

For negligible drag use A = h and B = h²/2. Clamp each coordinate to [0, 4] and remove only velocity pointing out of the stage. A cursor hitting the right wall can keep sliding along Y.

### Sample the surface

For zero-based row i and column j, motor centers occupy half-cell offsets. The first row is at high Y. A height of 0 means lowest and 1 means highest.

```text
X = j + 0.5                     Y = 3.5 − i
d² = (X − p.x)² + (Y − p.y)²
H(i, j) = 1 − depth × exp(−d² / (2 × radius²))
```

Increasing the radius spreads the depression across more motors. Reducing depth raises its floor. The motor driver must map logical (row, column) coordinates to physical channels.

## 3. Software design

The engine uses the **Template Method** pattern. Its public `update()` fixes the order of operations. A child supplies selected calculations through protected virtual methods. The solid inheritance arrow points to the parent.

```mermaid
classDiagram
    class MotionData {
        +uint32_t timestamp_us
        +Quaternionf orientationHome
        +bool orientationValid
        +uint32_t homeId
        +bool gapBefore
    }
    class ConductorEngine {
        #Cursor cursor_
        #PhysicsParams physics_
        #SurfaceParams surface_
        -HeightMatrix heightMatrix_
        +update(motion) bool
        +reset()
        +get_heightMatrix()
        #calculateDynamics(motion, dt) bool
        #integrateCursor(force, dt)
        #generateHeightMatrix()
        #discretizeSurface()
        #evaluateSurface(x, y) float
        #onReset()
    }
    class TiltGravityConductor {
        -Config config_
        -Vector2 filteredTilt_deg_
        +setConfig(config) bool
        #calculateDynamics(motion, dt) bool
        -updateTilt(pose, dt)
        -calculateGravityForce() Vector2
        #onReset()
    }
    MotionData <.. ConductorEngine : reads
    ConductorEngine <|-- TiltGravityConductor
```

| Component | State and responsibility |
| --- | --- |
| [MotionData](../conductor/MotionData.h) | One decoded observation. The sender supplies capture time in microseconds. The receiver reports a changed Home generation or missing samples. |
| [ConductorEngine](../conductor/ConductorEngine.h) · [implementation](../conductor/ConductorEngine.cpp) | Owns cursor position and velocity, timing history, Home generation, pending matrix and last published matrix. Supplies integration, wall contact, surface sampling and publication. |
| [TiltGravityConductor](../conductor/TiltGravityConductor.h) · [implementation](../conductor/TiltGravityConductor.cpp) | Owns filtered tilt and its initialization flag. Overrides dynamics and reset. Inherits the Gaussian valley and sampling grid. |

**State persists between samples.** Force and acceleration are temporary calculations. Parameters control the behavior and survive a reset.

| Setting | Default | Effect |
| --- | --- | --- |
| `setPhysics()` | mass 1, viscosity 5 | Controls how velocity responds to drag. With no drive the default decay time is 0.2 s. |
| `setSurface()` | depth 1, radius 0.8 cells | Sets the valley floor and width. |
| `setConfig()` | gravity 20 cells/s², band 3°, limit 35°, smoothing 60 ms | Tunes the tilt response and clears filter history while preserving the cursor. |

### Adding a new conductor

| Desired change | Override | What the engine still handles |
| --- | --- | --- |
| Move the cursor differently | `calculateDynamics(motion, dt)` | Timing, default surface, sampling and publication. Return false if the input cannot drive the effect. |
| Replace the valley with a hill | `evaluateSurface(x, y) const` | Calls the surface function at all 16 centers. Derive from `TiltGravityConductor` to keep tilt motion. |
| Write a pattern directly | `generateHeightMatrix()` | Checks and clamps the completed frame. Write all 16 entries of `nextHeightMatrix_`. |
| Clear additional history | `onReset()` | Resets the common cursor, timing and output state first on an engine reset. |

## 4. Integration and recovery

Keep one instance alive across samples. In the stage loop, feed samples in capture order. If the [v2 estimator](../estimator/Estimator.h) supplies the pose locally, pair `get_orientationHome()` with `hasHome()` from the same update. An identity quaternion alone cannot establish validity.

```cpp
#include "TiltGravityConductor.h"

TiltGravityConductor conductor;

// Call from the stage task for each decoded sample.
bool makeTargets(const MotionData& sample, Eigen::Matrix4f& targets) {
    if (!conductor.update(sample)) {
        return false;
    }
    targets = conductor.get_heightMatrix();
    return true;
}
```

| Event | Engine behavior |
| --- | --- |
| First valid sample | Seed the filter and publish centered heights with Δt = 0. |
| Duplicate or late timestamp | Ignore it before checking Home. Unsigned subtraction handles ordinary timer wrap. |
| `gapBefore` or elapsed time over 250 ms | Keep position and velocity. Refresh tilt with Δt = 0 to avoid applying force over missing time. |
| Invalid, nonfinite or near-zero quaternion | Clear tilt history and skip publication. The next valid sample uses Δt = 0. |
| Changed `homeId` on an accepted timestamp | Reset the cursor and invalidate the old output before processing the new pose. Call `reset()` explicitly on sender restart. |
| Incomplete or nonfinite matrix | Reject the whole frame. Previously published heights remain available unless reset. Child dynamics already executed and are not rolled back. |

Use the return value of `update()` to detect a new frame. `hasValidOutput()` only reports whether a frame is cached. During radio silence the engine receives no updates. The receiver must detect stale input and the motor controller must define its timeout response.

## 5. Verification and reference

- **Desktop tests passed** with zero failures. [ConductorTests.cpp](../../ConductorTests/ConductorTests.cpp) checks the analytical pitch response, all 16 sampled heights, smoothing, wall sliding, timing recovery, rendering overrides and output validation.
- **ESP32-S3 test sketch compiled.** Run `./ConductorTests/Build.ps1` from the project root to repeat the [build](../../ConductorTests/Build.ps1). The sketch reports failures over serial at 115200 baud.
- **Remaining checks.** Compare C++ and [MATLAB Valley](../../Matlab/Wand%20Conductor%20Simulator/+wand/+conductor/valley.m) using `tiltDrive = true`, then confirm wireless timing, physical channel order and calibrated travel on the stage.
