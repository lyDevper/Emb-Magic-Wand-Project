# Conductor V1 — wand tilt to 4×4 motor heights

The stage runs one [ConductorEngine](conductor/ConductorEngine.h) instance per effect. [TiltGravityConductor](conductor/TiltGravityConductor.h) drives a cursor downhill. The lowest point of a Gaussian valley follows the cursor. Leveling the wand lets the cursor coast under drag.

```mermaid
flowchart LR
    RX[Decoded wireless sample] --> U[ConductorEngine.update]
    U --> D[TiltGravityConductor.calculateDynamics]
    D --> G[generateHeightMatrix]
    G --> S[discretizeSurface]
    S --> E[evaluateSurface at 16 centers]
    E --> V[Validate and publish]
```

## Integration

Call from the stage loop in sample order. The receiver supplies [MotionData](conductor/MotionData.h) after decoding or upstream fusion. For a local v2 [Estimator](estimator/Estimator.h), use the following mapping after a successful estimator update.

```cpp
TiltGravityConductor conductor;  // Keep this instance across samples.

// In the loop, use the same Home generation until the next successful capture.
MotionData sample;
sample.timestamp_us = estimator.get_timestamp_us();
sample.orientationValid = estimator.hasHome();
sample.orientationHome = estimator.get_orientationHome();
sample.homeId = homeGeneration;
sample.gapBefore = missedSamples;
if (conductor.update(sample)) {
    const auto& targets = conductor.get_heightMatrix();
    // Copy targets to the motor task before the next update.
}
```

For wireless samples construct Eigen quaternions in WXYZ order from Home-from-wand data. The receiver handles sequence checks, silence and sender restarts. Set `gapBefore` on the first sample after packet loss or a stale link. Call `reset()` on a new timeline. Clock wrap is automatic. A changed `homeId` resets the cursor and filter. Duplicates and older timestamps are ignored.

The first pose, a gap, an interval over 250 ms or recovery from invalid input seeds tilt with zero elapsed time. Invalid orientation holds the last published frame. `hasValidOutput()` indicates a cached frame, not link freshness. Motor channel mapping, calibrated travel, slew limits and timeout policy remain downstream.

## Extension points

- Override `calculateDynamics(motion, dt_s)` to change motion. Return false before advancing if the sample is unusable. The base cursor stays still unless a child moves it.
- Override `evaluateSurface(x, y)` for a different continuous landscape. The engine samples it at motor centers.
- Override `generateHeightMatrix()` for direct patterns. Fill every element of `nextHeightMatrix_`. The engine rejects incomplete or nonfinite frames and clamps finite targets to [0,1]. Rejection preserves the published matrix but does not undo child dynamics.
- Override `onReset()` to clear additional effect history. Configuration survives reset.

## Tilt gravity model

The implementation follows [Valley](../Matlab/Wand%20Conductor%20Simulator/+wand/+conductor/valley.m) with `tiltDrive = true` explicitly enabled. It uses the simulator defaults of mass 1, viscosity 5, virtual gravity 20 cells/s², deadband 3°, limit 35°, smoothing 60 ms, depth 1 and radius 0.8 cells.

1. **Project orientation** as in `tiltGravityForce.m`. Normalize WXYZ. Compute the Home direction of wand +Z as `n = (2(xz+wy), 2(yz−wx), 1−2(x²+y²))`. For `r = norm(n.xy)` at most 1e−10 use zero tilt. Otherwise tilt is `min(35°, atan2(r,n.z)) × n.xy/r` in degrees.
2. **Filter and apply gravity.** Smooth the two tilt components with weight `−expm1(−dt/0.060)`. Seed directly on priming. For magnitude θ ≤ 3° use zero force. Otherwise scale the unit tilt direction by `mass × gravity × sin((min(θ,35)−3) × 35/32 degrees)`. Convert angles for C++ trig functions.
3. **Move the cursor** as in `cursorDynamics.m`. Solve `m dv/dt = F − b v` with the same analytical displacement and velocity weights, including zero drag. Split elapsed time into equal steps no longer than 10 ms. Clamp X and Y to [0,4] after each step and cancel only outward velocity perpendicular to a wall. No centering spring.
4. **Sample the valley** as in `valleyHeight.m`. For zero-based row and column use `X = col + 0.5`, `Y = 3.5 − row`. Compute squared distance d² from that center to the cursor. Set `h[row][col] = 1 − depth × exp(−d² / (2 × radius²))`. Bound to [0,1], where 0 is lowest and 1 highest. Positive X moves right and positive Y moves toward row 0.

Expected first matrix, rounded to four decimals. The cursor starts between the four inner motors, so none reaches zero.

```text
0.9703  0.8582  0.8582  0.9703
0.8582  0.3234  0.3234  0.8582
0.8582  0.3234  0.3234  0.8582
0.9703  0.8582  0.8582  0.9703
```

## Verification

Run `./ConductorTests/Build.ps1` from the project root to compile the ESP32-S3 sketch. [ConductorTests.cpp](../ConductorTests/ConductorTests.cpp) also runs as a C++17 desktop executable. Compile it with both conductor .cpp files and include the conductor directory and Eigen root.

The tests use analytical reference values and MATLAB conventions. End-to-end wireless replay, direct MATLAB trace comparison and live motor checks remain integration work.
