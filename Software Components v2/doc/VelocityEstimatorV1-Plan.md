# Wand velocity V1 implementation and integration plan

## Outcome and acceptance

Estimate the IMU's instantaneous 3D velocity during short wand gestures on the ESP32-S3 with MPU9250_fixed. Report m/s in a fixed, gravity-aligned frame. V1 identifies the algorithm, while v2 identifies the component directory. This is a proposed migration, with no firmware changes or hardware results yet.

| Deliverable | Completion check |
| --- | --- |
| Single component source and working [prototype](../Wand_IMU_Proto_v2/Wand_IMU_Proto_v2.ino) | Clean ESP32-S3 build uses this directory. Calibration, restart, Home, manual stop and stale detection work. |
| Causal velocity path with three independent switches | All eight combinations pass deterministic tests. After invalidation no old velocity appears before a new rest confirmation. |
| Tagged telemetry and replay data | Existing MATLAB packets still decode. New plots identify frame, validity, drift before correction and applied stops. Replay reproduces live results from complete input logs. |
| Bench comparison and selected profile | Same recordings compared across configurations. Report timing, drift, lag, peak error and false stops, including failures. Keep manual stops available. |

Exclude position, wand-tip lever-arm compensation, new fusion, adaptive bias estimation, radio transport and gesture classification. Preserve existing sensor calibration. No accuracy target has been established for theater control. Agree on tolerable latency and velocity error from the first controlled trials before enabling automatic correction for performances.

## Design decisions

1. **Use LeveledHome for the PDF's Home.** [Estimator.cpp](estimator/Estimator.cpp) captures full-pose Home, which can tilt, and LeveledHome, with +X along the horizontal tip projection and +Z up. Keep both. If the horizontal projection is below the current 0.1 threshold, allow pose Home but keep V1 invalid and ask for a more horizontal recapture. Never silently switch frames.
2. **Keep mounting and reference math in Estimator.** [IMUDriver.h](IMUDriver.h) already returns one SensorData snapshot, with sensor-axis g and aircraft attitude. It has no Home state. Fulfill the PDF's input contract at the velocity boundary without adding another reference owner to the driver.
3. **Replace the velocity algorithm after recording the old behavior.** The current six-state covariance, bias, finite-noise stop correction and acceleration variance window do different work from V1. Save the original sources and baseline logs for rollback. Remove those internals from the active path, including bias-only diagnostic fields and their consumers. Avoid maintaining two production estimators.
4. **Start with explicit rest.** Use h then v while still, even for automatic trials. Start the bench with all stages off, then the HPF reference. Treat all-on as a candidate. Smooth translation can satisfy both quiet thresholds, and the HPF attenuates true sustained velocity.

```mermaid
flowchart LR
    D[IMUDriver snapshot] --> F[Estimator timing, attitude and frames]
    F --> A[Raw LeveledHome acceleration]
    A --> L[Optional low-pass] --> I[Euler accumulator] --> H[Optional high-pass]
    A --> Z[Quiet timer]
    D -->|Body gyro| Z
    Z -->|Stationary| C[Optional hard stop]
    H --> C
    C -->|Reset histories on stop| I
    C --> V[Estimate and frame views] --> T[Serial and MATLAB]
```

### Component contracts

| File | Responsibility and interface |
| --- | --- |
| [IMUDriver.cpp](IMUDriver.cpp) and header | Keep updateRead(), get_sensorData(), calibration and timestamp ownership. Read once per successful update. Use linearAccelerationValid as an AHRS gate alongside finite inputs and usable orientation. |
| [Estimator.h](estimator/Estimator.h) and implementation | Keep update(sample), latest(), expireIfStale(), setHome(), confirmStopped(), reset(). Add validated configuration for nominal rate, cutoffs, thresholds and enableLPF, enableHPF, enableZUPT. Replace automaticStops with enableZUPT at callers. Use a single private resetVelocityHistory routine for all reset paths. |
| New estimator/ButterworthFilter.h | Configure type, cutoff and sample rate once. Store scalar coefficients and previous XYZ input and output per instance. Expose update(vector) and reset(seed). Two instances, no shared state. |
| New estimator/ZUPT.h | update(rawAccel_mps2, gyro_degPerSec, elapsed_us), isStationary(), reset(). Own only quiet duration and decision. Estimator applies the constraint atomically across all histories. |
| Estimate | Retain poses, frame velocities and validity. Add raw and filtered LeveledHome acceleration (m/s²), integrated and pre-correction LeveledHome velocity (m/s), elapsed_us and zuptApplied. Reuse likelyStopped for stationary. Distinguish manual confirmation from automatic correction. |
| [SerialTransmitter](SerialTransmitter.h) and sketch | Keep framing and serialization generic. Assemble fields and choose reporting cadence in the sketch. |

### Per-sample behavior

1. Preserve unsigned microsecond subtraction across wrap. Reject duplicates and backward timestamps without advancing histories. On nonfinite required data, invalid attitude, a gap over 100 ms or a stale stream, invalidate velocity, clear histories and restart the existing 3 s attitude settling period. Retain references only if fusion continuity is known. Restart and recalibration clear both references. A successful Home change or configuration change clears velocity and detector state. Require a fresh v before integrating.
2. Reuse the existing normalized quaternion, 180° X sensor-to-aircraft conversion and mounting rotation. Compute world acceleration from specific force as `R_world_sensor * (9.80665 * acceleration_g) + [0,0,9.80665]` in down-positive World. Rotate this once into LeveledHome with the inverse captured rotation. Keep the driver's already compensated linearAcceleration_g for comparison only. Check signs at rest and during positive-axis motion.
3. On v with fresh settled attitude and valid LeveledHome, initialize or force zero on that sample. Seed LPF input and output from current raw acceleration, zero integrated velocity and both HPF histories. Start integration on the next interval. Process pending h before v, then serialize latest(). Keep the sketch's command expiry.
4. Run detection independently of filter switches. Both norms must stay strictly below 0.20 m/s² and 3°/s for at least 200,000 µs. Start timing at the first quiet sample, saturate the timer and clear it on motion or discontinuity. Continue reporting quiet status with correction off.
5. Apply optional LPF, then `vI += aFiltered * elapsed_us * 1e-6`, then optional HPF on vI. Never feed the HPF output into vI. Bypasses pass through unchanged. For enabled stages require finite positive Fs and 0 < fc < Fs/2. Start at 15 Hz LPF and 0.1 Hz HPF.
   - Use `K = tan(pi * fc / Fs)`, `D = 1 + K`, `a1 = (K - 1) / D`. LPF coefficients are (K/D, K/D), HPF (1/D, -1/D).
   - Evaluate `y = b0*x + b1*xPrev - a1*yPrev` independently per axis. Document units, signs, seeding and the causal phase delay beside the equations.
6. Save the prediction before correction. On every stationary sample with automatic correction enabled and initialized velocity, apply the same hard zero and filter reseed as v, preserving the quiet timer. Publish integrated velocity after reset and retain the prediction for evaluation. Rotate the single final LeveledHome velocity back to World and reuse publishFrameViews() for Wand and full Home. No parallel integration.

## Implementation order and checkpoints

### 1. Reconcile the build before changing math

- Compare the four files under [sketch src](../Wand_IMU_Proto_v2/src/) with this directory. Preserve both revisions outside the active build. Record current commands, calibration behavior and a motion log. Confirm the exact board settings and installed ArduinoEigen, ArduinoJson and local MPU9250_fixed versions.
- Package this directory as a local Arduino library with library.properties and a unique public include. Move its sources into its own src/ in the same change. Point the sketch at the library, remove the superseded sketch copies from compilation after backup, and check verbose build paths for conflicting libraries.
- Migrate SampleData and sample() to SensorData and get_sensorData(). Replace CalibrationStep, promptCalibration and the separate save with calibrateAndSave(Serial). Keep h, optional button, v, c and r. Clear pending commands on reset. Test the old estimator through the new driver first.
- With Arduino CLI installed, run from the project root `arduino-cli compile --clean --verbose --fqbn <confirmed-S3-FQBN> --library "Software Components v2" Wand_IMU_Proto_v2`. Use the same build after every phase. Check calibration persistence after a power cycle.

### 2. Establish timing and reference frames

- The [local fork](../MPU9250_fixed/MPU9250_fixed.h) defaults to SMPL_200HZ with 41 Hz gyro and 45 Hz accelerometer DLPF selections. Its enum has no 100 Hz preset. Start at nominal 200 Hz, verify actual fresh timestamps and effective settings, and use 100 Hz synthetic fixtures to check the PDF coefficients. Do not silently discard every other sample.
- Measure interval median, p95, maximum and missed periods with output off and on. If steady cadence is poor, fix blocking writes or acquisition first. Use fixed coefficients at the verified rate and actual elapsed time for integration. Reconfigure only between trials.
- Verify level, pitched, rolled and inverted holds, tilted Home capture and near-vertical rejection. Check rotation about the IMU center and known translation along each axis before enabling integration.

### 3. Implement and test V1 incrementally

- Add small deterministic C++ tests under tests/ outside library src/. Exercise filter and detector utilities independently, then feed synthetic SensorData through the real Estimator using an ESP32 test sketch or host fixtures with Eigen. Use separate functions for frame preparation, integration and stop handling. Document each public method and keep thresholds in Config.
- Implement raw Euler and manual initialization first. Then enable HPF, add independent detector and hard correction, finally add LPF. Remove obsolete covariance code once baseline logs and the replacement tests exist.
- Check zero input, 1 m/s² for 1 s producing 1 m/s with filters and correction off, LPF step convergence, HPF step decay, cross-axis isolation, threshold boundaries, interrupted quiet periods and restart after prolonged rest. Check every switch combination against a causal reference with float tolerances. Test wrap, duplicate, reordered, invalid, gap, stale, recapture and recalibration cases.

### 4. Integrate telemetry and replay

- The sketch currently prints human-readable samples every 800 ms. Add an exclusive tagged JSON mode via packData, packVector3, packQuaternion and sendPacket(sample.timestamp_us). Preserve the [MATLAB reader](../Matlab/Wand%20IMU%20Dashboard/readWandDashboardPackets.m) contract with v=1, type=imu, uint32 seq and t_us, home_id, existing sensor, pose, velocity_mode and stop_update fields. Preserve full Home meanings for linacc_home_mps2 and vel_home_mps. Encode unavailable measurements as null.
- Add optional XYZ arrays linacc_leveled_home_mps2, filtered_accel_leveled_home_mps2, vint_leveled_home_mps, vpred_leveled_home_mps and vel_leveled_home_mps plus dt_us, stationary, zupt_applied, velocity_valid and sample counter. Keep seq per emitted frame. Update reader, WandDashboardView.m and WandDashboardDemo.m together. Test old packets, missing fields, malformed frames and dropped sequences.
- Measure serialized sizes against the 2048-byte JSON limit and transport capacity. At 115200 baud on 8N1 UART, 200 Hz permits only about 57 bytes/sample. Decimate dashboard output, latch stop events between reports and count write failures. Never print every stationary sample. Verify actual USB or UART throughput.
- For full-rate replay use a separate buffered compact capture mode with sufficient measured throughput. Record timestamp, sample index, acceleration_g, angularRate_degPerSec, orientation WXYZ, validity, applied commands and session configuration including mount. Reject incomplete runs for accuracy comparisons. Replay identical inputs through the same C++ path and compare against a one-pass MATLAB reference.

### 5. Select a profile from evidence

| Trial | LPF | HPF | Auto ZUPT | Question |
| --- | --- | --- | --- | --- |
| Baseline | off | off | off | How much drift comes from the raw input? |
| A | off | on | off | How much sustained motion is lost? |
| B | off | off | on | How often does the detector stop genuine motion? |
| A plus ZUPT | off | on | on | What does correction add to A? |
| Full | on | on | on | Does smoothing improve repeatability enough to justify lag? |
| Full without HPF | on | off | on | Does slow motion survive better? |

Hold still for 30–60 s per pose, then repeat rail translations, slow coasting, swings, pauses and rapid reversals. Synchronize a visible event with a logged timestamp. Use calibrated distance and time for reference velocity only along observable axes. Report pre-reset endpoint residual, peak error, latency, false stops, drift and RMSE where independent truth exists. A forced zero cannot validate accuracy.

Sweep LPF off/10/15/20 Hz and HPF off/0.01/0.02/0.05/0.1 Hz on the same logs. Deliver build settings, test results, raw captures, plots, selected configuration and limitations. If slow motion is erased, leave automatic stops off or weaken/bypass HPF according to isolated trials. Keep the prior build available for rollback.

## Reference boundaries

- [Local design, pp. 1–6](../Ly_EmbMagic_Velocity_Estimator_V1_Design.pdf) supplies the proposed algorithm and trials. The frame owner, hardware rate and manual start above are integration decisions.
- [x-io Script.m](https://github.com/xioTechnologies/Oscillatory-Motion-Tracking-With-x-IMU/blob/master/Script.m) uses offline forward-backward filtering. Compare trends with that output and use a causal reference for numerical agreement.
- [0015 sampling app](https://github.com/0015/Python-IMU-Data-Sampling-App) describes BNO055 capture, offline processing, ZUPT and playback. Reuse the recording workflow concept. The Python script itself was not independently verified.
- [Acceleration and video sync](https://www.youtube.com/watch?v=MAR4yvxQpzc) suggests a timing comparison by title. The video content was unavailable for inspection.
