# Wand Conductor V2

Run [Run_WandConductor.m](Run_WandConductor.m) from this directory in MATLAB. Keep the sibling `Wand IMU Dashboard` directory for its tagged JSON decoder and demo generator.

![MATLAB V2 dashboard](preview.png)

## Try the cursor

1. Start in **Mouse** and **Cursor**. Hold the mouse button inside the square and drag away from the centre. Release to remove force. The purple cursor coasts under viscous drag. The blue arrow is the applied force, green is cursor velocity and orange is drag.
2. Select **Motion** to derive mock velocity and acceleration from pointer movement using smoothed finite differences at 10 cells per metre. The default **Mouse force** instead maps each axis to ±3 m/s² or ±0.8 m/s. These joystick channels are independent.
3. Choose **Demo** for automatically generated packets. The simulator replaces the valid Home channels with derivatives of a figure eight. The XY dropdown switches between the cursor and raw acceleration or velocity views.
4. Select **Blocks**, **Smooth surface** or **Blocks + curve**. The mesh and matrix sample the same Gaussian. Row 1 has Y = 3.5, column 1 has X = 0.5. The minimum may fall between motor centres.
5. Adjust the two vector plots separately. Use + or − or scroll over a panel to switch to fixed zoom. The 1:1 button restores automatic scaling. Zoom affects only the display.

## Tilt Gravity

Choose **Tilt Gravity** in the Valley dropdown and select **Cursor** in XY. The blue arrow shows the downhill force. The readout shows the filtered, limited tilt angle and the XY force. Level the wand to coast under drag, or tilt against the motion to brake. There is no centre spring.

- **Mouse** — Hold and drag from the centre toward the desired downhill direction. Two cells represent 45° of tilt. Release to level the plane. The mouse input dropdown is hidden in this mode.
- **Demo** — Wait for the simulated Home capture. The dashboard's changing roll and yaw steer the cursor.
- **Serial** — Hold the wand in a comfortable neutral pose and press **Set Home**. Tilt uses only `q_home_from_wand_wxyz`. Confirm Rest is unnecessary. Missing or invalid orientation holds the cursor and clears tilt smoothing.

The wand's local +Z axis is the plane normal. Its Home XY projection points downhill. Positive pitch pushes toward +X, positive roll toward −Y, and yaw rotates the downhill direction. Pure yaw at neutral produces no force.

The default maximum tilt is 35°. The simulator limits the angle, smooths its XY components with a 60 ms time constant, then maps 3° through 35° linearly onto 0° through 35°. Below 3° the force is zero. Gravity defaults to 20 cells/s². Force magnitude is mass × gravity × sin(effective angle). Set smoothing to zero for immediate response.

## ESP32

Close Arduino Serial Monitor and any dashboard using the port. Select **Serial** to open COM9 at 115200 baud by default. Disconnect to change ports. The expected firmware is `Estimate_LinVelo_Proto`.

- **Set Home** sends ASCII `h`. Once the wand has settled, set Home to enable gravity-compensated acceleration. Acceleration control works without a velocity estimate.
- **Confirm Rest** sends `v`. Hold still and confirm rest to initialize or correct velocity. This preserves the virtual cursor.
- **Calibrate** sends `c` and runs the firmware's calibration and flash save. Place the IMU level and still, then follow the status prompt for figure eights through all axes. The firmware pauses telemetry. After successful restart wait three seconds, set Home and confirm rest again. If the device reports a fault, restart it and reconnect.
- **Reset Position** recentres the cursor and clears its velocity locally. **Pause View** freezes drawing only. No motor commands are transmitted.

## Model and code

The selected Home XY measurement passes through a radial deadband. A separate gain for each signal converts it to force. The cursor follows `mass * dv/dt = force - viscosity * v` in stage cells and seconds. There is no centre spring or integration of wand position. For positive viscosity the coast time constant is mass / viscosity. At zero viscosity the cursor coasts until it hits a boundary. Residual bias above the deadband can cause drift.

- `+wand/defaultConfig.m` contains initial settings. `+wand/simulator.m` owns serial, callbacks, timer and the latest 4-by-4 matrix in `simulatorFigure.UserData`.
- `+wand/+input` handles timing, mock motion and text prompts. Missing packets and gaps over 250 ms skip integration.
- `+wand/+conductor/valley.m` selects `inputForce` or `tiltGravityForce`, then calls `cursorDynamics` and `valleyHeight`. The state stores XY position, velocity and the active tilt filter.
- `+wand/+view` contains the UI and drawing code. Displayed heights are normalized commands in [0,1].

Run `addpath tests; testSimulator` from this directory to check dynamics, height sampling, packet handling, simulated calibration messages and the live MATLAB figure. Physical serial hardware is not used by these tests.
