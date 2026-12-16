# Wand Conductor Simulator

Run [Run_WandConductor.m](Run_WandConductor.m) from this directory in MATLAB. Keep the sibling `Wand IMU Dashboard` directory in place for its packet decoder and demo generator. The launcher adds that folder to the MATLAB path.

![Wide MATLAB simulator](preview.png)

## Using the simulator

- **Mouse** starts immediately. Move inside the XY square to set a target. Leaving the square holds the last target. One cell represents 10 cm at the default scale. The vector plots show smoothed finite differences of planar motion, with zero Z.
- **Demo** passes the dashboard's synthetic packets through the real decoder. After startup the simulator substitutes the acceleration and velocity of a figure eight so displacement stays within the stage at the default scale.
- **Serial** attempts to open the configured port at 115200 baud. Close the previous dashboard and Arduino Serial Monitor first. To change the port, disconnect, edit the field and click Connect. Use the tagged v1 stream from `Estimate_LinVelo_Proto`. After orientation settles, select **Set Home**, then hold still and select **Confirm Rest**. These send the firmware commands `h` and `v`. No motor commands are transmitted.

Select XY position or XY velocity in Demo or Serial. This changes the display independently of the drive method. Blue marks the input and purple tracks the valley. Position uses Home X and Y with no axis swapping. The 3D arrows use all three Home components.

**Position driven** attracts a damped mass toward the mouse or integrated position. **Velocity driven** pushes it with XY velocity while a spring pulls it back to the centre. Damping ratio 1 is critical damping. Radius is in grid cells. Depth 0 makes all heights 1.

**Confirm Rest** preserves displacement. **Reset Position** clears displacement and centres the mass locally. Use this when velocity drift accumulates. A Home change or device restart also recentres. Gaps and intervals over 250 ms skip integration. After one second without data the status indicates a held frame. **Pause View** freezes the plots while simulation continues.

## MATLAB interface

`simulatorFigure.UserData` holds the latest normalized 4-by-4 command matrix. Row 1 has Y = 3.5 and column 1 has X = 0.5. Both the 3D blocks and the matrix show commanded height. There is no mechanical actuator model.

- `+wand/simulator.m` owns the timer, serial port, callbacks and display cadence.
- `+wand/mouseMotion.m` and `+wand/packetMotion.m` supply time in seconds, position in metres, velocity in m/s and linear acceleration in m/s².
- `+wand/valley.m` implements `[H,state,info] = conductor(motion,state,params,dt)`. A replacement must accept empty state and zero dt, return finite heights in [0,1] and provide XY row vectors in `info.target`, `info.mass` and `info.drive`. The controls are specific to Valley V1.
- `+wand/buildView.m`, `+wand/surface.m` and `+wand/render.m` own the graphics.

Run the checks from this directory with `addpath tests; testSimulator`. They open a temporary figure and exercise Mouse and Demo without accessing a serial port.
