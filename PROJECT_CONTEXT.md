# Magical Wand Theater project context

Working handoff from the Lucky.Jipatha chats, checked against the local workspace on 2026-12-10.

## What we’re building

A handheld magic wand and conductor’s baton controls an AnimaStage-inspired miniature theater. The stage raises and lowers a grid of guided pins under handmade characters and scenery. The original scope includes aiming at stage cells, moving a hill or peak, using swing strength to drive ripples or waves, and eventually triggering preset effects with recognized gestures.

The user’s equipment sketch calls for an ESP32-C3 Super Mini wand with an IMU, a battery and TP4056 charger, a mode knob, an OK button, and an RGB tip. The stage sketch has an ESP32, PCA9685, and 16 SG90 servos with linkages. The stage power draft calls for a dedicated servo supply and common ground with the controller. The knob type and Mode 2 tip color are open. [Draft Embedded System Scope](https://chatgpt.com/c/6ae1d867-ccd8-83ec-95e5-d80896c62c44) · [Recall Magical Theater Project](https://chatgpt.com/c/6af586ae-6f38-83ec-858b-f4223198de65)

| State in the user’s draft | Behavior |
| --- | --- |
| Idle / Calibrate | Enter at power-on or wake. Set the knob to M1 and press OK to enter Mode 1. |
| Mode 1 | Handle events while staying in Mode 1. Set the knob to M2 and press OK to enter Mode 2 Playing. |
| Mode 2 Playing / Select | Press OK with the knob at M2 to enter Select. Short presses cycle through stage blocks. Long-press OK to return to Playing. |
| Sleep | Enter after a timeout and signal the stage. OK or an IMU trigger wakes the wand into Idle / Calibrate. |

The state and equipment details above come from the prior chat’s transcription of the two user sketches. The sketch images are referenced in the source chat. [Recall Magical Theater Project](https://chatgpt.com/c/6af586ae-6f38-83ec-858b-f4223198de65)

## Proposed wand and stage architecture

- Keep the battery-powered wand focused on sampling, timestamping, and sending IMU data over ESP-NOW. Preserve accelerometer and gyro samples for future replay and gesture recognition. For an initial trial, the prior discussion proposed 100 Hz sampling with two samples per 50 Hz packet, a sequence number, wand sample timing, and mode or button flags.
- Do fusion, gesture recognition if added, and pin-height generation on the stage. The ESP32-S3 N16R8 was proposed for its memory headroom. The LOLIN32 Lite was considered for early receiver tests. This board discussion is separate from the ESP32-S3 N16R4 and MPU9250 bench setup in use for IMU experiments.
- Use recentered orientation for air-mouse-style pointing and angular speed for swing strength. Short linear-velocity estimates start from rest and use gravity-compensated acceleration rotated into the reset frame. Sustained physical position tracking would require an external reference. A second IMU and a stage-side ROS 2 bridge were discussed as optional experiments.
- The earlier hardware review proposed an interrupt-equipped LSM6DSOX for a low-power wand with wake-on-motion. BNO055 and BNO085 were considered for onboard fusion, and MPU6050, MPU9250, and ICM-20948 were reviewed for software fusion. The latest implementation work uses the MPU9250 already on the bench. The production sensor choice remains open. [Recall Magical Theater Project](https://chatgpt.com/c/6af586ae-6f38-83ec-858b-f4223198de65) · [Compare IMU Specs](https://chatgpt.com/c/6afa764f-e2e8-83ec-814a-0ca37dac2529)

[Recall Wand Theater Project](https://chatgpt.com/c/6afb3767-ac74-83ec-b748-e7af0bbefb4c) · [Explain Air Mouse Sensors](https://chatgpt.com/c/6af9922c-1008-83ec-b971-a13e434f3db8) · [Assess Dual IMU Wand Setup](https://chatgpt.com/c/6afa5fbc-cfd8-83ec-8edd-cb57ed35331d) · [ROS Pros Cons](https://chatgpt.com/c/6b005117-10fc-83ec-9924-24c281f1ea13)

## Latest implementation and bench status

- [MPU9250-fixed](MPU9250-fixed/README.md) contains the Arduino library fork from `hideakitai/MPU9250` v0.4.8. The patch corrects the X/Y gravity subtraction for tilted sensors and guards the Madgwick zero-gradient case. The existing `MPU9250.h` and `getLinearAccX/Y/Z()` API is preserved. Read compensated values after `update()` and `hasValidLinearAcceleration()` succeed. Values are in g in the moving sensor axes. The validity flag indicates compensation was computed for the sample. Filter settling and calibration still affect accuracy. [Library Reconstruction Plan](https://chatgpt.com/c/6b1979de-b364-83ec-bbba-755fc3ff6f0b)
- [Play_MPU9250-S3](Play%20and%20Try%20IMU/Play_MPU9250-S3/Play_MPU9250-S3.ino) reproduces the earlier bench workaround of reinitializing and explicitly reapplying measured accelerometer and gyro biases. [IMU_save_calibrate](Play%20and%20Try%20IMU/IMU_save_calibrate/IMU_save_calibrate.ino) experiments with storing calibration in ESP32 Preferences. In the local version, `setup()` calls `calibrateIMU()` before `loadCalibration()`. Since calibration also saves values, this can overwrite the stored data before the sketch reads it. Check the boot order before using that sketch to verify calibration persistence. [Use MPU9250 With ESP32 S3](https://chatgpt.com/c/6b13ab77-dbf0-83ec-9643-22b745852f56)
- The prior chat reported passing host regression tests for level, tilted, inverted, and simulated moving samples, and ESP32-S3 builds of `simple` and `gravity_check_esp32`. The local workspace contains the [regression test](MPU9250-fixed/tests/gravity_compensation.cpp) and the [bench sketch](MPU9250-fixed/examples/gravity_check_esp32/gravity_check_esp32.ino). The prior tests and builds were not rerun during the handoff. Physical readings from the patched setup remain unverified. [Library Reconstruction Plan](https://chatgpt.com/c/6b1979de-b364-83ec-bbba-755fc3ff6f0b)

## Resume here

Run `gravity_check_esp32` with the patched library on the bench setup. The sketch uses SDA GPIO 8, SCL GPIO 9, I²C address `0x68`, and serial at 115200 baud. Hold the sensor still at level, pitched, rolled, and inverted poses. Capture the CSV after settling and check that `lin_x_g`, `lin_y_g`, and `lin_z_g` stay near zero in each pose. Use those readings to assess the fix before relying on linear acceleration for stage motion mapping. [Local bench instructions](MPU9250-fixed/README.md)
