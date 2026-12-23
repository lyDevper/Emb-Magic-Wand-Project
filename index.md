## Index
This indexes and notes for this project folder, the details of what each folder/file inside is for.
Since there are gonna be many more files and folders.

- Play and Try IMU: Early sketches for reading the MPU9250, calibrating it, and saving and reloading calibration values from flash.

- MPU9250_fixed: Modified MPU9250 library from hidekiakitai; that fixes gravity compensation. To be used instead of the original lib. (installed in arduino lib path)
Includes tests and an ESP32 example.
- IMUDriver: ESP32 library for reading the MPU9250, managing calibration, and getting fresh IMU samples.

- Test_IMUDriver: Bench sketch for checking sensor readings and calibration status in the Serial Monitor.
- Test_IMUDriver_2: Adds a three-second window after reset to press BOOT and start calibration.

- Wand_IMU_Proto: First wand motion estimator. Setting the home orientation also starts the velocity estimate from zero.
- Wand_IMU_Proto_v2: Separates setting home (`h`) from confirming the wand is still (`v`) to initialize or correct velocity.

- Matlab: Scripts for testing serial input and plotting simulated or live wand data in a dashboard.

- MockVectorStream: Try Sends a simulated rotating 3D vector over serial at 50 Hz to test the plots without an IMU.

- Draft Code: Draft of the SerialTransmitter interface for packing scalars, 3D vectors, and quaternions into packets.

- IMU2Matlab_Proto: ESP32-S3 sketch that sends wand motion estimates over serial to the MATLAB dashboard at 20 Hz.

- Software Components: Contains .h and .c files to be really used in the arduino software. Prototype folders copy from this to include in the main sketch.


Theater Stage Components : จากกริช
- --> v1: แตกเป็นโมดูล .c .h
- --> v2: แตกเป็น class wrapper (OOP)
- --> v3: Remove web site hosting. ใช้ Serial กับ Python แทน