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

Software Components: 
- Contains .h and .c files to be really used in the arduino software; in IMU part. 
- Prototype folders copy from this to include in the main sketch.
- (ชิ้นส่วนโค้ดโมดูล ที่จะใช้จริงๆ ก็อปปี้จากโฟลเดอร์นี้ไปใช้ใน Proto ต่างๆ)


Estimate_LinVelo_Proto 
- Bring Estimator implementation following matlab repo (16-12-2026) to test with matlab
- To use with /Matlab/Wand IMU Dashboard/

Tilt_Gravity_Conductor_Proto (18-12-2026)
- ใช้ ConductorEngine class คำนวณท่ากำกับจากในบอร์ด ส่ง Serial ขึ้นเรนเดอร์ใน matlab script
- To use with Run_Tilt_Gravity_Consuctor_Proto

Conductor2Stage_Proto (18-12-2026)
- ลองเชื่อมคลาส Conductor ให้ส่งเจนแพทเทิร์นจำลองไป Theater Stage ของกริช ลองรันใน Lolin


Theater Stage Components : จากกริช
- --> v1: แตกเป็นโมดูล .c .h
- --> v2: แตกเป็น .h .cpp class wrapper (OOP)
- --> v2-1: Refactor รวบ StatusLED และ ServoQueue ใส่แต่ละ .h แก้ชื่อ ตัดเว็บออก
- --> v3: Remove web site hosting. ใช้ Serial กับ Python แทน


Theater_Stage_Proto (25-12-2026) 🎄
- Bring Theater Stage Components v2-1, with Conductor (TiltGravity) to integrate; 
- Sim serial for Wand data input, and Servo output.;; 
- Desktop App at Theater_Stage_Proto_DesktopApp/; Sim mouse as wand orientation
