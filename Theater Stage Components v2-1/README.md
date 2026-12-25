# Theater Stage Components v2-1

Open Magical_Theater_Stage/Magical_Theater_Stage.ino for WEMOS LOLIN32 Lite with Arduino-ESP32 3.x and the Adafruit PWM Servo Driver Library.

The servo task runs on core 1 every 20 ms. The LED task runs on core 0. With no input task, the stage holds position and the LED blinks slowly after 500 ms without a frame, assuming normal PCA9685 startup.

## Connecting Part 2

Start one producer task after servoQueue.begin() succeeds. Send a complete 4 × 4 grid in row-major order with servoQueue.sendServoFrame(pct). Each of the 16 uint8_t values is a height from 0 to 100 percent. A newer frame replaces any pending frame.

Use servoQueue.sendServoCmd(CMD_HOME) for a home command. The queue holds four commands. If it remains full for 10 ms, the new command is dropped without notifying the sender.
