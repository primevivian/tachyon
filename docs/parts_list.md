# TACHYON Dragster: parts list

Current hardware (firmware v3). The pins for each part are in [pinout.pdf](pinout.pdf) ([pinout.tex](pinout.tex)).

## Main parts

| Qty | Part | Role | Notes |
|---|---|---|---|
| 1 | **ATmega328P** (TQFP, ATmega328P-A), 16 MHz crystal | Microcontroller | 32 KB flash, 2 KB SRAM, 1 KB EEPROM. Must be the TQFP package: line sensor channels IR1 and IR5 use A6/A7, which the DIP package does not have. May be swapped for a bigger chip if 2 KB of RAM turns out to be too little (the motor test already uses about 1 KB). |
| 2 | **BTS7960 (IBT-2)** H-bridge motor driver module | One per motor | 5.5–27 V, 43 A peak per bridge. Forward only: RPWM = speed, LPWM held LOW, R_EN + L_EN tied together. Current sense on R_IS through 1 kΩ to GND. Maximum PWM frequency 25 kHz. |
| 2 | **JGA25-371** geared DC motor, 12 V, 500 rpm, with Hall encoder | Drive | 500 rpm at the output shaft, no load, at 12 V. The encoder has 2 channels (A/B) and 11 pulses per motor turn on channel A. The gearbox is about 1:10; `test_motors` measures the exact ratio. |
| 2 | Wheel, 65 mm with tyre (50 mm rim) | Drive | Circumference with tyre: 204 mm. At 500 rpm that is about 1.7 m/s with no load. |
| 1 | **Waveshare 12223** 5-channel IR line tracker | Line following | Analog outputs IR1–IR5. All 5 are wired and tested; the race firmware will probably use only the centre 3 (IR2–IR4). |
| 1 | **TEMT6000** ambient light sensor | Start-light trigger | Analog on A1. |
| 1 | **3S LiPo, 11.1 V, 5600 mAh** | Power | 12.6 V full, about 9.9 V empty (3.3 V per cell). Feeds the BTS7960 boards directly (through the fuse). |

## Supporting parts (on the board / wiring)

| Qty | Part | Role |
|---|---|---|
| 1 | CP2104 USB-serial | Serial monitor and run-data dump (D0/D1) |
| 1 | Push button | Start / stop (D4 to GND) |
| 1 | LED + resistor | 1 Hz heartbeat (D7) |
| 1 | 6-pin ICSP header | Programming (ArduinoISP or USBtinyISP) |
| 1 | Fuse in the battery + lead | Protects the wiring if a driver or motor shorts |
| 6 | 10 kΩ resistor | Pull-downs on RPWM, LPWM and EN of both drivers |
| 2 | 1 kΩ resistor | R_IS to GND (current sense), if the IBT-2 board does not have one |
| 1 | 1 kΩ resistor | Series resistor on M2 encoder B (D13, shared with ICSP SCK) |

## Dropped parts

| Part | Why it was dropped |
|---|---|
| MPU6050 gyro / accelerometer | Made obsolete by the line follower array: curves are found from the line's position across the sensor and the sensor distance, so no turn rate is needed. Its I²C pins (A4/A5) now carry the motor current sense. `test_mpu6050.c` and `i2c_explained.txt` are kept for reference only. |
| SD card | Removed in firmware v3: its SPI pins are now used by the motor drivers. Run data is logged to RAM during the run, written to the unused flash afterwards, and dumped over serial. |
| Battery voltage sensing | Not fitted on purpose: not worth spending a pin on. |

## Notes

- **Motor voltage:** a full 3S pack (12.6 V) is slightly above the motors' 12 V rating. This is fine for short drag runs, but don't leave them stalled.
- **No outside libraries:** the firmware is plain C on avr-libc. It uses no Arduino core and no third-party libraries.
- **Tests for these parts** are in `firmware/tests/`:
  - `test_motors.c`: motors, encoders and drivers.
  - `test_line_sensor.c`: line tracker.
  - `test_temt6000.c`: light sensor.
  - `test_mpu6050.c`: IMU, dropped (see above).
  - `test_sdcard.c`: SD card, removed in v3.
