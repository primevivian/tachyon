# TACHYON Dragster: design notes

Decisions and findings from firmware v3 (2× BTS7960 drivers), 2026-12-14. The pin numbers refer to [pinout.pdf](pinout.pdf).

---

## 1. Timer and pin allocation

The ATmega328P has three timers. The pinout gives each one the job its hardware suits best.

| Resource | Used for | Reason |
|---|---|---|
| **Timer1** (16-bit), OC1A = D9, OC1B = D10 | PWM for both motors (RPWM) | It is the only 16-bit timer. In phase-correct mode with TOP = ICR1, any PWM frequency can be set without losing resolution: 400 steps at 20 kHz, 2000 steps at 4 kHz. Both motors share one timer, so their PWM periods are exactly in step. On Timer0 or Timer2 the PWM would be 8-bit, with only a few fixed frequencies. |
| **Timer2** (8-bit) | 1 ms system tick (CTC, 16 MHz / 64 / 250); the 1 Hz LED on D7 is toggled in the tick interrupt | An 8-bit timer cannot make 1 Hz in hardware: the lowest it reaches is about 30 Hz with the /1024 prescaler. Counting ticks in the interrupt is the cheapest correct way. The LED is toggled by writing PIND, a single instruction. |
| **INT0 / INT1** (D2 / D3) | Encoder channel A, M1 / M2 | These are the two dedicated, highest-priority external interrupts, so the fastest signals on the car get them. |
| D8 / D13 | Encoder channel B | Read inside the channel A interrupt to get the direction, so they need no interrupt of their own. |
| D5 / D6 | Driver enable (R_EN + L_EN) | Plain on/off outputs, so no PWM channel is spent on them. |
| A0–A3 | Line sensor IR2–IR4, TEMT6000 | The sensors that matter use ADC pins that every package has. |
| A6 / A7 | Line sensor IR1 / IR5 (outer) | These pins exist only on the TQFP package. The least important sensors were put here on purpose, so a DIP chip loses only the outer pair. |
| 16 MHz crystal | System clock | The fastest standard clock at 5 V, and it keeps the timer arithmetic simple. |

All 22 I/O pins are in use. The MPU6050 was dropped, and there is no battery voltage sensing (see [parts_list.md](parts_list.md)).

### Optimisations available without moving any pin

1. **Timer0 is unused.** It can run a fixed-rate control loop or pace the line sensor sampling in hardware.
2. **Mid-pulse current sampling.** In phase-correct PWM, the Timer1 overflow falls in the middle of every on-pulse. The ADC can be set to start a conversion on Timer1 overflow (ADTS = 110). Every current sample would then land mid-pulse and read the true motor current, rather than an average chopped by the PWM.
3. **x4 encoder decoding.** Both channel B pins are on port B (PCINT0, PCINT5). A pin-change interrupt there can count the B edges too, which doubles the resolution from 22 to 44 counts per motor turn.
4. **Exact serial baud rate.** 115200 baud is 2.1 % off at 16 MHz. 250000 or 1000000 baud divide exactly, and the CP2104 supports them.

---

## 2. Run logging in flash

Run data is kept in the flash memory the program does not use, and dumped over serial afterwards. The SD card was dropped in v3. The ATmega328P imposes three constraints.

1. **The write code must sit in the boot section.** The flash-write instruction (SPM) only works when it runs from the boot section at the top of flash. The fuses (hfuse 0xD9, BOOTSZ = 00) reserve 4 KB there, at byte address 0x7000. No bootloader is installed, so the section is free. A small write function is placed there with a linker section flag. The page erase and write routines come from avr-libc's `<avr/boot.h>`, part of the chip's standard library, so no outside library is used.
2. **Write after the run, not during it.** Flash is erased and written one 128-byte page at a time, about 4.5 ms per page. Interrupts must stay off during the write, because the interrupt vector table is in the flash being written. That would mean 4.5 ms with no encoder counting and no motor control. Data is therefore logged to RAM during the run and copied to flash once the car has stopped.
3. **Wear and power loss.** Each page is rated for about 10,000 erase/write cycles, which is enough if writes rotate across the free pages. The brown-out detector, set to 2.7 V in the fuses, holds the chip in reset when the supply drops, so a failing supply cannot write corrupted data.

The space available is 32 KB, minus the race firmware, minus the page holding the write routine.

---

## 3. Bug review of the motor test (`firmware/tests/test_motors.c`)

The test was reviewed by a separate bug-finding pass before it was run on hardware. The reviewer read the code, compiled it, and disassembled the output to check behaviour at the instruction level.

**Confirmed correct:**
- No outside libraries.
- Every pin matches the pin map.
- The Timer1 mode and frequency table.
- The quadrature direction logic.
- The ADC channel switching.
- Interrupt-safe access to shared data.
- Port writes that cannot clash with the LED interrupt: they compile to single `sbi`/`cbi` instructions.

### Bugs found and fixed

1. **The driver fault alarm could not trigger.**
   - **The fault signal:** on over-temperature or a short, the BTS7960 drives its current-sense pin (IS) to about 4.5 mA. Through the 1 kΩ resistor that is about 4.5 V.
   - **Threshold too close:** the threshold was about 4.4 V. With the 5 V rail slightly high, for example 5.2 V, the same 4.5 V gives a lower ADC count, which never crossed the threshold.
   - **Duty dependence:** the BTS7960 only shows the fault while the PWM pulse is on, and the counter lost ground on every "off" sample. Below about 33 % duty it could never trip.
   - **Fix:** the threshold is now about 2.9 V. A real 8 A load only reaches about 0.9 V, so this gives no false alarms. Fault samples are counted at any duty, and the count is cleared after 50 ms without a fault sample.
2. **A normal power-up was reported as a brown-out.** On power-up the chip often sets both its power-on flag (PORF) and its brown-out flag (BORF). The code checked BORF first, so every cold start printed "brown-out". That made the brown-out check after the dual launch meaningless.
   - **Fix:** PORF is checked first.
3. **Every motor start could give a short full-power pulse.**
   - **How it happened:** to stop a motor, the PWM pin was disconnected from the timer. While a pin is disconnected, the timer's internal output state is frozen; after stopping from 100 % it stays HIGH. On reconnect the pin went HIGH at once, for up to 2–4 ms, before the new duty took effect.
   - **Effect:** the deadband test would read a start duty that is too low, because the motor got a free push, and the gearbox took a jolt on every start.
   - **Fix:** the PWM pins stay connected to the timer at all times. A stop sets the duty to 0, which phase-correct PWM holds as a steady LOW, and switches the driver's enable pins off.
4. **False failure in the speed sweep.** The sweep starts at 10 % duty. When both 10 % and 20 % are below the deadband, both read 0 rpm, and "0 is not greater than 0" was counted as speed not rising with duty.
   - **Fix:** steps where the wheel has not started yet are not compared.
5. **A barely moving wheel passed the launch test.** If the wheel hardly turned, its measured top speed was about 0. Any reading then counts as reaching 63 % or 90 % of it, so the test reported a 5 ms launch and passed.
   - **Fix:** if the wheel never gets going, the rise times stay "not reached" and the check fails.

### Minor findings

- **Fixed:** current readings are coarse, about 41 mA per ADC step, so no-load currents are only a few steps. The code now marks readings under about 300 mA as rough. The launch peak current is now rounded instead of truncated.
- **Fixed:** a comment gave the wrong spacing between encoder edges at rated speed. It is about 545 µs, not 270 µs. Comment only.
- **Fixed:** the summary printed the encoder direction sign even when channel B had failed and the sign could not be verified. It is now marked "UNVERIFIED".
- **Accepted:**
  - For a few tens of milliseconds, while results are calculated or printed, the stop button and stall guard are not checked. The wheels are lifted and the gap is short.
  - The time correction is slightly inconsistent for the first three samples of the launch log. Cosmetic.
- **Deferred to the race firmware:**
  - **No watchdog:** nothing resets the chip if the code hangs with a motor on.
  - **Baud rate:** the 2.1 % error. See section 1, item 4.

---

## 4. Bug review of the line sensor test (`firmware/tests/test_line_sensor.c`)

The same review was run on this test. It found no fatal errors: the ADC setup, the arithmetic ranges, the timing, the motor driver safety pins and the pin map were all correct. It found four logic gaps, all fixed:

1. **A disconnected sensor wire could pass every check.**
   - **Why:** a floating ADC input has nothing to drive the ADC's sample capacitor, so it keeps the charge from the channel read before it. A disconnected channel therefore copies its neighbour's reading, and its neighbour's line response too.
   - **Fix:** before each read, the test now discharges the capacitor on the chip's internal 0 V input. A connected sensor still reads its real level; a floating input reads near 0 and fails. This also catches A6/A7 on a DIP chip.
2. **The channel-order check passed when nothing was compared.** For example, if the sensor was never moved. It now needs at least two channels compared. Equal peak times count as a failure, which is the floating-copy case.
3. **Dead channels took part in the line-polarity vote.** That could cause a false "channels disagree" failure. Only channels that clearly saw the line vote now.
4. **Each channel chose its own polarity.** A glare spot could flip a single channel. The majority polarity is now applied to every channel.
