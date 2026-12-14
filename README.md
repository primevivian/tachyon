# TACHYON Dragster
A microcontroller-driven dragster robot.
Named after Agnes Tachyon, the undefeated racehorse

In development.

## Parts

| Part | Role |
|---|---|
| ATmega328P (TQFP), 16 MHz | Microcontroller (may change if more RAM is needed) |
| 2× BTS7960 (IBT-2) | Motor drivers, one per motor |
| 2× JGA25-371, 12 V, 500 rpm, Hall encoder | Drive motors, 65 mm wheels (50 mm rim) |
| Waveshare 12223 5-channel line tracker | Line following |
| TEMT6000 | Start-light trigger |
| 3S LiPo, 11.1 V, 5600 mAh | Power |

The full list with notes and supporting parts is in [docs/parts_list.md](docs/parts_list.md). The pin map is in [docs/pinout.pdf](docs/pinout.pdf). [docs/design_notes.md](docs/design_notes.md) covers the timer and pin allocation, run logging in flash, and the test reviews.

The firmware is plain C on avr-libc. It uses no Arduino core and no third-party libraries.
