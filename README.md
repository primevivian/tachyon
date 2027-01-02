# TACHYON Dragster

A microcontroller-driven autonomous dragster robot built for LABSI (ISEP).  
Named after Agnes Tachyon, the undefeated racehorse.

## Current Progress

| Area | Status | Summary |
|---|---|---|
| **Mechanical / Chassis** | Done | 3D-printed chassis iterated to `v3.1.0` (`mechanical/stl/`) with dedicated sensor mount and assembled prototype. |
| **Hardware & Custom PCB** | Done | KiCad schematic and PCB (`hardware/tachyon-dragster/`) fabricated, assembled, and verified with `test_pcb.c`. Final power stage uses dual BTS7960 drivers (replacing L298N and intermediate FQP50N06 MOSFET switches); MPU6050 and MicroSD were dropped. |
| **Bench Calibration** | Done | Component test suite in `firmware/tests/` validated hardware and calibrated `LIGHT_DELTA = 112`, `LINE_BG = 973`, `LINE_DARK = 100`, `WHEEL_CPR = 338`, and 4 kHz phase-correct PWM. |
| **Race Firmware** | Done | Bare-metal C firmware (`firmware/src/main.c`) complete: adaptive EMA start-light detection, 200 ms launch ramp, 200 Hz PD line following (IR2–IR4), encoder distance cutoff (`9250 mm`), coast-phase drift correction, and internal flash logging with CSV serial dump. |
| **Report & Docs** | In progress | [index.html](index.html) covers Introduction, Architecture, Hardware, Software, LaTeX/TikZ flowchart, Future Improvements, and References. Pending: track run results table, demo video/hero photo, and final conclusions summary. |
| **Track Testing** | In progress | Full-strip runs, telemetry collection (`data/runs/`), and demonstration recording. |

## Recent Updates

- **Report & Flowchart (`2027-01-01`):** Completed the Software section, Future Improvements, and datasheets/references (including L7805 and FQP50N06) in [index.html](index.html); created the modular LaTeX/TikZ system flowchart ([docs/flowchart_main.tex](docs/flowchart_main.tex) / [docs/flowchart_main.pdf](docs/flowchart_main.pdf)).
- **Flash Telemetry Logging (`2026-12-31`):** Re-implemented run data logging in ATmega328P internal flash (`0x6000`, 12 pages, up to 109 samples at 100 ms) using a `.bootloader`-section SPM writer at `0x7000`, with boot-button CSV dump over UART (115200 8N1 via CP2102).
- **Line-Following & Parameter Calibration (`2026-12-29` – `2026-12-31`):** Finalized and documented the 3-channel integer PD controller and coast-phase outer-motor nudging routine ([docs/line_following.md](docs/line_following.md)), tuned from bench test logs in `data/tests/`.
- **PCB Fabrication & Bring-Up (`2026-12-25` – `2026-12-28`):** Finished KiCad PCB design, fixed initial board issues, and validated ICSP flashing, UART echo, button input, and 1 Hz heartbeat LED via `firmware/tests/test_pcb.c`.

## Parts

| Part | Role |
|---|---|
| ATmega328P (DIP-28), 16 MHz crystal | Microcontroller (all 28 pins used; TQFP-32 noted for future IR1/IR5 expansion) |
| 2× BTS7960 (IBT-2, 43 A) | H-bridge motor drivers, one per motor |
| 2× JGA25-371, 12 V, 500 rpm, Hall encoder | Drive motors with 65 mm wheels (50 mm rim) |
| Waveshare 12223 5-channel IR tracker | Line following (center 3 channels IR2–IR4 active) |
| TEMT6000 | Start-light trigger |
| L7805 | 5 V linear regulator for logic and sensors |
| CP2102 | USB-to-serial bridge for diagnostics and CSV flash dump |
| 3S LiPo, 11.1 V, 5200 mAh | Main battery power |

## Firmware Build & Flash

The firmware is plain C (GNU99) on `avr-libc` with no Arduino core and no third-party libraries. From `firmware/`:

```bash
make                       # build all test programs into firmware/build/
make check                 # verify ICSP wiring and ATmega328P signature
make fuses                 # set fuses once on a new chip (16 MHz, 2.7 V BOD)
make flash T=main          # build and flash race firmware (src/main.c)
make flash T=test_motors   # build and flash a test program (tests/test_*.c)
make monitor               # open serial monitor at 115200 baud
```

Hold the push button (`PD4`) while powering on to enter serial **data dump mode** and output the last recorded run from flash as CSV.

## Documentation

- [index.html](index.html) — LABSI project report (Portuguese).
- [docs/flowchart_main.pdf](docs/flowchart_main.pdf) ([docs/flowchart_main.tex](docs/flowchart_main.tex)) — Main firmware flowchart.
- [docs/line_following.md](docs/line_following.md) — 3-channel IR normalization, 200 Hz PD steering, and coast-phase drift correction.
- [docs/design_notes.md](docs/design_notes.md) — Timer/pin allocation, flash logging constraints, and test bug reviews.
- [docs/pinout.pdf](docs/pinout.pdf) ([docs/pinout.tex](docs/pinout.tex)) — Pin map and BTS7960 wiring.
- [docs/parts_list.md](docs/parts_list.md) — Detailed bill of materials and dropped components.
- [tools/README.md](tools/README.md) — `photofinish` telemetry capture, analysis, and visualization tool usage.
