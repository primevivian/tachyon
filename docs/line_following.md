# TACHYON Dragster: Line-Following Routine

Technical documentation of the 3-channel line-following and coast-steering routine implemented in `firmware/src/main.c` for the ATmega328P (16 MHz, `avr-libc` only, no external libraries).

## 1. Sensor wiring and ADC sampling

The robot uses the center three channels of the Waveshare 12223 5-channel analog IR tracker:

| Sensor | Position | ATmega328P Pin | ADC Channel | Macro in `main.c` |
|---|---|---|---|---|
| IR2 | Left | PC0 (A0) | `ADC0` | `ADC_CH_IR_LEFT` |
| IR3 | Middle | PC3 (A3) | `ADC3` | `ADC_CH_IR_MID` |
| IR4 | Right | PC2 (A2) | `ADC2` | `ADC_CH_IR_RIGHT` |

The ADC uses the `AVcc` (5 V) reference with prescaler 128 (`125 kHz` ADC clock, ~104 us per conversion) and digital input buffers disabled on `ADC0`–`ADC3` (`DIDR0`). Whenever `adc_read()` switches channels, it discards the first conversion so the sample-and-hold capacitor settles to the new channel's voltage before the returned reading is taken.

The control loop runs every **5 ms (200 Hz)** driven by the Timer2 1 ms system tick.

## 2. Signal normalization (`ir_strength`)

Bench characterization (`data/tests/line_sensor_test.txt`) measured the bright track background at ~973 counts and the dark guide line at 0–150 counts (line reads lower than background). Each raw 10-bit ADC reading `raw` is normalized to a `0..1000` line-strength value:

- `raw >= LINE_BG` (`973`): strength is `0` (track background).
- `raw <= LINE_DARK` (`100`): strength is `1000` (fully over the line).
- Otherwise:

$$\text{strength} = \frac{(\text{LINE\_BG} - \text{raw}) \times 1000}{\text{LINE\_BG} - \text{LINE\_DARK}}$$

All math uses integer arithmetic (`uint32_t` / `int32_t`) with zero floating-point operations.

## 3. Weighted line position (`line_read`)

The three normalized strengths (`left`, `mid`, `right`) are summed:

$$\text{sum} = \text{left} + \text{mid} + \text{right}$$

- If `sum < LINE_LOST_SUM` (`250`), `line_read()` returns `0` (line not seen).
- Otherwise, it computes the weighted centroid position in `[-1000, +1000]` and returns `1`:

$$\text{pos} = \frac{(\text{right} - \text{left}) \times 1000}{\text{left} + \text{mid} + \text{right}}$$

| `pos` value | Physical meaning |
|---|---|
| `-1000` | Line is directly under `IR2` (left); robot drifted right |
| `0` | Line is centered under `IR3` (middle) |
| `+1000` | Line is directly under `IR4` (right); robot drifted left |

### Lost-line handling

If `line_read()` returns `0` during a run, `pos` decays toward zero on each 5 ms tick:

```c
pos = (int16_t)((pos * 3) / 4);
```

This keeps the robot steering gently back across a brief gap in the line while preventing a single floor shadow or missing line from latching a permanent turn.

## 4. PD steering controller (`run_drag_strip`)

On every 5 ms control tick, the firmware computes a discrete-time PD steering command:

1. **Derivative term.** Computed only when the line was seen on both the current and previous ticks (`seen && prev_seen`), avoiding a false derivative spike when re-acquiring the line:

   $$d_{\text{err}} = \text{pos}_k - \text{pos}_{k-1}$$

2. **Steering output.** Scaled by `1000` in fixed-point integer math and multiplied by `STEER_SIGN` (`+1` when M1 is left and M2 is right; `-1` if swapped):

   $$\text{steer} = \text{STEER\_SIGN} \times \frac{\text{STEER\_KP} \cdot \text{pos}_k + \text{STEER\_KD} \cdot d_{\text{err}}}{1000}$$

3. **Clamp.** `steer` is clamped to `[-STEER_MAX, +STEER_MAX]` (`-400..+400` in 0.1% duty units).

## 5. Launch ramp and differential drive

### Launch ramp

To avoid tire slip on launch, `base` duty ramps linearly from `DUTY_MIN` (`150` = 15%) to `RUN_DUTY` (`1000` = 100%) over `LAUNCH_RAMP_MS` (`200 ms`).

### Saturation-preserving duty split

Raw motor duties (in 0.1% units, `0..1000`) are:

$$d_1 = \text{base} + \text{steer}, \qquad d_2 = \text{base} - \text{steer}$$

At full cruise (`base = 1000`), the outer motor cannot exceed `DUTY_MAX` (`1000`). Instead of clipping only the upper side (which would halve steering authority), the excess above `1000` is subtracted from the inner motor:

```c
if (d1 > DUTY_MAX) {
    d2 -= (d1 - DUTY_MAX);
    d1 = DUTY_MAX;
} else if (d2 > DUTY_MAX) {
    d1 -= (d2 - DUTY_MAX);
    d2 = DUTY_MAX;
}
```

`motors_drive()` then clamps both duties to `[DUTY_MIN, DUTY_MAX]` (`150..1000`), keeps both reverse pins (`PB3`, `PB4`) LOW, writes `OCR1A` and `OCR1B` (Timer1 4 kHz phase-correct PWM, `ICR1 = 2000`), and enables both BTS7960 bridges (`PD5`, `PD6` HIGH). Neither motor ever reverses or brakes during the run.

### Worked example: `IR2` (left) sees the line at 100% cruise

1. `IR2` reads `<= 100` (`left = 1000`), `IR3` and `IR4` read `>= 973` (`mid = 0`, `right = 0`).
2. `pos = ((0 - 1000) * 1000) / 1000 = -1000`.
3. Steady on `IR2` (`d_err = 0`, `STEER_SIGN = 1`): `steer = (250 * -1000) / 1000 = -250`.
4. Raw duties: `d1 = 1000 - 250 = 750`, `d2 = 1000 + 250 = 1250`.
5. Overflow shift: `d2` caps at `1000` (100%) and `d1` becomes `750 - 250 = 500` (50%).
6. Result: M1 (left) slows to 50% while M2 (right) stays at 100%, pivoting the robot left until `IR3` returns over the line.

## 6. Coast-phase drift correction (`motors_nudge`)

At `TARGET_DIST_MM` (`9250 mm`, measured from the average of both wheel encoders), `run_drag_strip()` calls `motors_coast()`, pulling `M1_EN` and `M2_EN` LOW before zeroing `OCR1A` and `OCR1B`. The BTS7960 bridges go high-Z so the JGA25-371 motors coast freely without dynamic braking or reverse current spikes.

While coasting, the robot continues polling the encoders and line sensor every 5 ms until both wheels stop producing edges for `COAST_STOP_MS` (`250 ms`) or `COAST_TIMEOUT_MS` (`2500 ms`) elapses:

- If the line is near center (`|pos| < COAST_DRIFT_THRESH`, `400`) or not visible, both drivers remain off (`motors_coast()`).
- If the robot drifts off center (`|pos| >= 400`), `motors_nudge()` leaves the inner motor high-Z coasting and pulses only the outer motor at **100% duty (`OCR = PWM_TOP`)**.

**Why 100% pulse instead of low-duty PWM during coasting:** a fast-spinning JGA25-371 generates back-EMF close to the 12 V supply. Enabling a bridge at low PWM duty would short the motor through the low-side MOSFETs during the off-time and drive reverse braking current into the driver and gearbox. At 100% duty, `V_supply >= back_EMF` and current can only flow forward.

## 7. Tuning parameters

All constants live at the top of `firmware/src/main.c`:

| Macro | Value | Units / Meaning |
|---|---|---|
| `LINE_BG` | `973` | ADC counts on track background |
| `LINE_DARK` | `100` | ADC counts over dark line |
| `LINE_LOST_SUM` | `250` | Minimum total strength (`0..3000`) to treat line as seen |
| `CTRL_PERIOD_MS` | `5` | Control loop period (ms, 200 Hz) |
| `STEER_KP` | `250` | Proportional gain (divided by 1000) |
| `STEER_KD` | `600` | Derivative gain (divided by 1000) |
| `STEER_MAX` | `400` | Maximum steering trim (0.1% duty units) |
| `STEER_SIGN` | `1` | Steering polarity (`1`: M1 left / M2 right; `-1`: swapped) |
| `DUTY_MIN` / `DUTY_MAX` | `150` / `1000` | Motor duty clamp during drive (15%..100%) |
| `RUN_DUTY` | `1000` | Cruise duty (100%) |
| `LAUNCH_RAMP_MS` | `200` | Linear launch ramp duration (ms) |
| `TARGET_DIST_MM` | `9250` | Distance where main drive shuts off to coast (mm) |
| `COAST_DRIFT_THRESH` | `400` | Minimum `|pos|` required to trigger a coast-phase nudge |
| `COAST_STOP_MS` | `250` | Encoder idle time to end coast phase (ms) |
| `COAST_TIMEOUT_MS` | `2500` | Maximum coast-phase duration (ms) |
