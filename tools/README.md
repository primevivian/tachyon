# Photofinish

`photofinish` captures, analyzes, and visualizes telemetry logs from the Tachyon Dragster robot.

It reads `.txt` and `.csv` dumps from a runs folder and pairs each run with tape-measured end-of-track offsets. It then prints a comparison table in your terminal and writes an offline HTML dashboard with interactive SVG graphs.

## Requirements

`photofinish` runs on Linux and Windows with these requirements:

- **Python 3.9 or newer.** Every subcommand runs on the Python standard library with no third-party packages.
- **Optional `pyserial`.** If `pyserial` is installed, `capture` and `ports` use it. Otherwise they fall back to POSIX `termios` on Linux and Win32 `ctypes` on Windows.

## Quick start

Run these commands from the repository root. To run from another directory, pass the path to `tools/photofinish.py`.

On Linux, analyze the default `data/runs` folder:

```bash
python3 tools/photofinish.py analyze data/runs
```

On Windows in PowerShell or Command Prompt, run:

```powershell
python tools\photofinish.py analyze data\runs
```

You can also invoke `analyze` without typing the subcommand. Run `photofinish.py` with no arguments to run `analyze data/runs`, or pass a folder path directly:

```bash
python3 tools/photofinish.py
python3 tools/photofinish.py data/runs
```

If you analyze runs recorded with the current `firmware/src/main.c` cutoff (`TARGET_DIST_MM = 9150`), pass `--target-mm 9150`:

```bash
python3 tools/photofinish.py analyze data/runs --target-mm 9150
```

When `analyze` finishes, it prints the comparison table to your terminal and writes `data/runs/report.html`. It also opens `report.html` in your default browser unless you pass `--no-open` or `--no-html`.

## Capture runs over USB serial

Use `capture` to read a flash dump directly from the CP2102 USB-to-serial adapter instead of copying text from a serial monitor.

1. Connect the CP2102 adapter to your computer.
2. If you do not know the port name, list detected serial ports:

   ```bash
   python3 tools/photofinish.py ports
   ```

3. Hold the robot push button (`PD4`) while you power on the robot to enter flash dump mode.
4. Start a single-shot capture:

   ```bash
   python3 tools/photofinish.py capture --rebuild
   ```

If your computer has one serial port, `capture` selects it automatically. If multiple ports exist, pass `--port /dev/ttyUSB0` on Linux or `--port COM3` on Windows.

When the dump completes, `capture` saves one telemetry file to the next sequential name in `data/runs/` (`run_001.txt`, `run_002.txt`, and so on) and exits. It prints a one-line summary of the saved run.

By default, `capture` prompts you for a signed tape-measured stop offset in millimeters and a short note, then writes both into the saved file header. To pass those values on the command line instead, use `--manual-end-mm` and `--notes`:

```bash
python3 tools/photofinish.py capture --manual-end-mm 155 --notes "Fresh 3S LiPo" --rebuild
```

To skip interactive prompts completely, pass `--no-prompt`.

When you pass `--rebuild`, `capture` also regenerates the terminal summary and `report.html`. It opens `report.html` in your default browser unless you pass `--no-open`.

If Linux denies permission on `/dev/ttyUSB0`, add your user to the serial device group (`dialout` on Debian or Ubuntu, `uucp` on Arch) and log in again.

## Use manually copied serial logs

If you capture logs with `picocom`, PuTTY, or another serial monitor, save each run as a `.txt` or `.csv` file in `data/runs/`.

`photofinish` strips UTF-8 byte order marks, Windows CRLF line endings, ANSI escape codes, and serial monitor banner text. It searches each file for the exact firmware CSV header:

```csv
t_ms,speed_mm_s,enc1,enc2,line_pos,pd_steer,light
```

If a file contains `no log data` or lacks this header, `photofinish` skips it with a warning and analyzes the remaining files.

## Record manual stopping measurements

Record each tape-measured stopping offset relative to the 10.0 m finish line. Enter a positive number when the robot stops past the 10.0 m line, and enter a negative number when it stops short.

You can store manual measurements in a sidecar `manual.csv` file or in inline header comments.

### Sidecar `manual.csv`

Create or update `data/runs/manual.csv` with every discovered run file while keeping existing entries unchanged:

```bash
python3 tools/photofinish.py init-manual data/runs
```

Edit `data/runs/manual.csv` in a text editor or spreadsheet program:

```csv
file,manual_end_mm,notes
run_001.txt,155,Fresh 3S LiPo 12.5V
run_002.txt,210,Cleaned tires
run_003.txt,-35,Stopped short
```

The `file` column matches either the full filename (`run_001.txt`) or the filename stem (`run_001`). You can use a `manual_end_cm` column instead of `manual_end_mm`, and `photofinish` converts centimeters to millimeters.

### Inline header comments

Place `#` metadata lines above the CSV header inside any `.txt` or `.csv` run file:

```text
# manual_end_mm: 155
# notes: Fresh 3S LiPo 12.5V
t_ms,speed_mm_s,enc1,enc2,line_pos,pd_steer,light
0,0,0,0,0,0,720
```

You can also use `# manual_end_cm:` to record centimeters. `photofinish` converts the value to millimeters.

When both sources exist for a run, non-empty values in `manual.csv` override inline comments. Empty fields in `manual.csv` leave inline comments intact.

## Use the HTML report

`report.html` bundles inline CSS, JavaScript, and SVG chart rendering. Open it directly over `file://` with no internet connection.

The report contains these sections and controls:

- **KPI strip.** Shows completed run count, fastest 10 m finish time, mean stop offset, mean line RMS, and a suggested `TARGET_DIST_MM` value for `firmware/src/main.c`.
- **Run Comparison table.** Click any column header to sort. Filter rows with the **All**, **Completed**, and search controls. Click a row to load it in the **Run Inspector**. Use the **Show** checkboxes, **Select All**, and **None** buttons to toggle runs in the charts.
- **Trajectory and accuracy charts.** Switch the X-axis between **Distance (m)** and **Time (s)**. The six main chart cards show speed profile, central line deviation, PD steering effort, wheel differential, end-of-track stop accuracy, and distance vs. time. Hover over any chart to inspect per-run values and phase. Click **Download SVG** on any card to save a white-background SVG file.
- **Start-light chart.** Expand **07 // Start-Light Sensor (light ADC)** to inspect the TEMT6000 trace or save it with **Download SVG**.
- **Run Inspector.** Displays timing, speed, odometry, line tracking, steering, encoder, light, and metadata metrics for the selected run.
- **Report export.** Click **Copy LABSI HTML Table** to copy a Portuguese `<TABLE>` formatted for `index.html`. Click **Download Summary CSV** to save all computed metrics.

## Command reference

### `analyze`

```bash
python3 tools/photofinish.py analyze [runs_dir] [options]
```

| Argument or flag | Default | Purpose |
| --- | --- | --- |
| `runs_dir` | `data/runs` | Folder containing `.txt` and `.csv` telemetry logs. |
| `--out PATH` | `<runs_dir>/report.html` | Output path for the HTML dashboard. |
| `--csv PATH` | none | Optional output path for the summary CSV file. |
| `--no-html` | off | Print the terminal summary without writing `report.html`. |
| `--open`, `--no-open` | `--open` | Open the generated HTML report in your default browser. Pass `--no-open` to skip opening the browser. |
| `--track-mm INT` | `10000` | Track length in millimeters. |
| `--target-mm INT` | `9250` | Firmware drive cutoff `TARGET_DIST_MM` in millimeters. |
| `--wheel-circ-mm FLOAT` | `204.2` | Wheel circumference in millimeters. |
| `--wheel-cpr INT` | `338` | Encoder 2x edges per wheel revolution. |

### `capture`

```bash
python3 tools/photofinish.py capture [options]
```

| Flag | Default | Purpose |
| --- | --- | --- |
| `--port PORT` | auto-detect | Serial port path such as `/dev/ttyUSB0` or `COM3`. |
| `--baud INT` | `115200` | Serial baud rate. |
| `--runs-dir DIR` | `data/runs` | Directory where `capture` saves run files. |
| `--prefix STR` | `run` | Filename prefix for auto-numbered logs such as `run_001.txt`. |
| `--name FILE` | auto | Explicit output filename inside `--runs-dir`. |
| `--manual-end-mm FLOAT` | prompt | Signed tape-measured stop offset from the 10 m finish line in millimeters. |
| `--notes TEXT` | prompt | Optional run notes written into the saved file header. |
| `--no-prompt` | off | Skip interactive prompts for `manual_end_mm` and `notes` after capture. |
| `--timeout FLOAT` | `30.0` | Seconds to wait for a dump before timing out. |
| `--rebuild` | off | Regenerate the terminal summary and `report.html` after saving. |
| `--open`, `--no-open` | `--open` | Open the rebuilt HTML report in your default browser when `--rebuild` is set. Pass `--no-open` to skip opening the browser. |

### `init-manual`

```bash
python3 tools/photofinish.py init-manual [runs_dir]
```

Creates or updates `<runs_dir>/manual.csv` with all discovered run files while keeping existing measurements and notes unchanged.

### `ports`

```bash
python3 tools/photofinish.py ports
```

Lists serial ports detected on your computer.

## Metrics reference

`TrackConfig` in `tools/photofinish/models.py` defaults to `wheel_circ_tenths_mm = 2042`, `wheel_cpr = 338`, `target_dist_mm = 9250`, `coast_drift_thresh = 400`, `steer_max = 400`, and `log_max_samples = 109`. The current `firmware/src/main.c` uses `TARGET_DIST_MM = 9150`, `STEER_MAX = 230`, and free coasting without coast nudging. When you evaluate runs recorded with the updated firmware cutoff, pass `--target-mm 9150` to `analyze`.

| Metric | Definition |
| --- | --- |
| `status` | `truncated` if the run reaches `log_max_samples` (109) samples while wheels are moving, `completed` if total distance reaches `target_dist_mm`, or `aborted` otherwise. |
| `phase` | `drive` while distance is below `target_dist_mm`, `coast` from the first sample at or above `target_dist_mm` through the last encoder advance, and `stopped` afterward. |
| `total_distance_mm` | Average encoder distance `((enc1 + enc2) / 2) * (wheel_circ_mm / wheel_cpr)`. |
| `drive_distance_mm`, `coast_distance_mm` | Distance at the end of `drive` and additional distance traveled during `coast`. |
| `robot_end_mm` | Signed robot-estimated offset from track end, computed as `total_distance_mm - track_length_mm`. |
| `manual_end_mm` | Signed tape-measured offset from track end when provided. |
| `odometry_error_mm` | Difference between robot odometry and tape measurement, computed as `robot_end_mm - manual_end_mm`. |
| `effective_slip_pct` | `(total_distance_mm - (track_length_mm + manual_end_mm)) / (track_length_mm + manual_end_mm) * 100`. |
| `finish_time_ms` | Linearly interpolated crossing time at `track_length_mm`. Blank when the run stops short. |
| `active_time_ms`, `logged_time_ms` | Time of the last encoder advance and time of the final logged sample. |
| `peak_speed_mm_s`, `avg_speed_mm_s` | Maximum logged speed and average speed over active motion time. |
| `rise_time_90_ms` | Interpolated time from `t = 0` to 90% of `peak_speed_mm_s`. |
| `peak_accel_m_s2`, `coast_decel_m_s2` | Maximum interval forward acceleration and average deceleration during `coast`. |
| `line_rms`, `line_mean_bias`, `line_max_abs` | RMS, signed average bias, and peak absolute value of `line_pos` across active samples. |
| `line_centered_pct`, `line_coast_nudge_pct` | Percentage of active samples with `|line_pos| < 200`, and percentage of `coast` samples with `|line_pos| >= 400`. |
| `steer_rms_pct`, `steer_max_pct`, `steer_sat_pct` | RMS, peak, and saturation rate (`|pd_steer| >= 400` using default `steer_max`) of `pd_steer / 10` in percent duty over `drive`. |
| `steer_reversals_per_s` | Sign changes per second of non-zero `pd_steer` during `drive`. |
| `wheel_diff_mm`, `wheel_diff_pct` | Final left-minus-right wheel travel `(enc1 - enc2) * mm_per_edge` and percentage of mean encoder count. |
| `recommended_target_dist_mm` | `round(target_dist_mm - mean(manual_end_mm))` over completed runs when manual offsets exist, or over `robot_end_mm` when manual offsets are absent. |

## Run tests

Run the unit and CLI test suite from the repository root:

```bash
python3 -m unittest discover -s tools/photofinish/tests -v
```
