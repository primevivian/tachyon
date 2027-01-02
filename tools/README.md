# Photofinish

`photofinish` is a cross-platform Python tool for capturing, analyzing, and visualizing telemetry logs from the Tachyon Dragster robot.

It reads individual `.txt` or `.csv` dumps from a runs folder, pairs them with tape-measured end-of-track offsets, prints a multi-run summary table in the terminal, and generates a self-contained offline HTML dashboard with interactive SVG graphs.

## Requirements

- Python 3.9 or newer on Linux or Windows.
- No third-party packages are required. Every subcommand runs on the Python standard library.
- If `pyserial` is installed, `capture` and `ports` use it. Otherwise they fall back to POSIX `termios` on Linux and Win32 `ctypes` on Windows.

## Quick start

Run commands from the repository root. You can also run the script from any other directory by passing its path.

On Linux:

```bash
python3 tools/photofinish.py analyze data/runs
```

On Windows (PowerShell or Command Prompt):

```powershell
python tools\photofinish.py analyze data\runs
```

Passing a folder path directly runs `analyze`:

```bash
python3 tools/photofinish.py data/runs
```

When the command finishes, it prints the comparison table to your terminal, writes `data/runs/report.html`, and opens the report in your default browser. Pass `--no-open` to skip launching the browser.

## Capture runs over USB serial

Use `capture` to read flash dumps directly from the CP2102 adapter instead of copying text out of a serial monitor.

1. Connect the CP2102 USB-to-serial adapter to the PC.
2. List detected ports if you do not know the port name:

```bash
python3 tools/photofinish.py ports
```

3. Hold the robot push button (`PD4`) while powering on the robot to enter flash dump mode.
4. Start capture:

```bash
python3 tools/photofinish.py capture --rebuild
```

If your system has one serial port, `capture` selects it automatically. If multiple ports exist, pass `--port /dev/ttyUSB0` on Linux or `--port COM3` on Windows.

When the dump completes, `capture` saves the telemetry to the next sequential filename in `data/runs/` (`run_001.txt`, `run_002.txt`, and so on) and exits. Unless you pass `--no-prompt`, it asks for an optional tape-measured stop offset in millimeters and a short note, writes both into the saved file header, and prints a one-line run summary. When `--rebuild` is set, it also regenerates `report.html` and opens the report in your default browser unless you pass `--no-open`.

If Linux denies permission on `/dev/ttyUSB0`, add your user to the serial device group (`dialout` on Debian or Ubuntu, `uucp` on Arch) and log in again.

## Use manually copied serial logs

If you capture logs with `picocom`, PuTTY, or another serial monitor, save each run as a `.txt` or `.csv` file in `data/runs/`.

`photofinish` handles UTF-8 BOM, Windows CRLF line endings, ANSI escape codes, and serial monitor banner text. It searches each file for the exact firmware header:

```csv
t_ms,speed_mm_s,enc1,enc2,line_pos,pd_steer,light
```

Files containing `no log data` or missing the header are skipped with a warning instead of stopping analysis.

## Record manual stopping measurements

Record each tape-measured stopping offset relative to the 10.0 m finish line. Use a positive number when the robot stops past the 10.0 m line and a negative number when the robot stops short of the line.

You can store manual measurements in either of two ways.

### Option 1: sidecar `manual.csv` in the runs folder

Create or update `data/runs/manual.csv` with all discovered run files without overwriting existing entries:

```bash
python3 tools/photofinish.py init-manual data/runs
```

Edit `data/runs/manual.csv` in any text editor or spreadsheet program:

```csv
file,manual_end_mm,notes
run_001.txt,155,Fresh 3S LiPo 12.5V
run_002.txt,210,Cleaned tires
run_003.txt,-35,Stopped short
```

The `file` column matches either the full filename (`run_001.txt`) or the filename stem (`run_001`). You can also use a `manual_end_cm` column instead of `manual_end_mm`.

### Option 2: inline header comments inside a run file

Place `#` metadata lines above the CSV header inside any `.txt` or `.csv` run file:

```text
# manual_end_mm: 155
# notes: Fresh 3S LiPo 12.5V
t_ms,speed_mm_s,enc1,enc2,line_pos,pd_steer,light
0,0,0,0,0,0,720
```

`# manual_end_cm:` is also supported and converted to millimeters.

When both exist, non-empty values in `manual.csv` override inline comments. Empty fields in `manual.csv` leave inline comments intact.

## Use the HTML report

`report.html` contains inline CSS, JavaScript, and SVG chart rendering. It loads over `file://` with no internet connection.

- **KPI strip:** shows completed run count, fastest 10 m crossing time, mean stop offset, mean line RMS, and a suggested `TARGET_DIST_MM` adjustment for `firmware/src/main.c`.
- **Run Comparison table:** click any column header to sort, click a row to load it in the **Run Inspector**, filter by status or text, and use the checkboxes in the **Show** column to toggle runs on or off in the charts.
- **Trajectory charts:** switch the X-axis between **Distance (m)** and **Time (s)**, hover any chart to inspect per-run values and phase, and click **Download SVG** on any chart card to save a clean white-background SVG for your report.
- **Start-Light Sensor:** expand the **Start-Light Sensor (light ADC)** section to inspect the TEMT6000 trace.
- **Report export:** click **Copy LABSI HTML Table** to copy a Portuguese `<TABLE>` formatted for `index.html`, or click **Download Summary CSV** to save all computed metrics.

## Command reference

### `analyze`

```bash
python3 tools/photofinish.py analyze [runs_dir] [options]
```

| Argument or flag | Default | Purpose |
| --- | --- | --- |
| `runs_dir` | `data/runs` | Folder containing `.txt` and `.csv` run logs. |
| `--out PATH` | `<runs_dir>/report.html` | Output path for the HTML dashboard. |
| `--csv PATH` | none | Write all per-run metrics to a summary CSV file. |
| `--no-html` | off | Print the terminal summary without writing HTML. |
| `--open` / `--no-open` | on | Open the generated HTML report in the default browser. Pass `--no-open` to skip. |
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
| `--runs-dir DIR` | `data/runs` | Directory where captured run files are saved. |
| `--prefix STR` | `run` | Filename prefix for auto-numbered logs (`run_001.txt`). |
| `--name FILE` | auto | Explicit filename inside `--runs-dir`. |
| `--manual-end-mm FLOAT` | prompt | Signed tape-measured stop offset from track end in millimeters. |
| `--notes TEXT` | prompt | Optional run notes written into the file header. |
| `--no-prompt` | off | Skip interactive prompts for manual offset and notes. |
| `--timeout FLOAT` | `30.0` | Seconds to wait for a dump before timing out. |
| `--rebuild` | off | Regenerate the terminal table and `report.html` after saving. |
| `--open` / `--no-open` | on | Open the rebuilt HTML report in the default browser when `--rebuild` is set. Pass `--no-open` to skip. |

### `init-manual`

```bash
python3 tools/photofinish.py init-manual [runs_dir]
```

Creates or updates `<runs_dir>/manual.csv` with all discovered run files while keeping existing measurements and notes unchanged.

### `ports`

```bash
python3 tools/photofinish.py ports
```

Lists serial ports detected on the current machine.

## Metrics reference

Defaults match `firmware/src/main.c` (`WHEEL_CIRC_TENTHS_MM = 2042`, `WHEEL_CPR = 338`, `TARGET_DIST_MM = 9250`, `COAST_DRIFT_THRESH = 400`, `STEER_MAX = 400`, `LOG_MAX_SAMPLES = 109`).

| Metric | Definition |
| --- | --- |
| `status` | `truncated` if the run reaches 109 samples while wheels are moving, `completed` if total distance reaches `TARGET_DIST_MM`, or `aborted` otherwise. |
| `phase` | `drive` while distance is below `TARGET_DIST_MM`, `coast` from the first sample at or above `TARGET_DIST_MM` through the last encoder advance, and `stopped` afterward. |
| `total_distance_mm` | Average encoder distance `((enc1 + enc2) / 2) * (wheel_circ_mm / wheel_cpr)`. |
| `drive_distance_mm` / `coast_distance_mm` | Distance at the end of `drive` and additional distance travelled during `coast`. |
| `robot_end_mm` | Signed robot-estimated offset from track end (`total_distance_mm - track_length_mm`). |
| `manual_end_mm` | Signed tape-measured offset from track end when provided. |
| `odometry_error_mm` | `robot_end_mm - manual_end_mm`. |
| `effective_slip_pct` | `(total_distance_mm - (track_length_mm + manual_end_mm)) / (track_length_mm + manual_end_mm) * 100`. |
| `finish_time_ms` | Linearly interpolated crossing time at `track_length_mm`. Blank when the run stops short. |
| `active_time_ms` / `logged_time_ms` | Time of the last encoder advance versus time of the final logged sample. |
| `peak_speed_mm_s` / `avg_speed_mm_s` | Maximum logged speed and average speed over active motion time. |
| `rise_time_90_ms` | Interpolated time from `t = 0` to 90% of `peak_speed_mm_s`. |
| `peak_accel_m_s2` / `coast_decel_m_s2` | Maximum interval forward acceleration and average deceleration during `coast`. |
| `line_rms` / `line_mean_bias` / `line_max_abs` | RMS, signed average bias, and peak absolute value of `line_pos` across active samples. |
| `line_centered_pct` / `line_coast_nudge_pct` | Percent of active samples with `|line_pos| < 200`, and percent of `coast` samples with `|line_pos| >= 400`. |
| `steer_rms_pct` / `steer_max_pct` / `steer_sat_pct` | RMS, peak, and saturation rate (`|pd_steer| >= 400`) of `pd_steer / 10` in percent duty over `drive`. |
| `steer_reversals_per_s` | Sign changes per second of non-zero `pd_steer` during `drive`. |
| `wheel_diff_mm` / `wheel_diff_pct` | Final left-minus-right wheel travel `(enc1 - enc2) * mm_per_edge` and percentage of mean encoder count. |
| `recommended_target_dist_mm` | `round(TARGET_DIST_MM - mean(manual_end_mm))` over completed runs when manual offsets exist, or using `robot_end_mm` otherwise. |

## Run tests

Run the unit and CLI test suite from the repository root:

```bash
python3 -m unittest discover -s tools/photofinish/tests -v
```
