from __future__ import annotations

import argparse
import sys
import webbrowser
from collections.abc import Sequence
from datetime import datetime
from pathlib import Path

from photofinish.metrics import analyze_run, summarize_fleet
from photofinish.models import RunMetadata, TrackConfig
from photofinish.parser import load_runs_dir, parse_run_file, write_manual_template
from photofinish.report import format_terminal_report, render_html_report, write_summary_csv
from photofinish.serial_capture import (
    CaptureState,
    capture_from_port,
    list_serial_ports,
    next_run_path,
    save_captured_run,
)

_SUBCOMMANDS = frozenset({"analyze", "capture", "init-manual", "ports"})


def _positive_int(raw: str) -> int:
    value = int(raw)
    if value <= 0:
        raise argparse.ArgumentTypeError("must be > 0")
    return value


def _positive_float(raw: str) -> float:
    value = float(raw)
    if value <= 0.0:
        raise argparse.ArgumentTypeError("must be > 0")
    return value


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="photofinish",
        description="Tachyon Dragster telemetry capture, analysis, and visualization tool.",
    )
    subparsers = parser.add_subparsers(dest="command")

    p_analyze = subparsers.add_parser(
        "analyze",
        help="Parse runs in a directory, print terminal summary, and generate report.html.",
    )
    p_analyze.add_argument(
        "runs_dir",
        nargs="?",
        default="data/runs",
        help="Directory containing telemetry .txt/.csv logs (default: data/runs).",
    )
    p_analyze.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Output HTML report path (default: <runs_dir>/report.html).",
    )
    p_analyze.add_argument(
        "--csv",
        type=Path,
        default=None,
        help="Optional summary CSV output path.",
    )
    p_analyze.add_argument(
        "--no-html",
        action="store_true",
        help="Skip writing the HTML report.",
    )
    p_analyze.add_argument(
        "--open",
        action="store_true",
        help="Open the generated HTML report in the default browser.",
    )
    p_analyze.add_argument(
        "--track-mm",
        type=_positive_int,
        default=TrackConfig.track_length_mm,
        help=f"Track length in mm (default: {TrackConfig.track_length_mm}).",
    )
    p_analyze.add_argument(
        "--target-mm",
        type=_positive_int,
        default=TrackConfig.target_dist_mm,
        help=f"Drive cutoff distance TARGET_DIST_MM in mm (default: {TrackConfig.target_dist_mm}).",
    )
    p_analyze.add_argument(
        "--wheel-circ-mm",
        type=_positive_float,
        default=TrackConfig.wheel_circ_tenths_mm / 10.0,
        help=f"Wheel circumference in mm (default: {TrackConfig.wheel_circ_tenths_mm / 10.0:.1f}).",
    )
    p_analyze.add_argument(
        "--wheel-cpr",
        type=_positive_int,
        default=TrackConfig.wheel_cpr,
        help=f"Encoder 2x edges per wheel revolution (default: {TrackConfig.wheel_cpr}).",
    )

    p_capture = subparsers.add_parser(
        "capture",
        help="Capture flash telemetry dump from the robot over USB serial (115200 8N1).",
    )
    p_capture.add_argument("--port", default=None, help="Serial port (e.g. /dev/ttyUSB0 or COM3).")
    p_capture.add_argument("--baud", type=_positive_int, default=115200, help="Baud rate (default: 115200).")
    p_capture.add_argument("--runs-dir", type=Path, default=Path("data/runs"), help="Directory to save runs.")
    p_capture.add_argument("--prefix", default="run", help="Auto-numbered filename prefix (default: run).")
    p_capture.add_argument("--name", default=None, help="Explicit output filename inside runs-dir.")
    p_capture.add_argument(
        "--manual-end-mm",
        type=float,
        default=None,
        help="Signed manual stop offset from 10 m finish line in mm.",
    )
    p_capture.add_argument("--notes", default="", help="Optional run notes.")
    p_capture.add_argument(
        "--no-prompt",
        action="store_true",
        help="Do not prompt interactively for manual_end_mm or notes after capture.",
    )
    p_capture.add_argument(
        "--loop",
        action="store_true",
        help="Keep capturing consecutive dumps until Ctrl-C.",
    )
    p_capture.add_argument(
        "--timeout",
        type=_positive_float,
        default=30.0,
        help="Seconds to wait for each dump before timing out (default: 30).",
    )
    p_capture.add_argument(
        "--rebuild",
        action="store_true",
        help="Regenerate the terminal summary and HTML report after saving.",
    )

    p_init = subparsers.add_parser(
        "init-manual",
        help="Create or update manual.csv with discovered run files without overwriting existing values.",
    )
    p_init.add_argument(
        "runs_dir",
        nargs="?",
        default="data/runs",
        help="Directory containing telemetry logs (default: data/runs).",
    )

    subparsers.add_parser("ports", help="List detected serial ports.")
    return parser


def _cmd_analyze(args: argparse.Namespace) -> int:
    runs_dir = Path(args.runs_dir)
    config = TrackConfig(
        wheel_circ_tenths_mm=args.wheel_circ_mm * 10.0,
        wheel_cpr=args.wheel_cpr,
        target_dist_mm=args.target_mm,
        track_length_mm=args.track_mm,
    )

    ignore_paths: set[Path] = set()
    if args.csv is not None:
        ignore_paths.add(args.csv)

    parsed_runs, warnings = load_runs_dir(runs_dir, ignore_paths=ignore_paths)
    analyzed = [analyze_run(run, config) for run in parsed_runs]
    summary = summarize_fleet(analyzed, config)

    print(format_terminal_report(analyzed, summary, warnings, config))

    if args.csv is not None:
        csv_path = write_summary_csv(analyzed, args.csv)
        print(f"\nWrote summary CSV: {csv_path}")

    if not args.no_html:
        out_path = args.out if args.out is not None else runs_dir / "report.html"
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            render_html_report(analyzed, summary, warnings, config),
            encoding="utf-8",
        )
        print(f"\nWrote HTML report: {out_path}")
        if args.open:
            webbrowser.open(out_path.resolve().as_uri())

    return 0


def _resolve_port(requested: str | None) -> str | None:
    if requested:
        return requested
    ports = list_serial_ports()
    if len(ports) == 1:
        print(f"Auto-selected serial port: {ports[0]}")
        return ports[0]
    if not ports:
        print("No serial ports detected. Connect the CP2102 adapter or pass --port.", file=sys.stderr)
        return None
    print("Multiple serial ports detected. Pass --port explicitly:", file=sys.stderr)
    for port in ports:
        print(f"  {port}", file=sys.stderr)
    return None


def _prompt_optional_metadata(
    manual_end_mm: float | None,
    notes: str,
) -> tuple[float | None, str]:
    if not sys.stdin.isatty():
        return manual_end_mm, notes
    if manual_end_mm is None:
        try:
            raw = input("Manual stop offset from 10 m finish in mm (blank to skip): ").strip()
        except EOFError:
            raw = ""
        if raw:
            cleaned = raw.replace(",", ".") if ("," in raw and "." not in raw) else raw
            try:
                manual_end_mm = float(cleaned)
            except ValueError:
                print(f"Ignoring invalid numeric input: {raw}", file=sys.stderr)
    if not notes:
        try:
            notes = input("Run notes (blank to skip): ").strip()
        except EOFError:
            notes = ""
    return manual_end_mm, notes


def _cmd_capture(args: argparse.Namespace) -> int:
    port = _resolve_port(args.port)
    if port is None:
        return 2

    runs_dir: Path = args.runs_dir
    config = TrackConfig()
    captured_count = 0

    try:
        while True:
            print(f"Listening on {port} at {args.baud} 8N1 (timeout {args.timeout:g}s)...")
            result = capture_from_port(port, baud=args.baud, timeout_s=args.timeout)

            if result.state is CaptureState.NO_LOG_DATA:
                print("Robot reported 'no log data'. Run a drag strip first.", file=sys.stderr)
                if not args.loop:
                    return 1
                continue

            if result.state is not CaptureState.COMPLETE:
                print(result.message or "Capture timed out.", file=sys.stderr)
                if not args.loop:
                    return 1
                continue

            if args.name and not args.loop:
                out_path = runs_dir / args.name
            else:
                out_path = next_run_path(runs_dir, prefix=args.prefix)

            manual_mm = args.manual_end_mm
            notes = args.notes
            if not args.no_prompt:
                manual_mm, notes = _prompt_optional_metadata(manual_mm, notes)

            meta = RunMetadata(
                manual_end_mm=manual_mm,
                notes=notes,
                captured_at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                port=port,
            )
            save_captured_run(out_path, result.header, result.rows, meta)
            captured_count += 1
            print(f"Saved {len(result.rows)} samples to {out_path}")

            parsed, warn = parse_run_file(out_path)
            if parsed is not None:
                metrics = analyze_run(parsed, config)
                finish_s = (
                    f"{metrics.finish_time_ms / 1000.0:.3f} s"
                    if metrics.finish_time_ms is not None
                    else "short"
                )
                print(
                    f"  status={metrics.status.value} | 10m={finish_s} | "
                    f"peak={metrics.peak_speed_mm_s / 1000.0:.2f} m/s | "
                    f"dist={metrics.total_distance_mm:.0f} mm (robot {metrics.robot_end_mm:+.0f} mm) | "
                    f"line_rms={metrics.line_rms:.0f}"
                )
            elif warn is not None:
                print(f"  warning: {warn.reason}", file=sys.stderr)

            if args.rebuild:
                analyze_args = argparse.Namespace(
                    runs_dir=str(runs_dir),
                    out=None,
                    csv=None,
                    no_html=False,
                    open=False,
                    track_mm=config.track_length_mm,
                    target_mm=config.target_dist_mm,
                    wheel_circ_mm=config.wheel_circ_mm,
                    wheel_cpr=config.wheel_cpr,
                )
                _cmd_analyze(analyze_args)

            if not args.loop:
                break
            print("Ready for next dump (press Ctrl-C to stop)...")
    except KeyboardInterrupt:
        print(f"\nStopped capture ({captured_count} run(s) saved).")
    except OSError as exc:
        print(f"Serial error on {port}: {exc}", file=sys.stderr)
        return 1

    return 0


def _cmd_init_manual(args: argparse.Namespace) -> int:
    manual_path = write_manual_template(Path(args.runs_dir))
    print(f"Updated manual template: {manual_path}")
    return 0


def _cmd_ports() -> int:
    ports = list_serial_ports()
    if not ports:
        print("No serial ports found.")
        return 0
    for port in ports:
        print(port)
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    raw_args = list(sys.argv[1:] if argv is None else argv)
    if not raw_args:
        raw_args = ["analyze"]
    elif raw_args[0] not in _SUBCOMMANDS and raw_args[0] not in ("-h", "--help"):
        raw_args = ["analyze", *raw_args]

    parser = _build_parser()
    args = parser.parse_args(raw_args)

    if args.command == "analyze":
        return _cmd_analyze(args)
    if args.command == "capture":
        return _cmd_capture(args)
    if args.command == "init-manual":
        return _cmd_init_manual(args)
    if args.command == "ports":
        return _cmd_ports()

    parser.print_help()
    return 0
