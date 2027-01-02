from __future__ import annotations

import csv
import io
import math
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

_TOOLS_DIR = Path(__file__).resolve().parents[2]
if str(_TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(_TOOLS_DIR))

from photofinish.cli import main as cli_main
from photofinish.metrics import analyze_run, summarize_fleet
from photofinish.models import (
    CSV_HEADER,
    ParsedRun,
    Phase,
    RunMetadata,
    RunStatus,
    Sample,
    TrackConfig,
)
from photofinish.parser import load_runs_dir, parse_run_file, write_manual_template
from photofinish.report import format_terminal_report, render_html_report, write_summary_csv
from photofinish.serial_capture import (
    CaptureResult,
    CaptureState,
    extract_dump_from_lines,
    next_run_path,
    save_captured_run,
)


def _edges_for_mm(dist_mm: float, config: TrackConfig = TrackConfig()) -> int:
    return round(dist_mm / config.mm_per_edge)


def _make_completed_rows(
    *,
    final_mm: float = 10050.0,
    cutoff_mm: float = 9280.0,
    wheel_bias_edges: int = 0,
    line_positions: list[int] | None = None,
    steers: list[int] | None = None,
) -> list[str]:
    config = TrackConfig()
    waypoints_mm = [
        0.0, 200.0, 600.0, 1200.0, 1900.0, 2700.0, 3600.0, 4600.0,
        5600.0, 6600.0, 7600.0, 8500.0, cutoff_mm,
        cutoff_mm + (final_mm - cutoff_mm) * 0.45,
        cutoff_mm + (final_mm - cutoff_mm) * 0.80,
        final_mm,
        final_mm,
        final_mm,
    ]
    speeds = [
        0, 1000, 2000, 3000, 3500, 4000, 4500, 5000,
        5000, 5000, 5000, 4500, 3900,
        2400, 1200, 400, 0, 0,
    ]
    default_lines = [0, 50, -80, 120, -150, 90, -40, 110, -90, 60, -70, 80, 150, 420, -180, 90, 90, 90]
    default_steers = [0, 40, -60, 120, -180, 100, -50, 400, -120, 80, -90, 110, 0, 0, 0, 0, 0, 0]
    lps = line_positions if line_positions is not None else default_lines
    sts = steers if steers is not None else default_steers

    rows: list[str] = []
    for idx, dist in enumerate(waypoints_mm):
        t_ms = idx * 200
        avg_e = _edges_for_mm(dist, config)
        e1 = max(0, avg_e + (wheel_bias_edges if idx > 0 else 0))
        e2 = max(0, avg_e - (wheel_bias_edges if idx > 0 else 0))
        light = 820 if idx == 0 else max(300, 780 - idx * 15)
        rows.append(f"{t_ms},{speeds[idx]},{e1},{e2},{lps[idx]},{sts[idx]},{light}")
    return rows


class TestParser(unittest.TestCase):
    def test_parses_bom_crlf_serial_noise_and_inline_cm_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "run_001.txt"
            content = (
                "\ufeffpicocom v3.1\r\n"
                "\x1b[32mTerminal ready\x1b[0m\r\n"
                "# manual_end_cm: -4.5\r\n"
                "# notes: fresh battery\r\n"
                "# port: /dev/ttyUSB0\r\n"
                "# captured_at: 2026-04-01 10:15:00\r\n"
                f"{CSV_HEADER}\r\n"
                "0,0,0,0,0,0,810\r\n"
                "100,1500,250,248,120,-80,790\r\n"
                "\r\n"
                "Thanks for using picocom\r\n"
            )
            path.write_bytes(content.encode("utf-8"))

            parsed, warning = parse_run_file(path)
            self.assertIsNone(warning)
            assert parsed is not None
            self.assertEqual(parsed.run_id, "run_001")
            self.assertEqual(len(parsed.samples), 2)
            self.assertEqual(parsed.samples[1].enc1, 250)
            self.assertEqual(parsed.samples[1].enc2, 248)
            self.assertEqual(parsed.samples[1].pd_steer, -80)
            self.assertAlmostEqual(parsed.metadata.manual_end_mm or 0.0, -45.0, places=6)
            self.assertEqual(parsed.metadata.notes, "fresh battery")
            self.assertEqual(parsed.metadata.port, "/dev/ttyUSB0")
            self.assertEqual(parsed.metadata.captured_at, "2026-04-01 10:15:00")

    def test_detects_no_log_data_and_missing_header(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            empty_dump = Path(tmp) / "run_empty.txt"
            empty_dump.write_text("no log data\r\n", encoding="utf-8")
            parsed, warning = parse_run_file(empty_dump)
            self.assertIsNone(parsed)
            assert warning is not None
            self.assertIn("no log data", warning.reason.lower())

            garbage = Path(tmp) / "notes.txt"
            garbage.write_text("just some unrelated text\n", encoding="utf-8")
            parsed2, warning2 = parse_run_file(garbage)
            self.assertIsNone(parsed2)
            self.assertIsNotNone(warning2)

    def test_manual_csv_precedence_natural_sort_and_ignored_files(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp)
            (runs_dir / "run_10.txt").write_text(
                f"# manual_end_mm: 50\n# notes: inline ten\n{CSV_HEADER}\n0,0,0,0,0,0,700\n",
                encoding="utf-8",
            )
            (runs_dir / "run_2.txt").write_text(
                f"# manual_end_mm: -20\n# notes: inline two\n{CSV_HEADER}\n0,0,0,0,0,0,700\n",
                encoding="utf-8",
            )
            (runs_dir / ".gitkeep").write_text("", encoding="utf-8")
            (runs_dir / "report.html").write_text("<html></html>", encoding="utf-8")
            (runs_dir / "exported_summary.csv").write_text(
                "run_id,status,sample_count\nrun_2,completed,10\n",
                encoding="utf-8",
            )
            (runs_dir / "manual.csv").write_text(
                "file,manual_end_mm,notes\n"
                "run_2.txt,-35,\n"
                "run_10,,override ten\n",
                encoding="utf-8",
            )

            runs, warnings = load_runs_dir(runs_dir)
            self.assertEqual(warnings, [])
            self.assertEqual([r.run_id for r in runs], ["run_2", "run_10"])
            self.assertAlmostEqual(runs[0].metadata.manual_end_mm or 0.0, -35.0)
            self.assertEqual(runs[0].metadata.notes, "inline two")
            self.assertAlmostEqual(runs[1].metadata.manual_end_mm or 0.0, 50.0)
            self.assertEqual(runs[1].metadata.notes, "override ten")

    def test_manual_csv_cm_column_and_init_manual_preserves_existing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp)
            (runs_dir / "run_001.txt").write_text(f"{CSV_HEADER}\n0,0,0,0,0,0,700\n", encoding="utf-8")
            (runs_dir / "run_002.txt").write_text(f"{CSV_HEADER}\n0,0,0,0,0,0,700\n", encoding="utf-8")
            (runs_dir / "manual.csv").write_text(
                "file,manual_end_mm,notes\nrun_001.txt,-18,measured tape\n",
                encoding="utf-8",
            )

            manual_path = write_manual_template(runs_dir)
            with manual_path.open("r", encoding="utf-8", newline="") as fh:
                rows = list(csv.DictReader(fh))
            self.assertEqual(len(rows), 2)
            self.assertEqual(rows[0], {"file": "run_001.txt", "manual_end_mm": "-18", "notes": "measured tape"})
            self.assertEqual(rows[1], {"file": "run_002.txt", "manual_end_mm": "", "notes": ""})

            (runs_dir / "manual.csv").write_text(
                "file,manual_end_cm,notes\nrun_002.txt,2.5,cm note\n",
                encoding="utf-8",
            )
            runs, warnings = load_runs_dir(runs_dir)
            self.assertEqual(warnings, [])
            run2 = next(r for r in runs if r.run_id == "run_002")
            self.assertAlmostEqual(run2.metadata.manual_end_mm or 0.0, 25.0)
            self.assertEqual(run2.metadata.notes, "cm note")


class TestMetricsAndFleet(unittest.TestCase):
    def test_exact_firmware_distance_and_derived_metrics(self) -> None:
        config = TrackConfig()
        mm_per_edge = 204.2 / 338.0
        e_drive_end = math.floor(9249.0 / mm_per_edge)
        e_coast_start = math.ceil(9350.0 / mm_per_edge)
        e_final = math.ceil(10100.0 / mm_per_edge)

        samples = (
            Sample(0, 0, 0, 0, 0, 0, 800),
            Sample(1000, 4000, 8000, 8000, 100, 200, 750),
            Sample(2000, 5000, e_drive_end, e_drive_end, -100, -400, 720),
            Sample(2200, 2000, e_coast_start + 2, e_coast_start - 2, 450, 0, 700),
            Sample(2500, 500, e_final + 5, e_final - 5, -100, 0, 690),
            Sample(2700, 0, e_final + 5, e_final - 5, -100, 0, 690),
        )
        run = ParsedRun(
            run_id="exact_run",
            path=Path("exact_run.txt"),
            samples=samples,
            metadata=RunMetadata(manual_end_mm=50.0, notes="tape +5cm"),
        )

        m = analyze_run(run, config)
        self.assertEqual(m.status, RunStatus.COMPLETED)
        self.assertEqual(
            [d.phase for d in m.derived_samples],
            [Phase.DRIVE, Phase.DRIVE, Phase.DRIVE, Phase.COAST, Phase.COAST, Phase.STOPPED],
        )

        expected_total = e_final * mm_per_edge
        expected_drive = e_drive_end * mm_per_edge
        self.assertAlmostEqual(m.total_distance_mm, expected_total, places=6)
        self.assertAlmostEqual(m.drive_distance_mm, expected_drive, places=6)
        self.assertAlmostEqual(m.coast_distance_mm, expected_total - expected_drive, places=6)
        self.assertAlmostEqual(m.robot_end_mm, expected_total - 10000.0, places=6)
        self.assertAlmostEqual(m.odometry_error_mm or 0.0, (expected_total - 10000.0) - 50.0, places=6)
        expected_slip = (expected_total - 10050.0) / 10050.0 * 100.0
        self.assertAlmostEqual(m.effective_slip_pct or 0.0, expected_slip, places=6)

        self.assertEqual(m.active_time_ms, 2500)
        self.assertEqual(m.logged_time_ms, 2700)
        self.assertEqual(m.drive_time_ms, 2000)
        self.assertEqual(m.coast_time_ms, 500)

        d3 = e_coast_start * mm_per_edge
        d4 = e_final * mm_per_edge
        expected_t10 = 2200.0 + ((10000.0 - d3) / (d4 - d3)) * 300.0
        self.assertAlmostEqual(m.finish_time_ms or 0.0, expected_t10, places=6)

        self.assertEqual(m.peak_speed_mm_s, 5000)
        self.assertEqual(m.peak_speed_t_ms, 2000)
        self.assertAlmostEqual(m.rise_time_90_ms or 0.0, 1500.0, places=6)
        self.assertAlmostEqual(m.peak_accel_m_s2, 4.0, places=6)
        self.assertAlmostEqual(m.coast_decel_m_s2 or 0.0, 10.0, places=6)

        expected_rms = math.sqrt((0 + 100**2 + 100**2 + 450**2 + 100**2) / 5.0)
        self.assertAlmostEqual(m.line_rms, expected_rms, places=6)
        self.assertAlmostEqual(m.line_mean_bias, 70.0, places=6)
        self.assertEqual(m.line_max_abs, 450)
        self.assertAlmostEqual(m.line_centered_pct, 80.0, places=6)
        self.assertAlmostEqual(m.line_coast_nudge_pct or 0.0, 50.0, places=6)

        self.assertAlmostEqual(m.steer_rms_pct, math.sqrt((0 + 400 + 1600) / 3.0), places=6)
        self.assertAlmostEqual(m.steer_max_pct, 40.0, places=6)
        self.assertAlmostEqual(m.steer_sat_pct, 100.0 / 3.0, places=6)
        self.assertAlmostEqual(m.steer_reversals_per_s, 0.5, places=6)

        self.assertAlmostEqual(m.wheel_diff_mm, 10 * mm_per_edge, places=6)
        self.assertEqual(m.light_start, 800)
        self.assertEqual(m.light_min, 690)
        self.assertEqual(m.light_max, 800)

    def test_aborted_and_truncated_status_classification(self) -> None:
        config = TrackConfig()
        aborted_run = ParsedRun(
            run_id="aborted",
            path=Path("aborted.txt"),
            samples=(
                Sample(0, 0, 0, 0, 0, 0, 700),
                Sample(100, 1200, 200, 200, 20, 10, 700),
                Sample(200, 0, 200, 200, 20, 0, 700),
            ),
        )
        m_abort = analyze_run(aborted_run, config)
        self.assertEqual(m_abort.status, RunStatus.ABORTED)
        self.assertIsNone(m_abort.finish_time_ms)
        self.assertIsNone(m_abort.line_coast_nudge_pct)

        truncated_samples = tuple(
            Sample(i * 100, 1000, i * 100, i * 100, 0, 0, 700)
            for i in range(config.log_max_samples)
        )
        truncated_run = ParsedRun(
            run_id="truncated",
            path=Path("truncated.txt"),
            samples=truncated_samples,
        )
        m_trunc = analyze_run(truncated_run, config)
        self.assertEqual(m_trunc.status, RunStatus.TRUNCATED)

    def test_fleet_summary_and_calibration_recommendation_precedence(self) -> None:
        config = TrackConfig()
        r1 = analyze_run(
            ParsedRun(
                run_id="r1",
                path=Path("r1.txt"),
                samples=tuple(
                    Sample(*map(int, row.split(","))) for row in _make_completed_rows(final_mm=10100.0)
                ),
                metadata=RunMetadata(manual_end_mm=80.0),
            ),
            config,
        )
        r2 = analyze_run(
            ParsedRun(
                run_id="r2",
                path=Path("r2.txt"),
                samples=tuple(
                    Sample(*map(int, row.split(","))) for row in _make_completed_rows(final_mm=10200.0)
                ),
                metadata=RunMetadata(manual_end_mm=120.0),
            ),
            config,
        )
        aborted = analyze_run(
            ParsedRun(
                run_id="r3",
                path=Path("r3.txt"),
                samples=(Sample(0, 0, 0, 0, 0, 0, 700), Sample(100, 500, 100, 100, 0, 0, 700)),
                metadata=RunMetadata(manual_end_mm=-9000.0),
            ),
            config,
        )

        fleet_manual = summarize_fleet([r1, r2, aborted], config)
        self.assertEqual(fleet_manual.completed_runs, 2)
        self.assertEqual(fleet_manual.aborted_runs, 1)
        self.assertEqual(fleet_manual.pool_basis, "completed")
        self.assertEqual(fleet_manual.recommendation_basis, "manual")
        self.assertEqual(fleet_manual.recommended_target_dist_mm, 9150)

        r1_no_man = analyze_run(
            ParsedRun(
                run_id="r1",
                path=Path("r1.txt"),
                samples=tuple(
                    Sample(*map(int, row.split(","))) for row in _make_completed_rows(final_mm=10100.0)
                ),
            ),
            config,
        )
        fleet_robot = summarize_fleet([r1_no_man], config)
        self.assertEqual(fleet_robot.recommendation_basis, "robot")
        self.assertEqual(
            fleet_robot.recommended_target_dist_mm,
            round(config.target_dist_mm - r1_no_man.robot_end_mm),
        )


class TestSerialCapture(unittest.TestCase):
    def test_state_machine_completes_on_idle_tick_and_ignores_preamble(self) -> None:
        stream = [
            None,
            "boot noise\r\n",
            f"{CSV_HEADER}\r\n",
            "0,0,0,0,0,0,810\r\n",
            "100,1200,200,200,15,-10,800\r\n",
            None,
            "trailing ignored line\r\n",
        ]
        result = extract_dump_from_lines(stream)
        self.assertEqual(result.state, CaptureState.COMPLETE)
        self.assertEqual(result.header, CSV_HEADER)
        self.assertEqual(len(result.rows), 2)
        self.assertEqual(result.rows[1], "100,1200,200,200,15,-10,800")

    def test_state_machine_handles_no_log_data_and_timeout(self) -> None:
        res_empty = extract_dump_from_lines([None, "no log data\r\n"])
        self.assertEqual(res_empty.state, CaptureState.NO_LOG_DATA)

        res_timeout = extract_dump_from_lines([None, "random noise", None])
        self.assertEqual(res_timeout.state, CaptureState.TIMEOUT)

    def test_next_run_path_and_save_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp)
            p1 = next_run_path(runs_dir)
            self.assertEqual(p1.name, "run_001.txt")
            save_captured_run(
                p1,
                CSV_HEADER,
                ["0,0,0,0,0,0,800", "100,900,150,150,20,-10,790"],
                RunMetadata(
                    manual_end_mm=-25.0,
                    notes="run one",
                    captured_at="2026-04-01 12:00:00",
                    port="COM3",
                ),
            )
            p2 = next_run_path(runs_dir)
            self.assertEqual(p2.name, "run_002.txt")

            parsed, warn = parse_run_file(p1)
            self.assertIsNone(warn)
            assert parsed is not None
            self.assertEqual(len(parsed.samples), 2)
            self.assertEqual(parsed.metadata.manual_end_mm, -25.0)
            self.assertEqual(parsed.metadata.notes, "run one")
            self.assertEqual(parsed.metadata.port, "COM3")


class TestReportAndCliEndToEnd(unittest.TestCase):
    def test_cli_analyze_init_manual_and_launcher_script(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp) / "runs"
            runs_dir.mkdir()
            (runs_dir / "run_001.txt").write_text(
                "\n".join([CSV_HEADER, *_make_completed_rows(final_mm=10040.0, wheel_bias_edges=3)]) + "\n",
                encoding="utf-8",
            )
            (runs_dir / "run_002.txt").write_text(
                "\n".join([CSV_HEADER, *_make_completed_rows(final_mm=9960.0, wheel_bias_edges=-2)]) + "\n",
                encoding="utf-8",
            )
            (runs_dir / "run_003_empty.txt").write_text("no log data\r\n", encoding="utf-8")

            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli_main(["init-manual", str(runs_dir)])
            self.assertEqual(rc, 0)
            manual_csv = runs_dir / "manual.csv"
            self.assertTrue(manual_csv.is_file())
            manual_csv.write_text(
                "file,manual_end_mm,notes\n"
                "run_001.txt,30,full charge\n"
                "run_002.txt,-45,second pass\n",
                encoding="utf-8",
            )

            out_html = Path(tmp) / "dashboard.html"
            out_csv = runs_dir / "summary.csv"
            buf2 = io.StringIO()
            with mock.patch("photofinish.cli.webbrowser.open") as mock_open, redirect_stdout(buf2):
                rc2 = cli_main([
                    "analyze",
                    str(runs_dir),
                    "--out",
                    str(out_html),
                    "--csv",
                    str(out_csv),
                ])
            self.assertEqual(rc2, 0)
            mock_open.assert_called_once_with(out_html.resolve().as_uri())
            terminal_out = buf2.getvalue()
            self.assertIn("run_001", terminal_out)
            self.assertIn("run_002", terminal_out)
            self.assertIn("Calibration hint", terminal_out)
            self.assertIn("run_003_empty.txt", terminal_out)

            with out_csv.open("r", encoding="utf-8", newline="") as fh:
                csv_rows = list(csv.DictReader(fh))
            self.assertEqual(len(csv_rows), 2)
            self.assertEqual(csv_rows[0]["run_id"], "run_001")
            self.assertEqual(csv_rows[0]["manual_end_mm"], "30.00")
            self.assertEqual(csv_rows[1]["notes"], "second pass")

            html_text = out_html.read_text(encoding="utf-8")
            self.assertNotIn("https://", html_text)
            self.assertNotIn("<script src=", html_text)
            self.assertNotIn("<link ", html_text)
            self.assertNotIn("http://", html_text.replace("http://www.w3.org/2000/svg", ""))
            self.assertIn("Copy LABSI HTML Table", html_text)
            self.assertIn("Download Summary CSV", html_text)
            self.assertIn("Start-Light Sensor", html_text)
            self.assertIn("TACHYON // PHOTOFINISH", html_text)
            self.assertNotIn("brand-emblem", html_text)
            self.assertIn("9.25M CUTOFF", html_text)
            self.assertIn("SERIES_STYLES", html_text)
            self.assertIn("hatch-zone-", html_text)
            self.assertIn("hatch-manual-", html_text)
            self.assertNotIn("#2563eb", html_text)
            self.assertNotIn("#ea580c", html_text)
            self.assertIn("run_001", html_text)
            self.assertIn("full charge", html_text)

            launcher = _TOOLS_DIR / "photofinish.py"
            proc = subprocess.run(
                [sys.executable, str(launcher), str(runs_dir), "--no-html"],
                cwd=tmp,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr)
            self.assertIn("run_001", proc.stdout)
            self.assertIn("Summary (2/2 completed", proc.stdout)

    def test_empty_directory_renders_graceful_html_and_terminal(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp)
            runs, warnings = load_runs_dir(runs_dir)
            summary = summarize_fleet([])
            term = format_terminal_report([], summary, warnings)
            self.assertIn("No valid runs found.", term)

            html_doc = render_html_report([], summary, warnings)
            self.assertIn("No telemetry runs found yet", html_doc)

            csv_path = write_summary_csv([], runs_dir / "empty_summary.csv")
            self.assertTrue(csv_path.is_file())

    def test_analyze_opens_report_by_default_and_respects_opt_out_flags(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp) / "runs"
            runs_dir.mkdir()
            (runs_dir / "run_001.txt").write_text(
                "\n".join([CSV_HEADER, *_make_completed_rows()]) + "\n",
                encoding="utf-8",
            )
            default_html = runs_dir / "report.html"

            with mock.patch("photofinish.cli.webbrowser.open") as mock_open, redirect_stdout(io.StringIO()):
                rc = cli_main(["analyze", str(runs_dir)])
            self.assertEqual(rc, 0)
            self.assertTrue(default_html.is_file())
            mock_open.assert_called_once_with(default_html.resolve().as_uri())

            with mock.patch("photofinish.cli.webbrowser.open") as mock_open, redirect_stdout(io.StringIO()):
                rc_open = cli_main(["analyze", str(runs_dir), "--open"])
            self.assertEqual(rc_open, 0)
            mock_open.assert_called_once_with(default_html.resolve().as_uri())

            default_html.unlink()
            with mock.patch("photofinish.cli.webbrowser.open") as mock_open, redirect_stdout(io.StringIO()):
                rc_no_open = cli_main(["analyze", str(runs_dir), "--no-open"])
            self.assertEqual(rc_no_open, 0)
            self.assertTrue(default_html.is_file())
            mock_open.assert_not_called()

            default_html.unlink()
            with mock.patch("photofinish.cli.webbrowser.open") as mock_open, redirect_stdout(io.StringIO()):
                rc_no_html = cli_main(["analyze", str(runs_dir), "--no-html"])
            self.assertEqual(rc_no_html, 0)
            self.assertFalse(default_html.exists())
            mock_open.assert_not_called()

    def test_capture_finishes_after_single_dump_and_rejects_loop(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp) / "runs"
            dump = CaptureResult(
                state=CaptureState.COMPLETE,
                header=CSV_HEADER,
                rows=tuple(_make_completed_rows()),
            )

            with (
                mock.patch("photofinish.cli.capture_from_port", return_value=dump) as mock_capture,
                mock.patch("photofinish.cli.webbrowser.open") as mock_open,
                redirect_stdout(io.StringIO()),
            ):
                rc = cli_main([
                    "capture",
                    "--port",
                    "/dev/ttyUSB0",
                    "--runs-dir",
                    str(runs_dir),
                    "--no-prompt",
                ])
            self.assertEqual(rc, 0)
            mock_capture.assert_called_once()
            self.assertTrue((runs_dir / "run_001.txt").is_file())
            mock_open.assert_not_called()

            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as ctx:
                cli_main(["capture", "--loop"])
            self.assertNotEqual(ctx.exception.code, 0)

    def test_capture_rebuild_opens_report_unless_no_open(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runs_dir = Path(tmp) / "runs"
            report_html = runs_dir / "report.html"
            dump = CaptureResult(
                state=CaptureState.COMPLETE,
                header=CSV_HEADER,
                rows=tuple(_make_completed_rows()),
            )

            with (
                mock.patch("photofinish.cli.capture_from_port", return_value=dump) as mock_capture,
                mock.patch("photofinish.cli.webbrowser.open") as mock_open,
                redirect_stdout(io.StringIO()),
            ):
                rc = cli_main([
                    "capture",
                    "--port",
                    "/dev/ttyUSB0",
                    "--runs-dir",
                    str(runs_dir),
                    "--no-prompt",
                    "--rebuild",
                ])
            self.assertEqual(rc, 0)
            mock_capture.assert_called_once()
            self.assertTrue(report_html.is_file())
            mock_open.assert_called_once_with(report_html.resolve().as_uri())

            report_html.unlink()
            with (
                mock.patch("photofinish.cli.capture_from_port", return_value=dump) as mock_capture2,
                mock.patch("photofinish.cli.webbrowser.open") as mock_open2,
                redirect_stdout(io.StringIO()),
            ):
                rc2 = cli_main([
                    "capture",
                    "--port",
                    "/dev/ttyUSB0",
                    "--runs-dir",
                    str(runs_dir),
                    "--no-prompt",
                    "--rebuild",
                    "--no-open",
                ])
            self.assertEqual(rc2, 0)
            mock_capture2.assert_called_once()
            self.assertTrue((runs_dir / "run_002.txt").is_file())
            self.assertTrue(report_html.is_file())
            mock_open2.assert_not_called()


if __name__ == "__main__":
    unittest.main()
