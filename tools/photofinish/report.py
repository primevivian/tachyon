from __future__ import annotations

import csv
import html
import json
from collections.abc import Sequence
from pathlib import Path

from photofinish.models import (
    FleetSummary,
    MetricStats,
    ParseWarning,
    RunMetrics,
    RunStatus,
    TrackConfig,
)

SUMMARY_CSV_COLUMNS = (
    "run_id",
    "status",
    "sample_count",
    "finish_time_ms",
    "active_time_ms",
    "logged_time_ms",
    "drive_time_ms",
    "coast_time_ms",
    "peak_speed_mm_s",
    "peak_speed_t_ms",
    "avg_speed_mm_s",
    "avg_drive_speed_mm_s",
    "rise_time_90_ms",
    "peak_accel_m_s2",
    "coast_decel_m_s2",
    "total_distance_mm",
    "drive_distance_mm",
    "coast_distance_mm",
    "robot_end_mm",
    "manual_end_mm",
    "odometry_error_mm",
    "effective_slip_pct",
    "line_rms",
    "line_mean_bias",
    "line_max_abs",
    "line_centered_pct",
    "line_coast_nudge_pct",
    "steer_rms_pct",
    "steer_max_pct",
    "steer_sat_pct",
    "steer_reversals_per_s",
    "wheel_diff_mm",
    "wheel_diff_pct",
    "final_enc1",
    "final_enc2",
    "light_start",
    "light_min",
    "light_max",
    "captured_at",
    "port",
    "notes",
)


def _fmt_opt(value: float | None, fmt: str, fallback: str = "-") -> str:
    if value is None:
        return fallback
    return format(value, fmt)


def _fmt_signed(value: float | None, decimals: int = 1, fallback: str = "-") -> str:
    if value is None:
        return fallback
    return f"{value:+.{decimals}f}"


def _fmt_stats(stats: MetricStats | None, scale: float = 1.0, decimals: int = 1, signed: bool = False) -> str:
    if stats is None:
        return "-"
    mean = stats.mean * scale
    stdev = stats.stdev * scale
    prefix = "+" if signed else ""
    if stats.count >= 2:
        return f"{mean:{prefix}.{decimals}f} +/- {stdev:.{decimals}f}"
    return f"{mean:{prefix}.{decimals}f}"


def _format_ascii_table(headers: Sequence[str], rows: Sequence[Sequence[str]], right_align: set[int]) -> str:
    widths = [len(h) for h in headers]
    for row in rows:
        for idx, cell in enumerate(row):
            widths[idx] = max(widths[idx], len(cell))

    def fmt_row(cells: Sequence[str]) -> str:
        parts = []
        for idx, cell in enumerate(cells):
            if idx in right_align:
                parts.append(cell.rjust(widths[idx]))
            else:
                parts.append(cell.ljust(widths[idx]))
        return " | ".join(parts)

    sep = "-+-".join("-" * w for w in widths)
    lines = [fmt_row(headers), sep]
    for row in rows:
        lines.append(fmt_row(row))
    return "\n".join(lines)


def format_terminal_report(
    runs: Sequence[RunMetrics],
    summary: FleetSummary,
    warnings: Sequence[ParseWarning],
    config: TrackConfig = TrackConfig(),
) -> str:
    lines: list[str] = []
    lines.append(
        f"Tachyon Photofinish | track={config.track_length_mm} mm | "
        f"target={config.target_dist_mm} mm | wheel={config.wheel_circ_mm:.1f} mm / {config.wheel_cpr} CPR"
    )
    lines.append("=" * 96)

    if runs:
        headers = [
            "Run",
            "Status",
            "10m (s)",
            "Peak (m/s)",
            "Dist (mm)",
            "Coast (mm)",
            "Robot (mm)",
            "Manual (mm)",
            "OdoErr (mm)",
            "Line RMS",
            "WheelDiff",
        ]
        rows: list[list[str]] = []
        for r in runs:
            rows.append(
                [
                    r.run_id,
                    r.status.value.upper(),
                    _fmt_opt(r.finish_time_ms / 1000.0 if r.finish_time_ms is not None else None, ".3f"),
                    f"{r.peak_speed_mm_s / 1000.0:.2f}",
                    f"{r.total_distance_mm:.0f}",
                    f"{r.coast_distance_mm:.0f}",
                    _fmt_signed(r.robot_end_mm, 0),
                    _fmt_signed(r.manual_end_mm, 0),
                    _fmt_signed(r.odometry_error_mm, 0),
                    f"{r.line_rms:.0f}",
                    f"{r.wheel_diff_mm:+.1f} mm",
                ]
            )
        lines.append(_format_ascii_table(headers, rows, right_align={2, 3, 4, 5, 6, 7, 8, 9, 10}))
    else:
        lines.append("No valid runs found.")

    lines.append("")
    lines.append(
        f"Summary ({summary.completed_runs}/{summary.total_runs} completed, "
        f"{summary.aborted_runs} aborted, {summary.truncated_runs} truncated; pool={summary.pool_basis})"
    )
    if summary.total_runs > 0:
        lines.append(
            f"  10 m time (s):     {_fmt_stats(summary.finish_time_ms, scale=0.001, decimals=3)}"
        )
        lines.append(
            f"  Peak speed (m/s):  {_fmt_stats(summary.peak_speed_mm_s, scale=0.001, decimals=2)}"
        )
        lines.append(
            f"  Coast dist (mm):   {_fmt_stats(summary.coast_distance_mm, decimals=0)}"
        )
        lines.append(
            f"  Robot end (mm):    {_fmt_stats(summary.robot_end_mm, decimals=1, signed=True)}"
        )
        if summary.manual_end_mm is not None:
            lines.append(
                f"  Manual end (mm):   {_fmt_stats(summary.manual_end_mm, decimals=1, signed=True)}"
            )
            lines.append(
                f"  Odometry err (mm): {_fmt_stats(summary.odometry_error_mm, decimals=1, signed=True)}"
            )
        lines.append(
            f"  Line RMS:          {_fmt_stats(summary.line_rms, decimals=1)}"
        )
        if summary.recommended_target_dist_mm is not None:
            delta = summary.recommended_target_dist_mm - config.target_dist_mm
            lines.append(
                f"  Calibration hint:  TARGET_DIST_MM {config.target_dist_mm} -> "
                f"{summary.recommended_target_dist_mm} mm ({delta:+d} mm, basis={summary.recommendation_basis})"
            )

    if warnings:
        lines.append("")
        lines.append(f"Warnings ({len(warnings)}):")
        for warn in warnings:
            lines.append(f"  - {warn.path.name}: {warn.reason}")

    return "\n".join(lines)


def _csv_val(value: float | int | str | None, decimals: int = 3) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.{decimals}f}"
    return str(value)


def write_summary_csv(runs: Sequence[RunMetrics], path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh, lineterminator="\n")
        writer.writerow(SUMMARY_CSV_COLUMNS)
        for r in runs:
            writer.writerow(
                [
                    r.run_id,
                    r.status.value,
                    r.sample_count,
                    _csv_val(r.finish_time_ms, 2),
                    r.active_time_ms,
                    r.logged_time_ms,
                    r.drive_time_ms,
                    r.coast_time_ms,
                    r.peak_speed_mm_s,
                    r.peak_speed_t_ms,
                    _csv_val(r.avg_speed_mm_s, 2),
                    _csv_val(r.avg_drive_speed_mm_s, 2),
                    _csv_val(r.rise_time_90_ms, 2),
                    _csv_val(r.peak_accel_m_s2, 3),
                    _csv_val(r.coast_decel_m_s2, 3),
                    _csv_val(r.total_distance_mm, 2),
                    _csv_val(r.drive_distance_mm, 2),
                    _csv_val(r.coast_distance_mm, 2),
                    _csv_val(r.robot_end_mm, 2),
                    _csv_val(r.manual_end_mm, 2),
                    _csv_val(r.odometry_error_mm, 2),
                    _csv_val(r.effective_slip_pct, 3),
                    _csv_val(r.line_rms, 2),
                    _csv_val(r.line_mean_bias, 2),
                    r.line_max_abs,
                    _csv_val(r.line_centered_pct, 2),
                    _csv_val(r.line_coast_nudge_pct, 2),
                    _csv_val(r.steer_rms_pct, 2),
                    _csv_val(r.steer_max_pct, 2),
                    _csv_val(r.steer_sat_pct, 2),
                    _csv_val(r.steer_reversals_per_s, 2),
                    _csv_val(r.wheel_diff_mm, 2),
                    _csv_val(r.wheel_diff_pct, 3),
                    r.final_enc1,
                    r.final_enc2,
                    r.light_start,
                    r.light_min,
                    r.light_max,
                    r.metadata.captured_at,
                    r.metadata.port,
                    r.metadata.notes,
                ]
            )
    return path


def _stats_to_dict(stats: MetricStats | None) -> dict[str, float | int] | None:
    if stats is None:
        return None
    return {
        "count": stats.count,
        "mean": round(stats.mean, 4),
        "stdev": round(stats.stdev, 4),
        "min": round(stats.min_val, 4),
        "max": round(stats.max_val, 4),
    }


def _build_report_payload(
    runs: Sequence[RunMetrics],
    summary: FleetSummary,
    warnings: Sequence[ParseWarning],
    config: TrackConfig,
) -> dict[str, object]:
    run_items: list[dict[str, object]] = []
    for r in runs:
        samples_payload = [
            {
                "t": d.sample.t_ms,
                "v": d.sample.speed_mm_s,
                "d": round(d.dist_mm, 2),
                "wd": round(d.wheel_diff_mm, 2),
                "lp": d.sample.line_pos,
                "st": round(d.sample.pd_steer / 10.0, 2),
                "lt": d.sample.light,
                "ph": d.phase.value,
            }
            for d in r.derived_samples
        ]
        run_items.append(
            {
                "run_id": r.run_id,
                "file": r.path.name,
                "status": r.status.value,
                "sample_count": r.sample_count,
                "total_distance_mm": round(r.total_distance_mm, 2),
                "drive_distance_mm": round(r.drive_distance_mm, 2),
                "coast_distance_mm": round(r.coast_distance_mm, 2),
                "robot_end_mm": round(r.robot_end_mm, 2),
                "manual_end_mm": round(r.manual_end_mm, 2) if r.manual_end_mm is not None else None,
                "odometry_error_mm": (
                    round(r.odometry_error_mm, 2) if r.odometry_error_mm is not None else None
                ),
                "effective_slip_pct": (
                    round(r.effective_slip_pct, 3) if r.effective_slip_pct is not None else None
                ),
                "active_time_ms": r.active_time_ms,
                "logged_time_ms": r.logged_time_ms,
                "drive_time_ms": r.drive_time_ms,
                "coast_time_ms": r.coast_time_ms,
                "finish_time_ms": round(r.finish_time_ms, 2) if r.finish_time_ms is not None else None,
                "peak_speed_mm_s": r.peak_speed_mm_s,
                "peak_speed_t_ms": r.peak_speed_t_ms,
                "avg_speed_mm_s": round(r.avg_speed_mm_s, 2),
                "avg_drive_speed_mm_s": round(r.avg_drive_speed_mm_s, 2),
                "rise_time_90_ms": round(r.rise_time_90_ms, 2) if r.rise_time_90_ms is not None else None,
                "peak_accel_m_s2": round(r.peak_accel_m_s2, 3),
                "coast_decel_m_s2": (
                    round(r.coast_decel_m_s2, 3) if r.coast_decel_m_s2 is not None else None
                ),
                "line_rms": round(r.line_rms, 2),
                "line_mean_bias": round(r.line_mean_bias, 2),
                "line_max_abs": r.line_max_abs,
                "line_centered_pct": round(r.line_centered_pct, 2),
                "line_coast_nudge_pct": (
                    round(r.line_coast_nudge_pct, 2) if r.line_coast_nudge_pct is not None else None
                ),
                "steer_rms_pct": round(r.steer_rms_pct, 2),
                "steer_max_pct": round(r.steer_max_pct, 2),
                "steer_sat_pct": round(r.steer_sat_pct, 2),
                "steer_reversals_per_s": round(r.steer_reversals_per_s, 2),
                "wheel_diff_mm": round(r.wheel_diff_mm, 2),
                "wheel_diff_pct": round(r.wheel_diff_pct, 3),
                "final_enc1": r.final_enc1,
                "final_enc2": r.final_enc2,
                "light_start": r.light_start,
                "light_min": r.light_min,
                "light_max": r.light_max,
                "notes": r.metadata.notes,
                "captured_at": r.metadata.captured_at,
                "port": r.metadata.port,
                "samples": samples_payload,
            }
        )

    best_finish_run: dict[str, object] | None = None
    finished = [r for r in runs if r.status is RunStatus.COMPLETED and r.finish_time_ms is not None]
    if not finished:
        finished = [r for r in runs if r.finish_time_ms is not None]
    if finished:
        fastest = min(finished, key=lambda r: r.finish_time_ms if r.finish_time_ms is not None else 1e18)
        best_finish_run = {
            "run_id": fastest.run_id,
            "finish_time_ms": round(fastest.finish_time_ms, 2) if fastest.finish_time_ms is not None else None,
        }

    return {
        "config": {
            "track_length_mm": config.track_length_mm,
            "target_dist_mm": config.target_dist_mm,
            "wheel_circ_mm": round(config.wheel_circ_mm, 2),
            "wheel_cpr": config.wheel_cpr,
            "coast_drift_thresh": config.coast_drift_thresh,
            "line_centered_thresh": config.line_centered_thresh,
            "steer_max_pct": round(config.steer_max / 10.0, 1),
            "log_max_samples": config.log_max_samples,
            "log_period_ms": config.log_period_ms,
        },
        "summary": {
            "total_runs": summary.total_runs,
            "completed_runs": summary.completed_runs,
            "aborted_runs": summary.aborted_runs,
            "truncated_runs": summary.truncated_runs,
            "pool_basis": summary.pool_basis,
            "best_finish": best_finish_run,
            "finish_time_ms": _stats_to_dict(summary.finish_time_ms),
            "active_time_ms": _stats_to_dict(summary.active_time_ms),
            "peak_speed_mm_s": _stats_to_dict(summary.peak_speed_mm_s),
            "avg_speed_mm_s": _stats_to_dict(summary.avg_speed_mm_s),
            "total_distance_mm": _stats_to_dict(summary.total_distance_mm),
            "coast_distance_mm": _stats_to_dict(summary.coast_distance_mm),
            "robot_end_mm": _stats_to_dict(summary.robot_end_mm),
            "manual_end_mm": _stats_to_dict(summary.manual_end_mm),
            "odometry_error_mm": _stats_to_dict(summary.odometry_error_mm),
            "line_rms": _stats_to_dict(summary.line_rms),
            "wheel_diff_mm": _stats_to_dict(summary.wheel_diff_mm),
            "recommended_target_dist_mm": summary.recommended_target_dist_mm,
            "recommendation_basis": summary.recommendation_basis,
        },
        "warnings": [{"file": w.path.name, "reason": w.reason} for w in warnings],
        "runs": run_items,
    }


def render_html_report(
    runs: Sequence[RunMetrics],
    summary: FleetSummary,
    warnings: Sequence[ParseWarning],
    config: TrackConfig = TrackConfig(),
    title: str = "Tachyon Photofinish",
) -> str:
    payload = _build_report_payload(runs, summary, warnings, config)
    payload_json = json.dumps(payload, separators=(",", ":")).replace("</", "<\\/")
    safe_title = html.escape(title)
    display_title = html.escape(
        title.upper().replace(" ", " // ", 1) if "//" not in title else title.upper()
    )
    badge = (
        f"{config.track_length_mm / 1000:.1f}M TRACK // "
        f"{config.target_dist_mm / 1000:.2f}M CUTOFF // "
        f"{config.wheel_circ_mm:.1f}MM / {config.wheel_cpr} CPR"
    )

    return (
        _HTML_TEMPLATE.replace("__TITLE__", safe_title)
        .replace("__DISPLAY_TITLE__", display_title)
        .replace("__BADGE__", html.escape(badge))
        .replace("__PAYLOAD_JSON__", payload_json)
    )


_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
:root {
  --canvas: #d8dad8;
  --surface: #f6f7f6;
  --surface-alt: #eff1ef;
  --surface-hover: #e8ebe8;
  --surface-sel: #dfe3e0;
  --ink: #141617;
  --ink-2: #3a3e40;
  --muted: #5c6164;
  --border: #2b2e30;
  --grid: #c5c9c7;
  --rule: #d4d7d5;
  --inv-bg: #141617;
  --inv-fg: #f3f4f2;
  --inv-muted: #a6acb0;
  --mono: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono", monospace;
  --sans: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
}
* { box-sizing: border-box; }
body {
  margin: 0;
  background-color: var(--canvas);
  background-image:
    linear-gradient(to right, rgba(24, 26, 27, 0.045) 1px, transparent 1px),
    linear-gradient(to bottom, rgba(24, 26, 27, 0.045) 1px, transparent 1px);
  background-size: 24px 24px;
  color: var(--ink);
  font-family: var(--sans);
  font-size: 13px;
  line-height: 1.45;
  font-variant-numeric: tabular-nums;
}
.topbar {
  background: var(--inv-bg);
  color: var(--inv-fg);
  padding: 14px 24px;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 14px;
  border-bottom: 2px solid var(--ink);
  position: relative;
}
.topbar::after {
  content: "";
  position: absolute;
  left: 0;
  right: 0;
  bottom: -6px;
  height: 4px;
  background: repeating-linear-gradient(
    -45deg,
    #141617,
    #141617 5px,
    transparent 5px,
    transparent 10px
  );
  pointer-events: none;
}
.topbar-left {
  display: flex;
  align-items: center;
  gap: 14px;
  min-width: 0;
}
.brand-emblem {
  flex-shrink: 0;
  display: block;
}
.topbar-title {
  display: flex;
  flex-direction: column;
  gap: 5px;
  min-width: 0;
}
.topbar h1 {
  margin: 0;
  font-family: var(--mono);
  font-size: 18px;
  font-weight: 800;
  letter-spacing: 0.14em;
  text-transform: uppercase;
  line-height: 1.1;
  color: var(--inv-fg);
}
.topbar-spec {
  display: inline-flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 8px;
  background: #222628;
  border: 1px solid #484e52;
  padding: 3px 10px 3px 8px;
  clip-path: polygon(0 0, calc(100% - 8px) 0, 100% 8px, 100% 100%, 0 100%);
}
.spec-chevrons {
  display: block;
  flex-shrink: 0;
}
.topbar-badge {
  font-family: var(--mono);
  font-size: 10.5px;
  font-weight: 700;
  letter-spacing: 0.08em;
  color: #d6dad8;
  text-transform: uppercase;
}
.topbar-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  align-items: center;
}
.btn {
  appearance: none;
  border: 1px solid #9aa0a4;
  background: var(--inv-bg);
  color: var(--inv-fg);
  padding: 8px 14px;
  border-radius: 0;
  font-family: var(--mono);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  cursor: pointer;
  transition: background 0.12s ease, color 0.12s ease, border-color 0.12s ease;
}
.btn:hover {
  background: #282c2f;
  border-color: var(--inv-fg);
}
.btn-primary {
  background: var(--inv-fg);
  color: var(--ink);
  border: 1px solid var(--inv-fg);
  clip-path: polygon(7px 0, 100% 0, 100% calc(100% - 7px), calc(100% - 7px) 100%, 0 100%, 0 7px);
  padding: 8px 16px;
}
.btn-primary:hover {
  background: #d8dad8;
  border-color: #d8dad8;
  color: var(--ink);
}
.btn-light {
  appearance: none;
  background: var(--surface-alt);
  color: var(--ink);
  border: 1px solid var(--border);
  border-radius: 0;
  padding: 5px 10px;
  font-family: var(--mono);
  font-size: 10.5px;
  font-weight: 700;
  letter-spacing: 0.07em;
  text-transform: uppercase;
  cursor: pointer;
  transition: background 0.12s ease, color 0.12s ease;
}
.btn-light:hover {
  background: var(--surface-hover);
}
.btn-light.active {
  background: var(--inv-bg);
  color: var(--inv-fg);
  border-color: var(--inv-bg);
}
.container {
  max-width: 1460px;
  margin: 0 auto;
  padding: 24px 24px 52px;
  display: flex;
  flex-direction: column;
  gap: 20px;
}
.frame {
  position: relative;
}
.frame::after {
  content: "";
  position: absolute;
  inset: -4px;
  pointer-events: none;
  background:
    linear-gradient(#141617, #141617) left top / 8px 2px no-repeat,
    linear-gradient(#141617, #141617) left top / 2px 8px no-repeat,
    linear-gradient(#141617, #141617) right top / 8px 2px no-repeat,
    linear-gradient(#141617, #141617) right top / 2px 8px no-repeat,
    linear-gradient(#141617, #141617) left bottom / 8px 2px no-repeat,
    linear-gradient(#141617, #141617) left bottom / 2px 8px no-repeat,
    linear-gradient(#141617, #141617) right bottom / 8px 2px no-repeat,
    linear-gradient(#141617, #141617) right bottom / 2px 8px no-repeat;
}
.card {
  background: var(--surface);
  border: 1px solid var(--border);
  border-radius: 0;
  box-shadow: none;
}
.card-header {
  background: var(--surface-alt);
  padding: 10px 14px;
  border-bottom: 1px solid var(--border);
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
}
.card-header h2,
.card-header h3 {
  margin: 0;
  font-family: var(--mono);
  font-size: 11px;
  font-weight: 800;
  letter-spacing: 0.09em;
  text-transform: uppercase;
  color: var(--ink);
  display: inline-flex;
  align-items: center;
  gap: 8px;
}
.card-body { padding: 14px; }
.warnings-banner {
  background: var(--surface);
  color: var(--ink);
  border: 1px solid var(--border);
  border-left: 6px solid var(--ink);
  padding: 11px 14px;
  font-size: 12.5px;
}
.warnings-title {
  font-family: var(--mono);
  font-size: 11px;
  font-weight: 800;
  letter-spacing: 0.09em;
  text-transform: uppercase;
}
.warnings-banner ul {
  margin: 6px 0 0 18px;
  padding: 0;
  font-family: var(--mono);
  font-size: 12px;
}
.kpi-strip {
  display: grid;
  grid-template-columns: repeat(5, minmax(0, 1fr));
  background: var(--surface);
  border: 1px solid var(--border);
}
@media (max-width: 1080px) {
  .kpi-strip { grid-template-columns: repeat(2, minmax(0, 1fr)); }
}
@media (max-width: 600px) {
  .kpi-strip { grid-template-columns: 1fr; }
}
.kpi-cell {
  padding: 12px 14px;
  border-right: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  justify-content: space-between;
  min-width: 0;
}
.kpi-cell:last-child { border-right: none; }
@media (max-width: 1080px) {
  .kpi-cell { border-bottom: 1px solid var(--border); }
}
.kpi-label {
  font-family: var(--mono);
  font-size: 10px;
  font-weight: 800;
  letter-spacing: 0.09em;
  text-transform: uppercase;
  color: var(--muted);
  border-bottom: 1px solid var(--rule);
  padding-bottom: 5px;
}
.kpi-value {
  margin-top: 8px;
  font-family: var(--mono);
  font-size: 21px;
  font-weight: 800;
  letter-spacing: -0.02em;
  color: var(--ink);
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.kpi-sub {
  margin-top: 6px;
  font-family: var(--mono);
  font-size: 11px;
  color: var(--ink-2);
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
}
.delta-badge {
  display: inline-block;
  background: var(--inv-bg);
  color: var(--inv-fg);
  padding: 1px 6px;
  font-family: var(--mono);
  font-size: 10px;
  font-weight: 800;
  letter-spacing: 0.05em;
  text-transform: uppercase;
}
.controls-bar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
}
.toolbar-label {
  font-family: var(--mono);
  font-size: 11px;
  font-weight: 800;
  letter-spacing: 0.09em;
  text-transform: uppercase;
  color: var(--ink);
  margin-right: 4px;
}
.input-search {
  border: 1px solid var(--border);
  border-radius: 0;
  background: var(--surface);
  color: var(--ink);
  padding: 5px 9px;
  font-family: var(--mono);
  font-size: 11.5px;
  min-width: 190px;
}
.input-search:focus {
  outline: 2px solid var(--ink);
  outline-offset: -2px;
}
.table-wrap { overflow-x: auto; }
table.runs-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 12.5px;
  font-variant-numeric: tabular-nums;
}
table.runs-table th,
table.runs-table td {
  padding: 8px 10px;
  border-bottom: 1px solid var(--grid);
  white-space: nowrap;
}
table.runs-table th {
  text-align: left;
  background: var(--surface-alt);
  color: var(--ink-2);
  font-family: var(--mono);
  font-size: 10.5px;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  font-weight: 800;
  border-bottom: 1.5px solid var(--border);
  cursor: pointer;
  user-select: none;
}
table.runs-table th.num,
table.runs-table td.num {
  text-align: right;
  font-family: var(--mono);
}
table.runs-table th:first-child { cursor: default; text-align: center; }
table.runs-table td:first-child {
  text-align: center;
  border-left: 3px solid transparent;
}
table.runs-table tbody tr { cursor: pointer; }
table.runs-table tbody tr:hover { background: var(--surface-hover); }
table.runs-table tbody tr.selected { background: var(--surface-sel); }
table.runs-table tbody tr.selected td:first-child {
  border-left: 3px solid var(--ink);
}
.run-toggle {
  accent-color: var(--ink);
  cursor: pointer;
  width: 13px;
  height: 13px;
  vertical-align: middle;
}
.run-cell {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  font-family: var(--mono);
  font-weight: 700;
}
.series-swatch {
  display: inline-block;
  vertical-align: middle;
  flex-shrink: 0;
}
.badge {
  display: inline-block;
  padding: 2px 6px;
  border-radius: 0;
  font-family: var(--mono);
  font-size: 10px;
  font-weight: 800;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  line-height: 1.25;
}
.badge-completed {
  background: var(--inv-bg);
  color: var(--inv-fg);
  border: 1px solid var(--inv-bg);
}
.badge-aborted {
  background: repeating-linear-gradient(
    -45deg,
    #f6f7f6,
    #f6f7f6 4px,
    #d4d8d6 4px,
    #d4d8d6 6px
  );
  color: var(--ink);
  border: 1px solid var(--ink);
}
.badge-truncated {
  background: var(--surface);
  color: var(--ink);
  border: 1px dashed var(--ink);
}
.badge-truncated::before {
  content: "[!] ";
  font-weight: 800;
}
.notes-cell {
  max-width: 240px;
  overflow: hidden;
  text-overflow: ellipsis;
  color: var(--muted);
  font-family: var(--mono);
  font-size: 11.5px;
}
.charts-toolbar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 10px 14px;
  background: var(--surface);
  border: 1px solid var(--border);
}
.legend-list {
  display: flex;
  flex-wrap: wrap;
  gap: 12px;
  align-items: center;
}
.legend-item {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-family: var(--mono);
  font-size: 11px;
  font-weight: 700;
  color: var(--ink);
  padding: 2px 6px;
  border: 1px solid var(--rule);
  background: var(--surface-alt);
}
.legend-item.selected {
  border-color: var(--ink);
  background: var(--surface-sel);
}
.charts-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(560px, 1fr));
  gap: 20px;
}
@media (max-width: 640px) {
  .charts-grid { grid-template-columns: 1fr; }
}
.chart-wrap {
  position: relative;
  padding: 10px 12px 12px;
  background: var(--surface);
}
.chart-svg {
  width: 100%;
  height: auto;
  display: block;
}
.tooltip {
  position: fixed;
  pointer-events: none;
  z-index: 50;
  background: var(--inv-bg);
  color: var(--inv-fg);
  padding: 8px 10px;
  border: 1px solid #5c6164;
  border-radius: 0;
  font-family: var(--mono);
  font-size: 11.5px;
  max-width: 340px;
  display: none;
}
.tooltip-title {
  font-weight: 800;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  margin-bottom: 5px;
  color: var(--inv-fg);
  border-bottom: 1px solid #484e52;
  padding-bottom: 4px;
}
.tooltip-row {
  display: flex;
  justify-content: space-between;
  align-items: center;
  gap: 14px;
  padding: 2px 0;
}
.tooltip-run {
  display: inline-flex;
  align-items: center;
  gap: 6px;
}
.inspector-grid {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 12px;
}
@media (max-width: 1120px) {
  .inspector-grid { grid-template-columns: repeat(2, minmax(0, 1fr)); }
}
@media (max-width: 640px) {
  .inspector-grid { grid-template-columns: 1fr; }
}
.inspector-group {
  background: var(--surface-alt);
  border: 1px solid var(--border);
  border-radius: 0;
  padding: 0;
}
.inspector-group h4 {
  margin: 0;
  padding: 7px 11px;
  background: var(--inv-bg);
  color: var(--inv-fg);
  font-family: var(--mono);
  font-size: 10px;
  font-weight: 800;
  letter-spacing: 0.09em;
  text-transform: uppercase;
}
.inspector-rows {
  padding: 6px 11px 8px;
}
.kv-row {
  display: flex;
  justify-content: space-between;
  gap: 10px;
  padding: 4px 0;
  border-bottom: 1px solid var(--rule);
  font-size: 12px;
}
.kv-row:last-child { border-bottom: none; }
.kv-key {
  color: var(--muted);
  font-family: var(--mono);
  font-size: 11px;
  white-space: nowrap;
  flex-shrink: 0;
}
.kv-val {
  font-family: var(--mono);
  font-weight: 700;
  color: var(--ink);
  text-align: right;
  font-variant-numeric: tabular-nums;
}
details.card summary {
  background: var(--surface-alt);
  padding: 10px 14px;
  font-family: var(--mono);
  font-weight: 800;
  font-size: 11px;
  letter-spacing: 0.09em;
  text-transform: uppercase;
  cursor: pointer;
  list-style: none;
  display: flex;
  align-items: center;
  justify-content: space-between;
  border-bottom: 1px solid transparent;
}
details.card[open] summary {
  border-bottom: 1px solid var(--border);
}
details.card summary::-webkit-details-marker { display: none; }
details.card summary .summary-label::before {
  content: "▸ ";
  display: inline-block;
  color: var(--ink);
  margin-right: 4px;
}
details.card[open] summary .summary-label::before {
  content: "▾ ";
}
.empty-state {
  text-align: center;
  padding: 48px 24px;
}
.empty-state h2 {
  margin: 0 0 8px;
  font-family: var(--mono);
  font-size: 16px;
  letter-spacing: 0.08em;
  text-transform: uppercase;
}
.empty-state p {
  color: var(--ink-2);
  max-width: 560px;
  margin: 0 auto 14px;
}
.empty-state pre {
  display: inline-block;
  text-align: left;
  background: var(--inv-bg);
  color: var(--inv-fg);
  padding: 12px 16px;
  border: 1px solid var(--border);
  border-radius: 0;
  font-family: var(--mono);
  font-size: 12px;
  overflow-x: auto;
}
.toast {
  position: fixed;
  right: 20px;
  bottom: 20px;
  background: var(--inv-bg);
  color: var(--inv-fg);
  border: 1px solid #5c6164;
  padding: 9px 14px;
  border-radius: 0;
  font-family: var(--mono);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  opacity: 0;
  transform: translateY(8px);
  transition: opacity 0.16s ease, transform 0.16s ease;
  pointer-events: none;
  z-index: 60;
}
.toast.show { opacity: 1; transform: translateY(0); }
</style>
</head>
<body>
<header class="topbar">
  <div class="topbar-left">
    <svg class="brand-emblem" width="68" height="40" viewBox="0 0 68 40" aria-hidden="true">
      <polygon points="2,6 28,6 20,16 2,16" fill="#f3f4f2"/>
      <polygon points="2,20 22,20 14,34 2,34" fill="#8e9498"/>
      <polygon points="32,6 40,6 24,34 18,34" fill="#f3f4f2"/>
      <rect x="42" y="6" width="24" height="12" fill="none" stroke="#f3f4f2" stroke-width="1.5"/>
      <circle cx="48" cy="12" r="2.6" fill="#f3f4f2"/>
      <circle cx="54" cy="12" r="2.6" fill="#f3f4f2"/>
      <circle cx="60" cy="12" r="2.6" fill="none" stroke="#f3f4f2" stroke-width="1.4"/>
      <line x1="42" y1="23" x2="66" y2="23" stroke="#8e9498" stroke-width="1.2"/>
      <polygon points="42,27 48,27 45,34 39,34" fill="#f3f4f2"/>
      <polygon points="51,27 57,27 54,34 48,34" fill="#8e9498"/>
      <polygon points="60,27 66,27 63,34 57,34" fill="#5c6164"/>
    </svg>
    <div class="topbar-title">
      <h1>__DISPLAY_TITLE__</h1>
      <div class="topbar-spec">
        <svg class="spec-chevrons" width="34" height="10" viewBox="0 0 34 10" aria-hidden="true">
          <polygon points="4,0 9,0 5,10 0,10" fill="#f3f4f2"/>
          <polygon points="12,0 17,0 13,10 8,10" fill="#b4bab8"/>
          <polygon points="20,0 25,0 21,10 16,10" fill="#7d8386"/>
          <polygon points="28,0 33,0 29,10 24,10" fill="#4f5457"/>
        </svg>
        <div class="topbar-badge">__BADGE__</div>
      </div>
    </div>
  </div>
  <div class="topbar-actions" id="header-actions">
    <button type="button" class="btn btn-primary" id="btn-copy-labsi">Copy LABSI HTML Table</button>
    <button type="button" class="btn" id="btn-download-csv">Download Summary CSV</button>
  </div>
</header>

<main class="container" id="app"></main>
<div class="tooltip" id="tooltip"></div>
<div class="toast" id="toast"></div>

<script id="photofinish-data" type="application/json">__PAYLOAD_JSON__</script>
<script>
(function() {
  "use strict";

  var DATA = JSON.parse(document.getElementById("photofinish-data").textContent);
  var SERIES_STYLES = [
    { stroke: "#111314", darkStroke: "#f3f4f2", dash: "",             marker: "circle-fill"  },
    { stroke: "#3c4043", darkStroke: "#d0d4d2", dash: "8 4",          marker: "square-open"  },
    { stroke: "#111314", darkStroke: "#f3f4f2", dash: "2.5 3",        marker: "tri-fill"     },
    { stroke: "#52575b", darkStroke: "#bcc1bf", dash: "9 3 2 3",      marker: "diamond-open" },
    { stroke: "#25282a", darkStroke: "#e2e5e3", dash: "10 3 2 2 2 3", marker: "cross"        },
    { stroke: "#6a7074", darkStroke: "#aeb4b1", dash: "",             marker: "circle-open"  },
    { stroke: "#25282a", darkStroke: "#e2e5e3", dash: "5 3",          marker: "square-fill"  },
    { stroke: "#4a4f53", darkStroke: "#c6cac8", dash: "12 4",         marker: "tri-open"     },
    { stroke: "#111314", darkStroke: "#f3f4f2", dash: "6 2 2 2",      marker: "diamond-fill" },
    { stroke: "#5c6164", darkStroke: "#b6bcba", dash: "3 2.5",        marker: "plus"         }
  ];

  var state = {
    xMode: "dist",
    statusFilter: "all",
    search: "",
    sortKey: "run_id",
    sortDir: 1,
    visibleIds: new Set(DATA.runs.map(function(r) { return r.run_id; })),
    selectedId: DATA.runs.length ? DATA.runs[0].run_id : null
  };

  var styleMap = {};
  DATA.runs.forEach(function(r, idx) {
    styleMap[r.run_id] = SERIES_STYLES[idx % SERIES_STYLES.length];
  });

  var tooltipEl = document.getElementById("tooltip");
  var toastEl = document.getElementById("toast");
  var toastTimer = null;

  function showToast(msg) {
    toastEl.textContent = msg;
    toastEl.classList.add("show");
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(function() { toastEl.classList.remove("show"); }, 2600);
  }

  function escHtml(text) {
    return String(text == null ? "" : text)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function fmtNum(val, dec, signed) {
    if (val === null || val === undefined || Number.isNaN(val)) return "-";
    var num = Number(val);
    var prefix = signed && num > 0 ? "+" : "";
    return prefix + num.toFixed(dec);
  }

  function fmtStats(st, scale, dec, signed) {
    if (!st) return "-";
    var m = st.mean * scale;
    var s = st.stdev * scale;
    var base = fmtNum(m, dec, signed);
    return st.count >= 2 ? (base + " ± " + s.toFixed(dec)) : base;
  }

  function getFilteredRuns() {
    var q = state.search.trim().toLowerCase();
    var list = DATA.runs.filter(function(r) {
      if (state.statusFilter === "completed" && r.status !== "completed") return false;
      if (q) {
        var hay = (r.run_id + " " + (r.notes || "") + " " + r.file).toLowerCase();
        if (hay.indexOf(q) === -1) return false;
      }
      return true;
    });
    list.sort(function(a, b) {
      var av = a[state.sortKey];
      var bv = b[state.sortKey];
      if (av === bv) return 0;
      if (av === null || av === undefined || av === "") return 1;
      if (bv === null || bv === undefined || bv === "") return -1;
      if (typeof av === "number" && typeof bv === "number") {
        return (av - bv) * state.sortDir;
      }
      return String(av).localeCompare(String(bv), undefined, { numeric: true }) * state.sortDir;
    });
    return list;
  }

  function getVisibleRuns() {
    return DATA.runs.filter(function(r) { return state.visibleIds.has(r.run_id); });
  }

  function svgEl(tag, attrs) {
    var el = document.createElementNS("http://www.w3.org/2000/svg", tag);
    if (attrs) {
      Object.keys(attrs).forEach(function(k) { el.setAttribute(k, String(attrs[k])); });
    }
    return el;
  }

  function appendMarkerSvg(parent, markerType, cx, cy, r, stroke, fillBg) {
    var x = Number(cx);
    var y = Number(cy);
    if (markerType === "circle-fill") {
      parent.appendChild(svgEl("circle", { cx: x, cy: y, r: r, fill: stroke, stroke: fillBg, "stroke-width": 0.9 }));
    } else if (markerType === "circle-open") {
      parent.appendChild(svgEl("circle", { cx: x, cy: y, r: r, fill: fillBg, stroke: stroke, "stroke-width": 1.4 }));
    } else if (markerType === "square-fill") {
      parent.appendChild(svgEl("rect", { x: x - r, y: y - r, width: r * 2, height: r * 2, fill: stroke, stroke: fillBg, "stroke-width": 0.9 }));
    } else if (markerType === "square-open") {
      parent.appendChild(svgEl("rect", { x: x - r, y: y - r, width: r * 2, height: r * 2, fill: fillBg, stroke: stroke, "stroke-width": 1.4 }));
    } else if (markerType === "tri-fill" || markerType === "tri-open") {
      var h = r * 1.2;
      var pts = x.toFixed(2) + "," + (y - h).toFixed(2) + " " +
                (x + h).toFixed(2) + "," + (y + r * 0.95).toFixed(2) + " " +
                (x - h).toFixed(2) + "," + (y + r * 0.95).toFixed(2);
      parent.appendChild(svgEl("polygon", {
        points: pts,
        fill: markerType === "tri-fill" ? stroke : fillBg,
        stroke: markerType === "tri-fill" ? fillBg : stroke,
        "stroke-width": markerType === "tri-fill" ? 0.8 : 1.4
      }));
    } else if (markerType === "diamond-fill" || markerType === "diamond-open") {
      var d = r * 1.25;
      var dpts = x.toFixed(2) + "," + (y - d).toFixed(2) + " " +
                 (x + d).toFixed(2) + "," + y.toFixed(2) + " " +
                 x.toFixed(2) + "," + (y + d).toFixed(2) + " " +
                 (x - d).toFixed(2) + "," + y.toFixed(2);
      parent.appendChild(svgEl("polygon", {
        points: dpts,
        fill: markerType === "diamond-fill" ? stroke : fillBg,
        stroke: markerType === "diamond-fill" ? fillBg : stroke,
        "stroke-width": markerType === "diamond-fill" ? 0.8 : 1.4
      }));
    } else if (markerType === "cross") {
      var c = r * 1.05;
      parent.appendChild(svgEl("line", { x1: x - c, y1: y - c, x2: x + c, y2: y + c, stroke: stroke, "stroke-width": 1.6 }));
      parent.appendChild(svgEl("line", { x1: x + c, y1: y - c, x2: x - c, y2: y + c, stroke: stroke, "stroke-width": 1.6 }));
    } else {
      var p = r * 1.15;
      parent.appendChild(svgEl("line", { x1: x - p, y1: y, x2: x + p, y2: y, stroke: stroke, "stroke-width": 1.6 }));
      parent.appendChild(svgEl("line", { x1: x, y1: y - p, x2: x, y2: y + p, stroke: stroke, "stroke-width": 1.6 }));
    }
  }

  function renderSeriesSwatchHtml(style, darkBg) {
    var stroke = darkBg ? style.darkStroke : style.stroke;
    var bg = darkBg ? "#141617" : "#f6f7f6";
    var dashAttr = style.dash ? (' stroke-dasharray="' + style.dash + '"') : "";
    var markerSvg = "";
    var m = style.marker;
    if (m === "circle-fill") {
      markerSvg = '<circle cx="14" cy="6" r="2.8" fill="' + stroke + '" stroke="' + bg + '" stroke-width="0.8"/>';
    } else if (m === "circle-open") {
      markerSvg = '<circle cx="14" cy="6" r="2.8" fill="' + bg + '" stroke="' + stroke + '" stroke-width="1.4"/>';
    } else if (m === "square-fill") {
      markerSvg = '<rect x="11.3" y="3.3" width="5.4" height="5.4" fill="' + stroke + '" stroke="' + bg + '" stroke-width="0.8"/>';
    } else if (m === "square-open") {
      markerSvg = '<rect x="11.3" y="3.3" width="5.4" height="5.4" fill="' + bg + '" stroke="' + stroke + '" stroke-width="1.4"/>';
    } else if (m === "tri-fill") {
      markerSvg = '<polygon points="14,2.4 17.4,8.6 10.6,8.6" fill="' + stroke + '" stroke="' + bg + '" stroke-width="0.8"/>';
    } else if (m === "tri-open") {
      markerSvg = '<polygon points="14,2.4 17.4,8.6 10.6,8.6" fill="' + bg + '" stroke="' + stroke + '" stroke-width="1.4"/>';
    } else if (m === "diamond-fill") {
      markerSvg = '<polygon points="14,2.2 17.8,6 14,9.8 10.2,6" fill="' + stroke + '" stroke="' + bg + '" stroke-width="0.8"/>';
    } else if (m === "diamond-open") {
      markerSvg = '<polygon points="14,2.2 17.8,6 14,9.8 10.2,6" fill="' + bg + '" stroke="' + stroke + '" stroke-width="1.4"/>';
    } else if (m === "cross") {
      markerSvg = '<line x1="11" y1="3" x2="17" y2="9" stroke="' + stroke + '" stroke-width="1.6"/>' +
                  '<line x1="17" y1="3" x2="11" y2="9" stroke="' + stroke + '" stroke-width="1.6"/>';
    } else {
      markerSvg = '<line x1="10.8" y1="6" x2="17.2" y2="6" stroke="' + stroke + '" stroke-width="1.6"/>' +
                  '<line x1="14" y1="2.8" x2="14" y2="9.2" stroke="' + stroke + '" stroke-width="1.6"/>';
    }
    return '<svg class="series-swatch" width="28" height="12" viewBox="0 0 28 12" aria-hidden="true">' +
      '<line x1="1" y1="6" x2="27" y2="6" stroke="' + stroke + '" stroke-width="1.8"' + dashAttr + '/>' +
      markerSvg +
      '</svg>';
  }

  function buildLabsiHtmlTable() {
    var runs = getFilteredRuns();
    var lines = [];
    lines.push('<TABLE ALIGN=CENTER BORDER=1 CELLPADDING=6 CELLSPACING=0 STYLE="border-collapse: collapse; margin-top: 0.3cm">');
    lines.push('<TR BGCOLOR="#d9e8ff">');
    lines.push('  <TH>Ensaio</TH><TH>Estado</TH><TH>Tempo 10 m (s)</TH><TH>Vel. pico (m/s)</TH><TH>Dist&acirc;ncia rob&ocirc; (m)</TH><TH>Desvio rob&ocirc; (cm)</TH><TH>Desvio manual (cm)</TH><TH>RMS linha</TH><TH>Dif. rodas (mm)</TH>');
    lines.push('</TR>');
    var statusPt = { completed: "Conclu&iacute;do", aborted: "Abortado", truncated: "Truncado" };
    runs.forEach(function(r) {
      var t10 = r.finish_time_ms !== null ? (r.finish_time_ms / 1000).toFixed(3).replace(".", ",") : "&mdash;";
      var vp = (r.peak_speed_mm_s / 1000).toFixed(2).replace(".", ",");
      var distM = (r.total_distance_mm / 1000).toFixed(3).replace(".", ",");
      var robCm = fmtNum(r.robot_end_mm / 10, 1, true).replace(".", ",");
      var manCm = r.manual_end_mm !== null ? fmtNum(r.manual_end_mm / 10, 1, true).replace(".", ",") : "&mdash;";
      var lrms = r.line_rms.toFixed(0);
      var wd = fmtNum(r.wheel_diff_mm, 1, true).replace(".", ",");
      lines.push('<TR>');
      lines.push('  <TD>' + escHtml(r.run_id) + '</TD><TD ALIGN=CENTER>' + (statusPt[r.status] || r.status) + '</TD><TD ALIGN=RIGHT>' + t10 + '</TD><TD ALIGN=RIGHT>' + vp + '</TD><TD ALIGN=RIGHT>' + distM + '</TD><TD ALIGN=RIGHT>' + robCm + '</TD><TD ALIGN=RIGHT>' + manCm + '</TD><TD ALIGN=RIGHT>' + lrms + '</TD><TD ALIGN=RIGHT>' + wd + '</TD>');
      lines.push('</TR>');
    });
    var s = DATA.summary;
    var poolPt = { completed: "conclu&iacute;dos", all: "todos", none: "nenhum" };
    if (s.total_runs > 0) {
      lines.push('<TR BGCOLOR="#f2f2f2">');
      lines.push(
        '  <TD COLSPAN=2><B>M&eacute;dia &plusmn; DP (' + (poolPt[s.pool_basis] || escHtml(s.pool_basis)) + ')</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.finish_time_ms, 0.001, 3, false)).replace(/\./g, ",") + '</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.peak_speed_mm_s, 0.001, 2, false)).replace(/\./g, ",") + '</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.total_distance_mm, 0.001, 3, false)).replace(/\./g, ",") + '</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.robot_end_mm, 0.1, 1, true)).replace(/\./g, ",") + '</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.manual_end_mm, 0.1, 1, true)).replace(/\./g, ",") + '</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.line_rms, 1, 0, false)).replace(/\./g, ",") + '</B></TD>' +
        '<TD ALIGN=RIGHT><B>' + escHtml(fmtStats(s.wheel_diff_mm, 1, 1, true)).replace(/\./g, ",") + '</B></TD>'
      );
      lines.push('</TR>');
    }
    lines.push('</TABLE>');
    return lines.join('\n');
  }

  function copyTextToClipboard(text) {
    if (navigator.clipboard && navigator.clipboard.writeText) {
      return navigator.clipboard.writeText(text).then(function() {
        showToast("Copied LABSI HTML table to clipboard");
      }).catch(function() {
        fallbackCopy(text);
      });
    }
    fallbackCopy(text);
  }

  function fallbackCopy(text) {
    var ta = document.createElement("textarea");
    ta.value = text;
    ta.style.position = "fixed";
    ta.style.opacity = "0";
    document.body.appendChild(ta);
    ta.select();
    try {
      document.execCommand("copy");
      showToast("Copied LABSI HTML table to clipboard");
    } catch (e) {
      showToast("Clipboard copy failed");
    }
    document.body.removeChild(ta);
  }

  function downloadBlob(filename, content, mime) {
    var blob = new Blob([content], { type: mime });
    var url = URL.createObjectURL(blob);
    var a = document.createElement("a");
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(function() { URL.revokeObjectURL(url); }, 1000);
  }

  function buildSummaryCsv() {
    var cols = [
      "run_id", "status", "sample_count", "finish_time_ms", "active_time_ms",
      "drive_time_ms", "coast_time_ms", "peak_speed_mm_s", "avg_speed_mm_s",
      "rise_time_90_ms", "peak_accel_m_s2", "coast_decel_m_s2",
      "total_distance_mm", "drive_distance_mm", "coast_distance_mm",
      "robot_end_mm", "manual_end_mm", "odometry_error_mm", "effective_slip_pct",
      "line_rms", "line_mean_bias", "line_max_abs", "line_centered_pct",
      "line_coast_nudge_pct", "steer_rms_pct", "steer_max_pct", "steer_sat_pct",
      "steer_reversals_per_s", "wheel_diff_mm", "wheel_diff_pct",
      "light_start", "light_min", "light_max", "notes"
    ];
    function csvCell(v) {
      if (v === null || v === undefined) return "";
      var s = String(v);
      if (/[",\n\r]/.test(s)) return '"' + s.replace(/"/g, '""') + '"';
      return s;
    }
    var out = [cols.join(",")];
    DATA.runs.forEach(function(r) {
      out.push(cols.map(function(c) { return csvCell(r[c]); }).join(","));
    });
    return out.join("\n") + "\n";
  }

  document.getElementById("btn-copy-labsi").addEventListener("click", function() {
    copyTextToClipboard(buildLabsiHtmlTable());
  });
  document.getElementById("btn-download-csv").addEventListener("click", function() {
    downloadBlob("photofinish_summary.csv", buildSummaryCsv(), "text/csv;charset=utf-8");
    showToast("Downloaded photofinish_summary.csv");
  });

  function downloadSvgElement(svgElNode, filename) {
    var clone = svgElNode.cloneNode(true);
    clone.setAttribute("xmlns", "http://www.w3.org/2000/svg");
    var hoverLayer = clone.querySelector(".hover-layer");
    if (hoverLayer) hoverLayer.remove();
    var rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
    rect.setAttribute("width", "100%");
    rect.setAttribute("height", "100%");
    rect.setAttribute("fill", "#ffffff");
    var defs = clone.querySelector("defs");
    if (defs && defs.nextSibling) {
      clone.insertBefore(rect, defs.nextSibling);
    } else if (defs) {
      clone.appendChild(rect);
    } else {
      clone.insertBefore(rect, clone.firstChild);
    }
    var xml = '<?xml version="1.0" encoding="UTF-8"?>\n' + new XMLSerializer().serializeToString(clone);
    downloadBlob(filename, xml, "image/svg+xml;charset=utf-8");
    showToast("Downloaded " + filename);
  }

  function niceTicks(minV, maxV, count) {
    if (maxV <= minV) { maxV = minV + 1; }
    var span = maxV - minV;
    var rough = span / Math.max(2, count);
    var mag = Math.pow(10, Math.floor(Math.log10(rough)));
    var norm = rough / mag;
    var step = norm <= 1.5 ? 1 : norm <= 3 ? 2 : norm <= 7 ? 5 : 10;
    step *= mag;
    var start = Math.floor(minV / step) * step;
    var end = Math.ceil(maxV / step) * step;
    var ticks = [];
    for (var v = start; v <= end + step * 0.5; v += step) {
      ticks.push(Math.round(v * 1e6) / 1e6);
    }
    return { min: start, max: end, ticks: ticks };
  }

  function positionTooltip(ev) {
    var pad = 14;
    var w = tooltipEl.offsetWidth || 220;
    var h = tooltipEl.offsetHeight || 80;
    var left = ev.clientX + pad;
    var top = ev.clientY + pad;
    if (left + w > window.innerWidth - 10) left = ev.clientX - w - pad;
    if (top + h > window.innerHeight - 10) top = ev.clientY - h - pad;
    tooltipEl.style.left = Math.max(8, left) + "px";
    tooltipEl.style.top = Math.max(8, top) + "px";
  }

  function hideTooltip() {
    tooltipEl.style.display = "none";
  }

  function drawMicroTag(svg, boxX, boxY, text, inverted, borderStroke, font) {
    var boxW = Math.ceil(text.length * 6.0 + 10);
    var boxH = 15;
    svg.appendChild(svgEl("rect", {
      x: boxX, y: boxY, width: boxW, height: boxH,
      fill: inverted ? "#141617" : "#f6f7f6",
      stroke: inverted ? "#141617" : (borderStroke || "#4b5054"),
      "stroke-width": 1
    }));
    var lbl = svgEl("text", {
      x: boxX + boxW / 2, y: boxY + 10.6,
      "text-anchor": "middle",
      fill: inverted ? "#f3f4f2" : "#141617",
      "font-size": 9,
      "font-weight": 700,
      "font-family": font,
      "letter-spacing": "0.05em"
    });
    lbl.textContent = text;
    svg.appendChild(lbl);
    return { w: boxW, h: boxH };
  }

  function renderLineChart(container, spec) {
    var W = 760, H = 290;
    var M = { left: 62, right: 20, top: 18, bottom: 42 };
    var PW = W - M.left - M.right;
    var PH = H - M.top - M.bottom;
    var visibleRuns = getVisibleRuns();
    var chartKey = container.id || "chart";

    var allX = [];
    var allY = [];
    var seriesList = visibleRuns.map(function(run) {
      var pts = run.samples.map(function(s) {
        var x = spec.getX(s);
        var y = spec.getY(s);
        allX.push(x);
        allY.push(y);
        return { x: x, y: y, ph: s.ph };
      });
      return { run: run, pts: pts, style: styleMap[run.run_id] || SERIES_STYLES[0] };
    });

    if (spec.includeY) {
      spec.includeY.forEach(function(v) { allY.push(v); });
    }
    if (spec.includeX) {
      spec.includeX.forEach(function(v) { allX.push(v); });
    }

    var xMinRaw = allX.length ? Math.min.apply(null, allX) : 0;
    var xMaxRaw = allX.length ? Math.max.apply(null, allX) : 10;
    var yMinRaw = allY.length ? Math.min.apply(null, allY) : 0;
    var yMaxRaw = allY.length ? Math.max.apply(null, allY) : 1;
    if (spec.yMinFixed !== undefined) yMinRaw = Math.min(yMinRaw, spec.yMinFixed);
    if (spec.yMaxFixed !== undefined) yMaxRaw = Math.max(yMaxRaw, spec.yMaxFixed);
    if (yMinRaw === yMaxRaw) { yMinRaw -= 1; yMaxRaw += 1; }
    if (spec.yHeadroom) yMaxRaw += (yMaxRaw - yMinRaw) * spec.yHeadroom;

    var xAxis = niceTicks(Math.min(0, xMinRaw), xMaxRaw, 6);
    var yAxis = niceTicks(yMinRaw, yMaxRaw, 5);
    var xScale = function(x) { return M.left + ((x - xAxis.min) / (xAxis.max - xAxis.min)) * PW; };
    var yScale = function(y) { return M.top + PH - ((y - yAxis.min) / (yAxis.max - yAxis.min)) * PH; };

    var svg = svgEl("svg", { viewBox: "0 0 " + W + " " + H, class: "chart-svg" });
    var font = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

    var defs = svgEl("defs", {});
    var hatchId = "hatch-zone-" + chartKey;
    var pat = svgEl("pattern", {
      id: hatchId, width: 6, height: 6,
      patternUnits: "userSpaceOnUse", patternTransform: "rotate(45)"
    });
    pat.appendChild(svgEl("line", {
      x1: 0, y1: 0, x2: 0, y2: 6,
      stroke: "#141617", "stroke-width": 0.9, "stroke-opacity": 0.16
    }));
    defs.appendChild(pat);
    svg.appendChild(defs);

    var placedTags = [];
    var deferredBandTags = [];

    function tagsOverlap(a, b) {
      return !(a.x + a.w + 4 <= b.x || b.x + b.w + 4 <= a.x || a.y + a.h + 3 <= b.y || b.y + b.h + 3 <= a.y);
    }

    if (spec.bands) {
      spec.bands.forEach(function(band) {
        var yTop = yScale(Math.min(yAxis.max, band.y1));
        var yBot = yScale(Math.max(yAxis.min, band.y0));
        if (yBot > yTop) {
          svg.appendChild(svgEl("rect", {
            x: M.left, y: yTop, width: PW, height: yBot - yTop,
            fill: "url(#" + hatchId + ")"
          }));
          if (band.label && (yBot - yTop) >= 18) {
            var bW = Math.ceil(band.label.length * 6.0 + 10);
            var bH = 15;
            var bX = M.left + PW - bW - 5;
            var bY = yTop + 4;
            deferredBandTags.push({ x: bX, y: bY, w: bW, h: bH, label: band.label });
          }
        }
      });
    }

    yAxis.ticks.forEach(function(t) {
      var y = yScale(t);
      if (y < M.top - 1 || y > M.top + PH + 1) return;
      svg.appendChild(svgEl("line", {
        x1: M.left, x2: M.left + PW, y1: y, y2: y,
        stroke: t === 0 ? "#5c6164" : "#d4d7d5",
        "stroke-width": t === 0 ? 1.2 : 1
      }));
      svg.appendChild(svgEl("line", {
        x1: M.left - 4, x2: M.left, y1: y, y2: y,
        stroke: "#2b2e30", "stroke-width": 1
      }));
      var lbl = svgEl("text", {
        x: M.left - 8, y: y + 3.5, "text-anchor": "end",
        fill: "#3a3e40", "font-size": 10.5, "font-family": font
      });
      lbl.textContent = Number.isInteger(t) ? String(t) : t.toFixed(1);
      svg.appendChild(lbl);
    });

    xAxis.ticks.forEach(function(t) {
      var x = xScale(t);
      if (x < M.left - 1 || x > M.left + PW + 1) return;
      svg.appendChild(svgEl("line", {
        x1: x, x2: x, y1: M.top, y2: M.top + PH,
        stroke: "#e2e5e3", "stroke-width": 1
      }));
      svg.appendChild(svgEl("line", {
        x1: x, x2: x, y1: M.top + PH, y2: M.top + PH + 4,
        stroke: "#2b2e30", "stroke-width": 1
      }));
      var lbl = svgEl("text", {
        x: x, y: M.top + PH + 17, "text-anchor": "middle",
        fill: "#3a3e40", "font-size": 10.5, "font-family": font
      });
      lbl.textContent = Number.isInteger(t) ? String(t) : t.toFixed(1);
      svg.appendChild(lbl);
    });

    svg.appendChild(svgEl("rect", {
      x: M.left, y: M.top, width: PW, height: PH,
      fill: "none", stroke: "#2b2e30", "stroke-width": 1.2
    }));

    deferredBandTags.forEach(function(bt) {
      drawMicroTag(svg, bt.x, bt.y, bt.label, false, "#8e9498", font);
      placedTags.push({ x: bt.x, y: bt.y, w: bt.w, h: bt.h });
    });

    if (spec.vLines) {
      spec.vLines.forEach(function(vl) {
        if (vl.x < xAxis.min || vl.x > xAxis.max) return;
        var x = xScale(vl.x);
        svg.appendChild(svgEl("line", {
          x1: x, x2: x, y1: M.top, y2: M.top + PH,
          stroke: vl.stroke || "#4b5054",
          "stroke-width": vl.width || 1.3,
          "stroke-dasharray": vl.dash || "5 3"
        }));
        var boxW = Math.ceil(vl.label.length * 6.0 + 10);
        var boxX;
        var boxY = M.top + 5;
        if (vl.side === "right") {
          if (x + 4 + boxW <= M.left + PW - 2) {
            boxX = x + 4;
          } else {
            boxX = Math.max(M.left + 3, x - 4 - boxW);
            boxY = M.top + 24;
          }
        } else {
          boxX = Math.max(M.left + 3, x - 4 - boxW);
        }
        drawMicroTag(svg, boxX, boxY, vl.label, !!vl.inverted, vl.stroke || "#4b5054", font);
        placedTags.push({ x: boxX, y: boxY, w: boxW, h: 15 });
      });
    }

    if (spec.hLines) {
      spec.hLines.forEach(function(hl) {
        if (hl.y < yAxis.min || hl.y > yAxis.max) return;
        var y = yScale(hl.y);
        svg.appendChild(svgEl("line", {
          x1: M.left, x2: M.left + PW, y1: y, y2: y,
          stroke: hl.stroke || "#555a5e",
          "stroke-width": hl.width || 1.2,
          "stroke-dasharray": hl.dash || "2 3"
        }));
        if (hl.label) {
          var boxW = Math.ceil(hl.label.length * 6.0 + 10);
          var boxH = 15;
          var boxX = M.left + PW - boxW - 5;
          var primaryY = hl.below ? (y + 4) : (y - boxH - 4);
          var altY = hl.below ? (y - boxH - 4) : (y + 4);
          var boxY = Math.max(M.top + 3, Math.min(M.top + PH - boxH - 3, primaryY));
          var cand = { x: boxX, y: boxY, w: boxW, h: boxH };
          var hits = placedTags.some(function(pt) { return tagsOverlap(cand, pt); });
          if (hits) {
            var altClamped = Math.max(M.top + 3, Math.min(M.top + PH - boxH - 3, altY));
            var altCand = { x: boxX, y: altClamped, w: boxW, h: boxH };
            if (!placedTags.some(function(pt) { return tagsOverlap(altCand, pt); })) {
              boxY = altClamped;
              cand = altCand;
            }
          }
          drawMicroTag(svg, boxX, boxY, hl.label, !!hl.inverted, hl.stroke || "#555a5e", font);
          placedTags.push(cand);
        }
      });
    }

    var sortedSeries = seriesList.slice().sort(function(a, b) {
      var as = a.run.run_id === state.selectedId ? 1 : 0;
      var bs = b.run.run_id === state.selectedId ? 1 : 0;
      return as - bs;
    });

    sortedSeries.forEach(function(s, sIdx) {
      if (!s.pts.length) return;
      var d = s.pts.map(function(p, i) {
        return (i === 0 ? "M" : "L") + xScale(p.x).toFixed(2) + " " + yScale(p.y).toFixed(2);
      }).join(" ");
      var isSelected = s.run.run_id === state.selectedId;
      var strokeW = isSelected ? 2.5 : 1.6;
      var opacity = isSelected || !state.selectedId ? 1 : 0.72;
      var pathAttrs = {
        d: d, fill: "none", stroke: s.style.stroke,
        "stroke-width": strokeW,
        "stroke-linejoin": "round", "stroke-linecap": "butt",
        opacity: opacity
      };
      if (s.style.dash) pathAttrs["stroke-dasharray"] = s.style.dash;
      svg.appendChild(svgEl("path", pathAttrs));

      var markerGroup = svgEl("g", { opacity: opacity });
      var step = Math.max(4, Math.ceil(s.pts.length / 8));
      var phase = sIdx % step;
      var r = isSelected ? 3.3 : 2.6;
      for (var i = 0; i < s.pts.length; i++) {
        if (i === 0 || i === s.pts.length - 1 || (i % step === phase)) {
          appendMarkerSvg(
            markerGroup,
            s.style.marker,
            xScale(s.pts[i].x),
            yScale(s.pts[i].y),
            r,
            s.style.stroke,
            "#f6f7f6"
          );
        }
      }
      svg.appendChild(markerGroup);
    });

    var xTitle = svgEl("text", {
      x: M.left + PW / 2, y: H - 6, "text-anchor": "middle",
      fill: "#141617", "font-size": 10.5, "font-weight": 700,
      "font-family": font, "letter-spacing": "0.07em"
    });
    xTitle.textContent = spec.xLabel.toUpperCase();
    svg.appendChild(xTitle);

    var yTitle = svgEl("text", {
      x: 15, y: M.top + PH / 2, "text-anchor": "middle",
      transform: "rotate(-90 15 " + (M.top + PH / 2) + ")",
      fill: "#141617", "font-size": 10.5, "font-weight": 700,
      "font-family": font, "letter-spacing": "0.07em"
    });
    yTitle.textContent = spec.yLabel.toUpperCase();
    svg.appendChild(yTitle);

    var hoverLayer = svgEl("g", { class: "hover-layer" });
    var crosshair = svgEl("line", {
      x1: 0, x2: 0, y1: M.top, y2: M.top + PH,
      stroke: "#141617", "stroke-width": 1, "stroke-dasharray": "3 3", visibility: "hidden"
    });
    hoverLayer.appendChild(crosshair);
    var dotGroup = svgEl("g", {});
    hoverLayer.appendChild(dotGroup);
    svg.appendChild(hoverLayer);

    var overlay = svgEl("rect", {
      x: M.left, y: M.top, width: PW, height: PH,
      fill: "transparent", style: "cursor: crosshair"
    });
    overlay.addEventListener("mousemove", function(ev) {
      if (!seriesList.length) return;
      var rect = svg.getBoundingClientRect();
      var svgX = ((ev.clientX - rect.left) / rect.width) * W;
      var dataX = xAxis.min + ((svgX - M.left) / PW) * (xAxis.max - xAxis.min);
      crosshair.setAttribute("x1", svgX);
      crosshair.setAttribute("x2", svgX);
      crosshair.setAttribute("visibility", "visible");

      dotGroup.innerHTML = "";
      var rowsHtml = [];
      seriesList.forEach(function(s) {
        if (!s.pts.length) return;
        var best = s.pts[0];
        var bestDist = Math.abs(best.x - dataX);
        for (var i = 1; i < s.pts.length; i++) {
          var dist = Math.abs(s.pts[i].x - dataX);
          if (dist < bestDist) { bestDist = dist; best = s.pts[i]; }
        }
        appendMarkerSvg(dotGroup, s.style.marker, xScale(best.x), yScale(best.y), 4.5, s.style.stroke, "#ffffff");
        rowsHtml.push(
          '<div class="tooltip-row"><span class="tooltip-run">' +
          renderSeriesSwatchHtml(s.style, true) +
          escHtml(s.run.run_id) + '</span><span>' + spec.fmtY(best.y) + ' [' + best.ph.toUpperCase() + ']</span></div>'
        );
      });
      tooltipEl.innerHTML = '<div class="tooltip-title">' + spec.fmtX(dataX) + '</div>' + rowsHtml.join("");
      tooltipEl.style.display = "block";
      positionTooltip(ev);
    });
    overlay.addEventListener("mouseleave", function() {
      crosshair.setAttribute("visibility", "hidden");
      dotGroup.innerHTML = "";
      hideTooltip();
    });
    svg.appendChild(overlay);

    container.innerHTML = "";
    container.appendChild(svg);
    return svg;
  }

  function renderStopAccuracyChart(container) {
    var W = 760, H = 290;
    var M = { left: 62, right: 20, top: 28, bottom: 52 };
    var PW = W - M.left - M.right;
    var PH = H - M.top - M.bottom;
    var allVisible = getVisibleRuns();
    var nonAborted = allVisible.filter(function(r) { return r.status !== "aborted"; });
    var omittedAborted = allVisible.length - nonAborted.length;
    var visibleRuns = nonAborted.length ? nonAborted : allVisible;
    if (!nonAborted.length) omittedAborted = 0;

    var vals = [0];
    visibleRuns.forEach(function(r) {
      vals.push(r.robot_end_mm);
      if (r.manual_end_mm !== null) vals.push(r.manual_end_mm);
    });
    var minV = Math.min.apply(null, vals);
    var maxV = Math.max.apply(null, vals);
    var pad = Math.max(50, (maxV - minV) * 0.12);
    var yAxis = niceTicks(minV - pad, maxV + pad, 5);
    var yScale = function(y) { return M.top + PH - ((y - yAxis.min) / (yAxis.max - yAxis.min)) * PH; };

    var svg = svgEl("svg", { viewBox: "0 0 " + W + " " + H, class: "chart-svg" });
    var font = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

    var defs = svgEl("defs", {});
    var hatchId = "hatch-manual-" + (container.id || "chart-stop");
    var pat = svgEl("pattern", {
      id: hatchId, width: 6, height: 6,
      patternUnits: "userSpaceOnUse", patternTransform: "rotate(45)"
    });
    pat.appendChild(svgEl("rect", { width: 6, height: 6, fill: "#f6f7f6" }));
    pat.appendChild(svgEl("line", { x1: 0, y1: 0, x2: 0, y2: 6, stroke: "#141617", "stroke-width": 2 }));
    defs.appendChild(pat);
    svg.appendChild(defs);

    yAxis.ticks.forEach(function(t) {
      var y = yScale(t);
      if (y < M.top - 1 || y > M.top + PH + 1) return;
      svg.appendChild(svgEl("line", {
        x1: M.left, x2: M.left + PW, y1: y, y2: y,
        stroke: t === 0 ? "#141617" : "#d4d7d5",
        "stroke-width": t === 0 ? 1.5 : 1
      }));
      svg.appendChild(svgEl("line", {
        x1: M.left - 4, x2: M.left, y1: y, y2: y,
        stroke: "#2b2e30", "stroke-width": 1
      }));
      var lbl = svgEl("text", {
        x: M.left - 8, y: y + 3.5, "text-anchor": "end",
        fill: "#3a3e40", "font-size": 10.5, "font-family": font
      });
      lbl.textContent = (t > 0 ? "+" : "") + Math.round(t);
      svg.appendChild(lbl);
    });

    svg.appendChild(svgEl("rect", {
      x: M.left, y: M.top, width: PW, height: PH,
      fill: "none", stroke: "#2b2e30", "stroke-width": 1.2
    }));

    var legY = 14;
    svg.appendChild(svgEl("rect", {
      x: M.left, y: legY - 9, width: 11, height: 11,
      fill: "#141617", stroke: "#141617", "stroke-width": 1
    }));
    var lt1 = svgEl("text", {
      x: M.left + 16, y: legY, fill: "#141617",
      "font-size": 10, "font-weight": 700, "font-family": font, "letter-spacing": "0.05em"
    });
    lt1.textContent = "ROBOT ODOMETRY";
    svg.appendChild(lt1);

    svg.appendChild(svgEl("rect", {
      x: M.left + 146, y: legY - 9, width: 11, height: 11,
      fill: "url(#" + hatchId + ")", stroke: "#141617", "stroke-width": 1.5
    }));
    var lt2 = svgEl("text", {
      x: M.left + 162, y: legY, fill: "#141617",
      "font-size": 10, "font-weight": 700, "font-family": font, "letter-spacing": "0.05em"
    });
    lt2.textContent = "MANUAL TAPE";
    svg.appendChild(lt2);

    if (omittedAborted > 0) {
      var lt3 = svgEl("text", {
        x: M.left + PW, y: legY, "text-anchor": "end",
        fill: "#5c6164", "font-size": 9.5, "font-weight": 700,
        "font-family": font, "letter-spacing": "0.04em"
      });
      lt3.textContent = omittedAborted + " ABORTED RUN" + (omittedAborted > 1 ? "S" : "") + " OMITTED FROM SCALE";
      svg.appendChild(lt3);
    }

    var n = Math.max(1, visibleRuns.length);
    var slotW = PW / n;
    var barW = Math.min(28, Math.max(8, slotW * 0.28));
    var y0 = yScale(0);

    visibleRuns.forEach(function(r, idx) {
      var cx = M.left + slotW * (idx + 0.5);
      var hasManual = r.manual_end_mm !== null;
      var robX = hasManual ? (cx - barW - 2) : (cx - barW / 2);
      var robY = yScale(r.robot_end_mm);
      svg.appendChild(svgEl("rect", {
        x: robX, y: Math.min(y0, robY), width: barW, height: Math.max(2, Math.abs(robY - y0)),
        fill: "#141617", stroke: "#141617", "stroke-width": 1
      }));

      if (hasManual) {
        var manY = yScale(r.manual_end_mm);
        svg.appendChild(svgEl("rect", {
          x: cx + 2, y: Math.min(y0, manY), width: barW, height: Math.max(2, Math.abs(manY - y0)),
          fill: "url(#" + hatchId + ")", stroke: "#141617", "stroke-width": 1.5
        }));
      }

      var isSel = r.run_id === state.selectedId;
      var label = svgEl("text", {
        x: cx, y: M.top + PH + 17, "text-anchor": "middle",
        fill: isSel ? "#141617" : "#3a3e40",
        "font-size": 10.5, "font-weight": isSel ? 800 : 500, "font-family": font
      });
      label.textContent = r.run_id.length > 10 ? r.run_id.slice(0, 9) + "…" : r.run_id;
      svg.appendChild(label);

      if (isSel) {
        svg.appendChild(svgEl("line", {
          x1: cx - 22, x2: cx + 22, y1: M.top + PH + 22, y2: M.top + PH + 22,
          stroke: "#141617", "stroke-width": 2
        }));
      }

      var hit = svgEl("rect", {
        x: M.left + slotW * idx, y: M.top, width: slotW, height: PH,
        fill: "transparent"
      });
      hit.addEventListener("mousemove", function(ev) {
        var rows = [
          '<div class="tooltip-row"><span>ROBOT END</span><span>' + fmtNum(r.robot_end_mm, 1, true) + ' mm</span></div>'
        ];
        if (hasManual) {
          rows.push('<div class="tooltip-row"><span>MANUAL END</span><span>' + fmtNum(r.manual_end_mm, 1, true) + ' mm</span></div>');
          rows.push('<div class="tooltip-row"><span>ODO ERROR</span><span>' + fmtNum(r.odometry_error_mm, 1, true) + ' mm</span></div>');
        }
        tooltipEl.innerHTML = '<div class="tooltip-title">' + escHtml(r.run_id) + '</div>' + rows.join("");
        tooltipEl.style.display = "block";
        positionTooltip(ev);
      });
      hit.addEventListener("mouseleave", hideTooltip);
      svg.appendChild(hit);
    });

    var yTitle = svgEl("text", {
      x: 15, y: M.top + PH / 2, "text-anchor": "middle",
      transform: "rotate(-90 15 " + (M.top + PH / 2) + ")",
      fill: "#141617", "font-size": 10.5, "font-weight": 700,
      "font-family": font, "letter-spacing": "0.07em"
    });
    yTitle.textContent = "OFFSET FROM FINISH (MM)";
    svg.appendChild(yTitle);

    container.innerHTML = "";
    container.appendChild(svg);
    return svg;
  }

  function renderAllCharts() {
    var cfg = DATA.config;
    var isDist = state.xMode === "dist";
    var getX = isDist ? function(s) { return s.d / 1000; } : function(s) { return s.t / 1000; };
    var xLabel = isDist ? "Distance (m)" : "Time (s)";
    var fmtX = isDist ? function(v) { return v.toFixed(2) + " m"; } : function(v) { return v.toFixed(2) + " s"; };
    var distMarkers = isDist ? [
      {
        x: cfg.target_dist_mm / 1000,
        label: (cfg.target_dist_mm / 1000).toFixed(2) + "M CUTOFF",
        stroke: "#4b5054",
        dash: "5 3",
        width: 1.3,
        side: "left",
        inverted: false
      },
      {
        x: cfg.track_length_mm / 1000,
        label: (cfg.track_length_mm / 1000).toFixed(1) + "M FINISH",
        stroke: "#141617",
        dash: "8 3",
        width: 1.5,
        side: "right",
        inverted: true
      }
    ] : [];

    var chartSpecs = [
      {
        id: "chart-speed",
        file: "speed_profile.svg",
        spec: {
          getX: getX,
          getY: function(s) { return s.v / 1000; },
          xLabel: xLabel,
          yLabel: "Speed (m/s)",
          fmtX: fmtX,
          fmtY: function(v) { return v.toFixed(2) + " m/s"; },
          yMinFixed: 0,
          yHeadroom: 0.16,
          vLines: distMarkers
        }
      },
      {
        id: "chart-line",
        file: "line_deviation.svg",
        spec: {
          getX: getX,
          getY: function(s) { return s.lp; },
          xLabel: xLabel,
          yLabel: "line_pos",
          fmtX: fmtX,
          fmtY: function(v) { return Math.round(v) + " units"; },
          includeY: [-cfg.coast_drift_thresh - 60, cfg.coast_drift_thresh + 60],
          bands: [{
            y0: -cfg.line_centered_thresh,
            y1: cfg.line_centered_thresh,
            label: "±" + cfg.line_centered_thresh + " CENTERED"
          }],
          hLines: [
            { y: cfg.coast_drift_thresh, label: "+" + cfg.coast_drift_thresh + " NUDGE", stroke: "#555a5e", dash: "2 3" },
            { y: -cfg.coast_drift_thresh, label: "-" + cfg.coast_drift_thresh + " NUDGE", stroke: "#555a5e", dash: "2 3", below: true }
          ],
          vLines: distMarkers
        }
      },
      {
        id: "chart-steer",
        file: "pd_steering.svg",
        spec: {
          getX: getX,
          getY: function(s) { return s.st; },
          xLabel: xLabel,
          yLabel: "PD Steer (% duty)",
          fmtX: fmtX,
          fmtY: function(v) { return v.toFixed(1) + "%"; },
          includeY: [-cfg.steer_max_pct - 4, cfg.steer_max_pct + 4],
          hLines: [
            { y: cfg.steer_max_pct, label: "+" + cfg.steer_max_pct + "% SAT", stroke: "#555a5e", dash: "2 3" },
            { y: -cfg.steer_max_pct, label: "-" + cfg.steer_max_pct + "% SAT", stroke: "#555a5e", dash: "2 3", below: true }
          ],
          vLines: distMarkers
        }
      },
      {
        id: "chart-wheel",
        file: "wheel_differential.svg",
        spec: {
          getX: getX,
          getY: function(s) { return s.wd; },
          xLabel: xLabel,
          yLabel: "M1 - M2 (mm)",
          fmtX: fmtX,
          fmtY: function(v) { return fmtNum(v, 1, true) + " mm"; },
          includeY: [-10, 10],
          vLines: distMarkers
        }
      },
      {
        id: "chart-dist-time",
        file: "distance_vs_time.svg",
        spec: {
          getX: function(s) { return s.t / 1000; },
          getY: function(s) { return s.d / 1000; },
          xLabel: "Time (s)",
          yLabel: "Distance (m)",
          fmtX: function(v) { return v.toFixed(2) + " s"; },
          fmtY: function(v) { return v.toFixed(3) + " m"; },
          yMinFixed: 0,
          includeY: [cfg.track_length_mm / 1000 + 0.6],
          hLines: [
            {
              y: cfg.target_dist_mm / 1000,
              label: (cfg.target_dist_mm / 1000).toFixed(2) + "M CUTOFF",
              stroke: "#4b5054",
              dash: "5 3",
              width: 1.3,
              below: true,
              inverted: false
            },
            {
              y: cfg.track_length_mm / 1000,
              label: (cfg.track_length_mm / 1000).toFixed(1) + "M FINISH",
              stroke: "#141617",
              dash: "8 3",
              width: 1.5,
              inverted: true
            }
          ]
        }
      },
      {
        id: "chart-light",
        file: "start_light.svg",
        spec: {
          getX: function(s) { return s.t / 1000; },
          getY: function(s) { return s.lt; },
          xLabel: "Time (s)",
          yLabel: "Light ADC (0-1023)",
          fmtX: function(v) { return v.toFixed(2) + " s"; },
          fmtY: function(v) { return Math.round(v) + " ADC"; },
          yMinFixed: 0
        }
      }
    ];

    chartSpecs.forEach(function(item) {
      var wrap = document.getElementById(item.id);
      if (!wrap) return;
      renderLineChart(wrap, item.spec);
    });

    var stopWrap = document.getElementById("chart-stop");
    if (stopWrap) renderStopAccuracyChart(stopWrap);

    var legend = document.getElementById("chart-legend");
    if (legend) {
      var visible = getVisibleRuns();
      legend.innerHTML = visible.length
        ? visible.map(function(r) {
            var selCls = r.run_id === state.selectedId ? " selected" : "";
            var st = styleMap[r.run_id] || SERIES_STYLES[0];
            return '<span class="legend-item' + selCls + '">' + renderSeriesSwatchHtml(st, false) + escHtml(r.run_id) + '</span>';
          }).join("")
        : '<span style="color:var(--muted);font-family:var(--mono);font-size:11px;text-transform:uppercase">NO RUNS SELECTED</span>';
    }
  }

  function renderInspector() {
    var box = document.getElementById("inspector-body");
    var heading = document.getElementById("inspector-title");
    if (!box || !heading) return;
    var run = DATA.runs.find(function(r) { return r.run_id === state.selectedId; }) || DATA.runs[0];
    if (!run) {
      heading.textContent = "▶ RUN INSPECTOR // NO SPECIMEN";
      box.innerHTML = "<p>Select a run from the table above.</p>";
      return;
    }
    var st = styleMap[run.run_id] || SERIES_STYLES[0];
    heading.innerHTML =
      "▶ RUN INSPECTOR // " +
      renderSeriesSwatchHtml(st, false) +
      "<span>" + escHtml(run.run_id) + "</span>" +
      ' <span class="badge badge-' + run.status + '">' + escHtml(run.status) + "</span>";
    function kv(k, v) {
      return '<div class="kv-row"><span class="kv-key">' + escHtml(k) + '</span><span class="kv-val">' + escHtml(v) + "</span></div>";
    }
    box.innerHTML =
      '<div class="inspector-grid">' +
        '<div class="inspector-group"><h4>01 // TIMING &amp; SPEED</h4><div class="inspector-rows">' +
          kv("10 m finish time", run.finish_time_ms !== null ? (run.finish_time_ms / 1000).toFixed(3) + " s" : "short") +
          kv("Active / logged", (run.active_time_ms / 1000).toFixed(2) + " s / " + (run.logged_time_ms / 1000).toFixed(2) + " s") +
          kv("Drive / coast time", (run.drive_time_ms / 1000).toFixed(2) + " s / " + (run.coast_time_ms / 1000).toFixed(2) + " s") +
          kv("Peak speed", (run.peak_speed_mm_s / 1000).toFixed(2) + " m/s @ " + (run.peak_speed_t_ms / 1000).toFixed(2) + " s") +
          kv("Avg / drive speed", (run.avg_speed_mm_s / 1000).toFixed(2) + " / " + (run.avg_drive_speed_mm_s / 1000).toFixed(2) + " m/s") +
          kv("90% rise time", run.rise_time_90_ms !== null ? run.rise_time_90_ms.toFixed(0) + " ms" : "-") +
          kv("Peak accel / decel", run.peak_accel_m_s2.toFixed(2) + " / " + (run.coast_decel_m_s2 !== null ? run.coast_decel_m_s2.toFixed(2) : "-") + " m/s²") +
        "</div></div>" +
        '<div class="inspector-group"><h4>02 // DISTANCE &amp; ODOMETRY</h4><div class="inspector-rows">' +
          kv("Total distance", run.total_distance_mm.toFixed(1) + " mm") +
          kv("Drive / coast dist", run.drive_distance_mm.toFixed(0) + " / " + run.coast_distance_mm.toFixed(0) + " mm") +
          kv("Robot end offset", fmtNum(run.robot_end_mm, 1, true) + " mm") +
          kv("Manual end offset", run.manual_end_mm !== null ? fmtNum(run.manual_end_mm, 1, true) + " mm" : "-") +
          kv("Odometry error", run.odometry_error_mm !== null ? fmtNum(run.odometry_error_mm, 1, true) + " mm" : "-") +
          kv("Effective slip", run.effective_slip_pct !== null ? fmtNum(run.effective_slip_pct, 2, true) + "%" : "-") +
        "</div></div>" +
        '<div class="inspector-group"><h4>03 // LINE &amp; STEERING</h4><div class="inspector-rows">' +
          kv("Line RMS / bias", run.line_rms.toFixed(1) + " / " + fmtNum(run.line_mean_bias, 1, true)) +
          kv("Max |line_pos|", String(run.line_max_abs)) +
          kv("Centered (<200)", run.line_centered_pct.toFixed(1) + "%") +
          kv("Coast nudge (>=400)", run.line_coast_nudge_pct !== null ? run.line_coast_nudge_pct.toFixed(1) + "%" : "-") +
          kv("Steer RMS / max", run.steer_rms_pct.toFixed(1) + "% / " + run.steer_max_pct.toFixed(1) + "%") +
          kv("Steer saturation", run.steer_sat_pct.toFixed(1) + "%") +
          kv("Steer reversals", run.steer_reversals_per_s.toFixed(2) + " /s") +
        "</div></div>" +
        '<div class="inspector-group"><h4>04 // ENCODERS, LIGHT &amp; META</h4><div class="inspector-rows">' +
          kv("Final enc1 / enc2", run.final_enc1 + " / " + run.final_enc2) +
          kv("Wheel diff", fmtNum(run.wheel_diff_mm, 1, true) + " mm (" + fmtNum(run.wheel_diff_pct, 2, true) + "%)") +
          kv("Logged samples", run.sample_count + " / " + DATA.config.log_max_samples) +
          kv("Light start/min/max", run.light_start + " / " + run.light_min + " / " + run.light_max) +
          kv("Captured / port", (run.captured_at || "-") + " / " + (run.port || "-")) +
          kv("Notes", run.notes || "-") +
        "</div></div>" +
      "</div>";
  }

  function renderTable() {
    var tbody = document.getElementById("runs-tbody");
    if (!tbody) return;
    var runs = getFilteredRuns();
    tbody.innerHTML = runs.map(function(r) {
      var checked = state.visibleIds.has(r.run_id) ? "checked" : "";
      var selClass = r.run_id === state.selectedId ? "selected" : "";
      var t10 = r.finish_time_ms !== null ? (r.finish_time_ms / 1000).toFixed(3) : "-";
      var st = styleMap[r.run_id] || SERIES_STYLES[0];
      return (
        '<tr class="' + selClass + '" data-run="' + escHtml(r.run_id) + '">' +
          '<td><input type="checkbox" class="run-toggle" data-run="' + escHtml(r.run_id) + '" ' + checked + '></td>' +
          '<td><span class="run-cell">' + renderSeriesSwatchHtml(st, false) + '<span>' + escHtml(r.run_id) + '</span></span></td>' +
          '<td><span class="badge badge-' + r.status + '">' + escHtml(r.status) + '</span></td>' +
          '<td class="num">' + t10 + '</td>' +
          '<td class="num">' + (r.peak_speed_mm_s / 1000).toFixed(2) + '</td>' +
          '<td class="num">' + r.total_distance_mm.toFixed(0) + '</td>' +
          '<td class="num">' + r.coast_distance_mm.toFixed(0) + '</td>' +
          '<td class="num">' + fmtNum(r.robot_end_mm, 0, true) + '</td>' +
          '<td class="num">' + fmtNum(r.manual_end_mm, 0, true) + '</td>' +
          '<td class="num">' + fmtNum(r.odometry_error_mm, 0, true) + '</td>' +
          '<td class="num">' + r.line_rms.toFixed(0) + '</td>' +
          '<td class="num">' + fmtNum(r.wheel_diff_mm, 1, true) + '</td>' +
          '<td class="notes-cell" title="' + escHtml(r.notes) + '">' + escHtml(r.notes || "-") + '</td>' +
        "</tr>"
      );
    }).join("");

    tbody.querySelectorAll("input.run-toggle").forEach(function(cb) {
      cb.addEventListener("click", function(ev) { ev.stopPropagation(); });
      cb.addEventListener("change", function() {
        var id = cb.getAttribute("data-run");
        if (cb.checked) state.visibleIds.add(id); else state.visibleIds.delete(id);
        renderAllCharts();
      });
    });

    tbody.querySelectorAll("tr").forEach(function(tr) {
      tr.addEventListener("click", function() {
        state.selectedId = tr.getAttribute("data-run");
        renderTable();
        renderInspector();
        renderAllCharts();
      });
    });
  }

  function renderApp() {
    var app = document.getElementById("app");
    var htmlParts = [];

    if (DATA.warnings.length) {
      htmlParts.push(
        '<section class="warnings-banner frame"><div class="warnings-title">▶ PARSE WARNINGS (' + DATA.warnings.length + ')</div><ul>' +
        DATA.warnings.map(function(w) {
          return "<li><code>" + escHtml(w.file) + "</code>: " + escHtml(w.reason) + "</li>";
        }).join("") +
        "</ul></section>"
      );
    }

    if (!DATA.runs.length) {
      document.getElementById("header-actions").style.display = "none";
      htmlParts.push(
        '<section class="card frame empty-state">' +
          '<h2>No telemetry runs found yet</h2>' +
          '<p>Capture a run directly from the Tachyon robot over USB serial or drop raw <code>.txt</code> dumps into <code>data/runs/</code>, then rerun analysis.</p>' +
          '<pre>python tools/photofinish.py capture --rebuild\npython tools/photofinish.py analyze data/runs</pre>' +
        "</section>"
      );
      app.innerHTML = htmlParts.join("");
      return;
    }

    var s = DATA.summary;
    var cfg = DATA.config;
    var bestVal = s.best_finish ? (s.best_finish.finish_time_ms / 1000).toFixed(3) + " s" : "-";
    var bestSub = s.best_finish ? ("FASTEST // " + s.best_finish.run_id) : "NO RUN REACHED 10.0M";
    var offsetPrimary = s.manual_end_mm
      ? (fmtStats(s.manual_end_mm, 1, 0, true) + " mm")
      : (fmtStats(s.robot_end_mm, 1, 0, true) + " mm");
    var offsetSub = s.manual_end_mm
      ? ("MANUAL (" + s.manual_end_mm.count + ") // ROBOT " + fmtStats(s.robot_end_mm, 1, 0, true) + " mm")
      : "ROBOT ODOMETRY (ADD MANUAL.CSV)";
    var calVal = s.recommended_target_dist_mm !== null ? (s.recommended_target_dist_mm + " mm") : "-";
    var calDelta = s.recommended_target_dist_mm !== null ? (s.recommended_target_dist_mm - cfg.target_dist_mm) : 0;
    var calSubHtml = s.recommended_target_dist_mm !== null
      ? ('<span class="delta-badge">' + (calDelta >= 0 ? "+" : "") + calDelta + ' MM</span><span>NOW ' + cfg.target_dist_mm + ' // ' + escHtml(String(s.recommendation_basis).toUpperCase()) + '</span>')
      : "NO COMPLETED RUNS";

    htmlParts.push(
      '<section class="kpi-strip frame">' +
        '<div class="kpi-cell"><div class="kpi-label">01 // RUNS</div><div class="kpi-value">' + s.completed_runs + ' / ' + s.total_runs + '</div><div class="kpi-sub">' + s.aborted_runs + ' ABORTED // ' + s.truncated_runs + ' TRUNCATED</div></div>' +
        '<div class="kpi-cell"><div class="kpi-label">02 // BEST 10M</div><div class="kpi-value">' + escHtml(bestVal) + '</div><div class="kpi-sub">' + escHtml(bestSub) + '</div></div>' +
        '<div class="kpi-cell"><div class="kpi-label">03 // STOP OFFSET</div><div class="kpi-value">' + escHtml(offsetPrimary) + '</div><div class="kpi-sub">' + escHtml(offsetSub) + '</div></div>' +
        '<div class="kpi-cell"><div class="kpi-label">04 // LINE RMS</div><div class="kpi-value">' + escHtml(fmtStats(s.line_rms, 1, 0, false)) + '</div><div class="kpi-sub">PEAK ' + escHtml(fmtStats(s.peak_speed_mm_s, 0.001, 2, false)) + ' M/S</div></div>' +
        '<div class="kpi-cell"><div class="kpi-label">05 // TARGET_DIST_MM</div><div class="kpi-value">' + escHtml(calVal) + '</div><div class="kpi-sub">' + calSubHtml + '</div></div>' +
      "</section>"
    );

    htmlParts.push(
      '<section class="card frame">' +
        '<div class="card-header"><h2>▶ RUN COMPARISON // MULTI-TRIAL MATRIX</h2>' +
          '<div class="controls-bar">' +
            '<button type="button" class="btn-light active" data-filter="all">All</button>' +
            '<button type="button" class="btn-light" data-filter="completed">Completed</button>' +
            '<input type="search" class="input-search" id="run-search" placeholder="FILTER RUN / NOTES...">' +
            '<button type="button" class="btn-light" id="btn-sel-all">Select All</button>' +
            '<button type="button" class="btn-light" id="btn-sel-none">None</button>' +
          '</div>' +
        '</div>' +
        '<div class="table-wrap"><table class="runs-table"><thead><tr>' +
          '<th>Show</th>' +
          '<th data-sort="run_id">Run</th>' +
          '<th data-sort="status">Status</th>' +
          '<th class="num" data-sort="finish_time_ms">10m (s)</th>' +
          '<th class="num" data-sort="peak_speed_mm_s">Peak (m/s)</th>' +
          '<th class="num" data-sort="total_distance_mm">Dist (mm)</th>' +
          '<th class="num" data-sort="coast_distance_mm">Coast (mm)</th>' +
          '<th class="num" data-sort="robot_end_mm">Robot (mm)</th>' +
          '<th class="num" data-sort="manual_end_mm">Manual (mm)</th>' +
          '<th class="num" data-sort="odometry_error_mm">Odo Err</th>' +
          '<th class="num" data-sort="line_rms">Line RMS</th>' +
          '<th class="num" data-sort="wheel_diff_mm">Wheel Diff</th>' +
          '<th data-sort="notes">Notes</th>' +
        '</tr></thead><tbody id="runs-tbody"></tbody></table></div>' +
      "</section>"
    );

    function chartCard(title, divId, filename) {
      return (
        '<div class="card frame">' +
          '<div class="card-header"><h3>' + escHtml(title) + '</h3>' +
            '<button type="button" class="btn-light svg-dl" data-chart="' + divId + '" data-file="' + filename + '">Download SVG</button>' +
          '</div>' +
          '<div class="chart-wrap" id="' + divId + '"></div>' +
        '</div>'
      );
    }

    htmlParts.push(
      '<section class="charts-toolbar frame">' +
        '<div class="controls-bar">' +
          '<span class="toolbar-label">▶ X-AXIS //</span>' +
          '<button type="button" class="btn-light active" data-xmode="dist">Distance (m)</button>' +
          '<button type="button" class="btn-light" data-xmode="time">Time (s)</button>' +
        '</div>' +
        '<div class="legend-list" id="chart-legend"></div>' +
      "</section>"
    );

    htmlParts.push(
      '<section class="charts-grid">' +
        chartCard("▶ 01 // SPEED PROFILE (M/S)", "chart-speed", "speed_profile.svg") +
        chartCard("▶ 02 // CENTRAL LINE DEVIATION (LINE_POS)", "chart-line", "line_deviation.svg") +
        chartCard("▶ 03 // PD STEERING EFFORT (% DUTY)", "chart-steer", "pd_steering.svg") +
        chartCard("▶ 04 // WHEEL DIFFERENTIAL (ENC1 - ENC2, MM)", "chart-wheel", "wheel_differential.svg") +
        chartCard("▶ 05 // END-OF-TRACK STOP ACCURACY (MM FROM 10.0M)", "chart-stop", "stop_accuracy.svg") +
        chartCard("▶ 06 // DISTANCE VS. TIME (M)", "chart-dist-time", "distance_vs_time.svg") +
      "</section>"
    );

    htmlParts.push(
      '<details class="card frame">' +
        '<summary><span class="summary-label">07 // Start-Light Sensor (light ADC)</span>' +
          '<button type="button" class="btn-light svg-dl" data-chart="chart-light" data-file="start_light.svg">Download SVG</button>' +
        '</summary>' +
        '<div class="chart-wrap" id="chart-light"></div>' +
      "</details>"
    );

    htmlParts.push(
      '<section class="card frame">' +
        '<div class="card-header"><h2 id="inspector-title">▶ RUN INSPECTOR</h2></div>' +
        '<div class="card-body" id="inspector-body"></div>' +
      "</section>"
    );

    app.innerHTML = htmlParts.join("");

    document.querySelectorAll("[data-filter]").forEach(function(btn) {
      btn.addEventListener("click", function() {
        state.statusFilter = btn.getAttribute("data-filter");
        document.querySelectorAll("[data-filter]").forEach(function(b) { b.classList.remove("active"); });
        btn.classList.add("active");
        renderTable();
      });
    });

    document.getElementById("run-search").addEventListener("input", function(ev) {
      state.search = ev.target.value;
      renderTable();
    });

    document.getElementById("btn-sel-all").addEventListener("click", function() {
      getFilteredRuns().forEach(function(r) { state.visibleIds.add(r.run_id); });
      renderTable();
      renderAllCharts();
    });

    document.getElementById("btn-sel-none").addEventListener("click", function() {
      state.visibleIds.clear();
      renderTable();
      renderAllCharts();
    });

    document.querySelectorAll("table.runs-table th[data-sort]").forEach(function(th) {
      th.dataset.label = th.textContent;
      th.addEventListener("click", function() {
        var key = th.getAttribute("data-sort");
        if (state.sortKey === key) state.sortDir *= -1;
        else { state.sortKey = key; state.sortDir = 1; }
        document.querySelectorAll("table.runs-table th[data-sort]").forEach(function(el) {
          var k = el.getAttribute("data-sort");
          el.textContent = el.dataset.label + (k === state.sortKey ? (state.sortDir > 0 ? " ▲" : " ▼") : "");
        });
        renderTable();
      });
    });

    document.querySelectorAll("[data-xmode]").forEach(function(btn) {
      btn.addEventListener("click", function() {
        state.xMode = btn.getAttribute("data-xmode");
        document.querySelectorAll("[data-xmode]").forEach(function(b) { b.classList.remove("active"); });
        btn.classList.add("active");
        renderAllCharts();
      });
    });

    document.querySelectorAll(".svg-dl").forEach(function(btn) {
      btn.addEventListener("click", function(ev) {
        ev.stopPropagation();
        var wrap = document.getElementById(btn.getAttribute("data-chart"));
        var svg = wrap ? wrap.querySelector("svg") : null;
        if (svg) downloadSvgElement(svg, btn.getAttribute("data-file"));
      });
    });

    renderTable();
    renderInspector();
    renderAllCharts();
  }

  renderApp();
})();
</script>
</body>
</html>
"""
