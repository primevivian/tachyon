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
    badge = (
        f"{config.track_length_mm / 1000:.1f} m track | "
        f"{config.target_dist_mm / 1000:.2f} m cutoff | "
        f"{config.wheel_circ_mm:.1f} mm / {config.wheel_cpr} CPR"
    )

    return _HTML_TEMPLATE.replace("__TITLE__", safe_title).replace("__BADGE__", html.escape(badge)).replace(
        "__PAYLOAD_JSON__", payload_json
    )


_HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
:root {
  --bg: #f1f5f9;
  --surface: #ffffff;
  --surface-alt: #f8fafc;
  --header-bg: #0f172a;
  --header-fg: #f8fafc;
  --ink: #0f172a;
  --muted: #475569;
  --border: #cbd5e1;
  --border-soft: #e2e8f0;
  --accent: #2563eb;
  --accent-soft: #eff6ff;
  --ok-bg: #dcfce7;
  --ok-fg: #166534;
  --warn-bg: #fef3c7;
  --warn-fg: #92400e;
  --err-bg: #fee2e2;
  --err-fg: #991b1b;
  --mono: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono", monospace;
  --sans: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
}
* { box-sizing: border-box; }
body {
  margin: 0;
  background: var(--bg);
  color: var(--ink);
  font-family: var(--sans);
  font-size: 14px;
  line-height: 1.45;
}
.topbar {
  background: var(--header-bg);
  color: var(--header-fg);
  padding: 16px 24px;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  border-bottom: 3px solid var(--accent);
}
.topbar-title {
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.topbar h1 {
  margin: 0;
  font-size: 20px;
  font-weight: 700;
  letter-spacing: -0.01em;
}
.topbar-badge {
  font-family: var(--mono);
  font-size: 12px;
  color: #94a3b8;
}
.topbar-actions {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
}
.btn {
  appearance: none;
  border: 1px solid #334155;
  background: #1e293b;
  color: #f8fafc;
  padding: 7px 12px;
  border-radius: 6px;
  font-size: 13px;
  font-weight: 600;
  cursor: pointer;
  transition: background 0.15s ease, border-color 0.15s ease;
}
.btn:hover { background: #334155; border-color: #64748b; }
.btn-primary { background: var(--accent); border-color: var(--accent); }
.btn-primary:hover { background: #1d4ed8; border-color: #1d4ed8; }
.btn-light {
  background: var(--surface);
  color: var(--ink);
  border: 1px solid var(--border);
  padding: 5px 10px;
  font-size: 12px;
}
.btn-light:hover { background: var(--surface-alt); border-color: #94a3b8; }
.btn-light.active {
  background: var(--accent);
  color: #ffffff;
  border-color: var(--accent);
}
.container {
  max-width: 1440px;
  margin: 0 auto;
  padding: 20px 24px 48px;
  display: flex;
  flex-direction: column;
  gap: 18px;
}
.card {
  background: var(--surface);
  border: 1px solid var(--border-soft);
  border-radius: 10px;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.05);
}
.card-header {
  padding: 13px 16px;
  border-bottom: 1px solid var(--border-soft);
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
}
.card-header h2, .card-header h3 {
  margin: 0;
  font-size: 15px;
  font-weight: 700;
}
.card-body { padding: 14px 16px; }
.warnings-banner {
  background: var(--warn-bg);
  color: var(--warn-fg);
  border: 1px solid #fcd34d;
  border-radius: 8px;
  padding: 10px 14px;
  font-size: 13px;
}
.warnings-banner ul { margin: 6px 0 0 18px; padding: 0; }
.kpi-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(210px, 1fr));
  gap: 12px;
}
.kpi-card {
  background: var(--surface);
  border: 1px solid var(--border-soft);
  border-radius: 10px;
  padding: 14px 16px;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.04);
}
.kpi-label {
  font-size: 11px;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  color: var(--muted);
  font-weight: 700;
}
.kpi-value {
  margin-top: 6px;
  font-family: var(--mono);
  font-size: 22px;
  font-weight: 700;
  color: var(--ink);
}
.kpi-sub {
  margin-top: 4px;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--muted);
}
.controls-bar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 8px;
}
.input-search {
  border: 1px solid var(--border);
  border-radius: 6px;
  padding: 5px 10px;
  font-size: 13px;
  min-width: 190px;
}
.table-wrap {
  overflow-x: auto;
}
table.runs-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 13px;
}
table.runs-table th, table.runs-table td {
  padding: 9px 10px;
  border-bottom: 1px solid var(--border-soft);
  white-space: nowrap;
}
table.runs-table th {
  text-align: left;
  background: var(--surface-alt);
  color: var(--muted);
  font-size: 11px;
  text-transform: uppercase;
  letter-spacing: 0.04em;
  font-weight: 700;
  cursor: pointer;
  user-select: none;
}
table.runs-table th.num, table.runs-table td.num {
  text-align: right;
  font-family: var(--mono);
}
table.runs-table th:first-child { cursor: default; }
table.runs-table tbody tr { cursor: pointer; }
table.runs-table tbody tr:hover { background: #f8fafc; }
table.runs-table tbody tr.selected { background: var(--accent-soft); }
.series-dot {
  display: inline-block;
  width: 10px;
  height: 10px;
  border-radius: 50%;
  margin-right: 6px;
  vertical-align: middle;
}
.badge {
  display: inline-block;
  padding: 2px 7px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 700;
  text-transform: uppercase;
}
.badge-completed { background: var(--ok-bg); color: var(--ok-fg); }
.badge-aborted { background: var(--warn-bg); color: var(--warn-fg); }
.badge-truncated { background: var(--err-bg); color: var(--err-fg); }
.notes-cell {
  max-width: 240px;
  overflow: hidden;
  text-overflow: ellipsis;
  color: var(--muted);
}
.charts-toolbar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 12px 16px;
  background: var(--surface);
  border: 1px solid var(--border-soft);
  border-radius: 10px;
}
.legend-list {
  display: flex;
  flex-wrap: wrap;
  gap: 10px;
  align-items: center;
}
.legend-item {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--ink);
}
.charts-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(560px, 1fr));
  gap: 16px;
}
@media (max-width: 640px) {
  .charts-grid { grid-template-columns: 1fr; }
}
.chart-wrap {
  position: relative;
  padding: 10px 12px 12px;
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
  background: rgba(15, 23, 42, 0.96);
  color: #f8fafc;
  padding: 8px 10px;
  border-radius: 7px;
  font-family: var(--mono);
  font-size: 12px;
  box-shadow: 0 8px 20px rgba(15, 23, 42, 0.25);
  max-width: 320px;
  display: none;
}
.tooltip-title {
  font-weight: 700;
  margin-bottom: 4px;
  color: #93c5fd;
  border-bottom: 1px solid #334155;
  padding-bottom: 3px;
}
.tooltip-row {
  display: flex;
  justify-content: space-between;
  gap: 12px;
  padding: 1px 0;
}
.inspector-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
  gap: 12px;
}
.inspector-group {
  background: var(--surface-alt);
  border: 1px solid var(--border-soft);
  border-radius: 8px;
  padding: 12px 14px;
}
.inspector-group h4 {
  margin: 0 0 8px;
  font-size: 12px;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  color: var(--muted);
}
.kv-row {
  display: flex;
  justify-content: space-between;
  gap: 10px;
  padding: 3px 0;
  border-bottom: 1px dashed #e2e8f0;
  font-size: 13px;
}
.kv-row:last-child { border-bottom: none; }
.kv-key { color: var(--muted); }
.kv-val { font-family: var(--mono); font-weight: 600; }
details.card summary {
  padding: 13px 16px;
  font-weight: 700;
  font-size: 15px;
  cursor: pointer;
  list-style: none;
  display: flex;
  align-items: center;
  justify-content: space-between;
}
details.card summary::-webkit-details-marker { display: none; }
details.card summary .summary-label::before {
  content: "▸ ";
  display: inline-block;
  color: var(--muted);
  margin-right: 4px;
}
details.card[open] summary .summary-label::before {
  content: "▾ ";
}
.empty-state {
  text-align: center;
  padding: 48px 24px;
}
.empty-state h2 { margin: 0 0 8px; font-size: 20px; }
.empty-state p { color: var(--muted); max-width: 560px; margin: 0 auto 14px; }
.empty-state pre {
  display: inline-block;
  text-align: left;
  background: #0f172a;
  color: #e2e8f0;
  padding: 12px 16px;
  border-radius: 8px;
  font-family: var(--mono);
  font-size: 12px;
  overflow-x: auto;
}
.toast {
  position: fixed;
  right: 20px;
  bottom: 20px;
  background: #0f172a;
  color: #f8fafc;
  padding: 10px 16px;
  border-radius: 8px;
  font-size: 13px;
  font-weight: 600;
  box-shadow: 0 8px 24px rgba(15, 23, 42, 0.3);
  opacity: 0;
  transform: translateY(10px);
  transition: opacity 0.2s ease, transform 0.2s ease;
  pointer-events: none;
  z-index: 60;
}
.toast.show { opacity: 1; transform: translateY(0); }
</style>
</head>
<body>
<header class="topbar">
  <div class="topbar-title">
    <h1>__TITLE__</h1>
    <div class="topbar-badge">__BADGE__</div>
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
  var PALETTE = [
    "#2563eb", "#ea580c", "#059669", "#7c3aed", "#db2777",
    "#0891b2", "#ca8a04", "#dc2626", "#4f46e5", "#16a34a"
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

  var colorMap = {};
  DATA.runs.forEach(function(r, idx) {
    colorMap[r.run_id] = PALETTE[idx % PALETTE.length];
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

  function downloadSvgElement(svgEl, filename) {
    var clone = svgEl.cloneNode(true);
    clone.setAttribute("xmlns", "http://www.w3.org/2000/svg");
    var hoverLayer = clone.querySelector(".hover-layer");
    if (hoverLayer) hoverLayer.remove();
    var rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
    rect.setAttribute("width", "100%");
    rect.setAttribute("height", "100%");
    rect.setAttribute("fill", "#ffffff");
    clone.insertBefore(rect, clone.firstChild);
    var xml = '<?xml version="1.0" encoding="UTF-8"?>\n' + new XMLSerializer().serializeToString(clone);
    downloadBlob(filename, xml, "image/svg+xml;charset=utf-8");
    showToast("Downloaded " + filename);
  }

  function svgEl(tag, attrs) {
    var el = document.createElementNS("http://www.w3.org/2000/svg", tag);
    if (attrs) {
      Object.keys(attrs).forEach(function(k) { el.setAttribute(k, String(attrs[k])); });
    }
    return el;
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
    var w = tooltipEl.offsetWidth || 200;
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

  function renderLineChart(container, spec) {
    var W = 760, H = 285;
    var M = { left: 60, right: 20, top: 18, bottom: 40 };
    var PW = W - M.left - M.right;
    var PH = H - M.top - M.bottom;
    var visibleRuns = getVisibleRuns();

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
      return { run: run, pts: pts, color: colorMap[run.run_id] };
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

    var xAxis = niceTicks(Math.min(0, xMinRaw), xMaxRaw, 6);
    var yAxis = niceTicks(yMinRaw, yMaxRaw, 5);
    var xScale = function(x) { return M.left + ((x - xAxis.min) / (xAxis.max - xAxis.min)) * PW; };
    var yScale = function(y) { return M.top + PH - ((y - yAxis.min) / (yAxis.max - yAxis.min)) * PH; };

    var svg = svgEl("svg", { viewBox: "0 0 " + W + " " + H, class: "chart-svg" });
    var font = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

    if (spec.bands) {
      spec.bands.forEach(function(band) {
        var yTop = yScale(Math.min(yAxis.max, band.y1));
        var yBot = yScale(Math.max(yAxis.min, band.y0));
        if (yBot > yTop) {
          svg.appendChild(svgEl("rect", {
            x: M.left, y: yTop, width: PW, height: yBot - yTop,
            fill: band.fill, opacity: band.opacity || 0.25
          }));
        }
      });
    }

    yAxis.ticks.forEach(function(t) {
      var y = yScale(t);
      if (y < M.top - 1 || y > M.top + PH + 1) return;
      svg.appendChild(svgEl("line", {
        x1: M.left, x2: M.left + PW, y1: y, y2: y,
        stroke: t === 0 ? "#94a3b8" : "#e2e8f0",
        "stroke-width": t === 0 ? 1.2 : 1
      }));
      var lbl = svgEl("text", {
        x: M.left - 8, y: y + 4, "text-anchor": "end",
        fill: "#475569", "font-size": 11, "font-family": font
      });
      lbl.textContent = Number.isInteger(t) ? String(t) : t.toFixed(1);
      svg.appendChild(lbl);
    });

    xAxis.ticks.forEach(function(t) {
      var x = xScale(t);
      if (x < M.left - 1 || x > M.left + PW + 1) return;
      svg.appendChild(svgEl("line", {
        x1: x, x2: x, y1: M.top, y2: M.top + PH,
        stroke: "#f1f5f9", "stroke-width": 1
      }));
      var lbl = svgEl("text", {
        x: x, y: M.top + PH + 16, "text-anchor": "middle",
        fill: "#475569", "font-size": 11, "font-family": font
      });
      lbl.textContent = Number.isInteger(t) ? String(t) : t.toFixed(1);
      svg.appendChild(lbl);
    });

    svg.appendChild(svgEl("rect", {
      x: M.left, y: M.top, width: PW, height: PH,
      fill: "none", stroke: "#cbd5e1", "stroke-width": 1
    }));

    if (spec.vLines) {
      spec.vLines.forEach(function(vl) {
        if (vl.x < xAxis.min || vl.x > xAxis.max) return;
        var x = xScale(vl.x);
        svg.appendChild(svgEl("line", {
          x1: x, x2: x, y1: M.top, y2: M.top + PH,
          stroke: vl.color, "stroke-width": 1.4, "stroke-dasharray": "5 4"
        }));
        var alignRight = vl.side === "right";
        var txt = svgEl("text", {
          x: alignRight ? (x + 4) : (x - 4), y: M.top + 12,
          "text-anchor": alignRight ? "start" : "end",
          fill: vl.color, "font-size": 10, "font-weight": 700, "font-family": font
        });
        txt.textContent = vl.label;
        svg.appendChild(txt);
      });
    }

    if (spec.hLines) {
      spec.hLines.forEach(function(hl) {
        if (hl.y < yAxis.min || hl.y > yAxis.max) return;
        var y = yScale(hl.y);
        svg.appendChild(svgEl("line", {
          x1: M.left, x2: M.left + PW, y1: y, y2: y,
          stroke: hl.color, "stroke-width": 1.3, "stroke-dasharray": "5 4"
        }));
        if (hl.label) {
          var txt = svgEl("text", {
            x: M.left + PW - 4, y: hl.below ? (y + 12) : (y - 4), "text-anchor": "end",
            fill: hl.color, "font-size": 10, "font-weight": 700, "font-family": font
          });
          txt.textContent = hl.label;
          svg.appendChild(txt);
        }
      });
    }

    seriesList.forEach(function(s) {
      if (!s.pts.length) return;
      var d = s.pts.map(function(p, i) {
        return (i === 0 ? "M" : "L") + xScale(p.x).toFixed(2) + " " + yScale(p.y).toFixed(2);
      }).join(" ");
      var isSelected = s.run.run_id === state.selectedId;
      svg.appendChild(svgEl("path", {
        d: d, fill: "none", stroke: s.color,
        "stroke-width": isSelected ? 2.6 : 1.8,
        "stroke-linejoin": "round", "stroke-linecap": "round",
        opacity: isSelected || !state.selectedId ? 1 : 0.72
      }));
    });

    var xTitle = svgEl("text", {
      x: M.left + PW / 2, y: H - 6, "text-anchor": "middle",
      fill: "#334155", "font-size": 12, "font-weight": 600, "font-family": "system-ui, sans-serif"
    });
    xTitle.textContent = spec.xLabel;
    svg.appendChild(xTitle);

    var yTitle = svgEl("text", {
      x: 15, y: M.top + PH / 2, "text-anchor": "middle",
      transform: "rotate(-90 15 " + (M.top + PH / 2) + ")",
      fill: "#334155", "font-size": 12, "font-weight": 600, "font-family": "system-ui, sans-serif"
    });
    yTitle.textContent = spec.yLabel;
    svg.appendChild(yTitle);

    var hoverLayer = svgEl("g", { class: "hover-layer" });
    var crosshair = svgEl("line", {
      x1: 0, x2: 0, y1: M.top, y2: M.top + PH,
      stroke: "#0f172a", "stroke-width": 1, "stroke-dasharray": "3 3", visibility: "hidden"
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
        dotGroup.appendChild(svgEl("circle", {
          cx: xScale(best.x), cy: yScale(best.y), r: 4,
          fill: s.color, stroke: "#ffffff", "stroke-width": 1.5
        }));
        rowsHtml.push(
          '<div class="tooltip-row"><span><span class="series-dot" style="background:' + s.color + '"></span>' +
          escHtml(s.run.run_id) + '</span><span>' + spec.fmtY(best.y) + ' (' + best.ph + ')</span></div>'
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
    var W = 760, H = 285;
    var M = { left: 60, right: 20, top: 24, bottom: 52 };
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

    yAxis.ticks.forEach(function(t) {
      var y = yScale(t);
      if (y < M.top - 1 || y > M.top + PH + 1) return;
      svg.appendChild(svgEl("line", {
        x1: M.left, x2: M.left + PW, y1: y, y2: y,
        stroke: t === 0 ? "#0f172a" : "#e2e8f0",
        "stroke-width": t === 0 ? 1.5 : 1
      }));
      var lbl = svgEl("text", {
        x: M.left - 8, y: y + 4, "text-anchor": "end",
        fill: "#475569", "font-size": 11, "font-family": font
      });
      lbl.textContent = (t > 0 ? "+" : "") + Math.round(t);
      svg.appendChild(lbl);
    });

    svg.appendChild(svgEl("rect", {
      x: M.left, y: M.top, width: PW, height: PH,
      fill: "none", stroke: "#cbd5e1", "stroke-width": 1
    }));

    var legY = 12;
    svg.appendChild(svgEl("rect", { x: M.left, y: legY - 8, width: 10, height: 10, fill: "#2563eb", rx: 2 }));
    var lt1 = svgEl("text", { x: M.left + 15, y: legY + 1, fill: "#334155", "font-size": 11, "font-family": "system-ui, sans-serif" });
    lt1.textContent = "Robot odometry";
    svg.appendChild(lt1);
    svg.appendChild(svgEl("rect", { x: M.left + 125, y: legY - 8, width: 10, height: 10, fill: "#ea580c", rx: 2 }));
    var lt2 = svgEl("text", { x: M.left + 140, y: legY + 1, fill: "#334155", "font-size": 11, "font-family": "system-ui, sans-serif" });
    lt2.textContent = "Manual tape";
    svg.appendChild(lt2);
    if (omittedAborted > 0) {
      var lt3 = svgEl("text", { x: M.left + PW, y: legY + 1, "text-anchor": "end", fill: "#64748b", "font-size": 10, "font-family": font });
      lt3.textContent = omittedAborted + " aborted run" + (omittedAborted > 1 ? "s" : "") + " omitted from scale";
      svg.appendChild(lt3);
    }

    var n = Math.max(1, visibleRuns.length);
    var slotW = PW / n;
    var barW = Math.min(28, Math.max(8, slotW * 0.3));
    var y0 = yScale(0);

    visibleRuns.forEach(function(r, idx) {
      var cx = M.left + slotW * (idx + 0.5);
      var hasManual = r.manual_end_mm !== null;
      var robX = hasManual ? (cx - barW - 2) : (cx - barW / 2);
      var robY = yScale(r.robot_end_mm);
      var robBar = svgEl("rect", {
        x: robX, y: Math.min(y0, robY), width: barW, height: Math.max(2, Math.abs(robY - y0)),
        fill: "#2563eb", rx: 2, opacity: 0.9
      });
      svg.appendChild(robBar);

      if (hasManual) {
        var manY = yScale(r.manual_end_mm);
        var manBar = svgEl("rect", {
          x: cx + 2, y: Math.min(y0, manY), width: barW, height: Math.max(2, Math.abs(manY - y0)),
          fill: "#ea580c", rx: 2, opacity: 0.9
        });
        svg.appendChild(manBar);
      }

      var label = svgEl("text", {
        x: cx, y: M.top + PH + 16, "text-anchor": "middle",
        fill: "#334155", "font-size": 11, "font-family": font
      });
      label.textContent = r.run_id.length > 10 ? r.run_id.slice(0, 9) + "…" : r.run_id;
      svg.appendChild(label);

      var hit = svgEl("rect", {
        x: M.left + slotW * idx, y: M.top, width: slotW, height: PH,
        fill: "transparent"
      });
      hit.addEventListener("mousemove", function(ev) {
        var rows = [
          '<div class="tooltip-row"><span>Robot end</span><span>' + fmtNum(r.robot_end_mm, 1, true) + ' mm</span></div>'
        ];
        if (hasManual) {
          rows.push('<div class="tooltip-row"><span>Manual end</span><span>' + fmtNum(r.manual_end_mm, 1, true) + ' mm</span></div>');
          rows.push('<div class="tooltip-row"><span>Odo error</span><span>' + fmtNum(r.odometry_error_mm, 1, true) + ' mm</span></div>');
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
      fill: "#334155", "font-size": 12, "font-weight": 600, "font-family": "system-ui, sans-serif"
    });
    yTitle.textContent = "Offset from finish (mm)";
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
      { x: cfg.target_dist_mm / 1000, label: (cfg.target_dist_mm / 1000).toFixed(2) + "m cutoff", color: "#d97706", side: "left" },
      { x: cfg.track_length_mm / 1000, label: (cfg.track_length_mm / 1000).toFixed(1) + "m finish", color: "#059669", side: "right" }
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
          includeY: [-cfg.coast_drift_thresh - 50, cfg.coast_drift_thresh + 50],
          bands: [{ y0: -cfg.line_centered_thresh, y1: cfg.line_centered_thresh, fill: "#22c55e", opacity: 0.14 }],
          hLines: [
            { y: cfg.coast_drift_thresh, label: "+" + cfg.coast_drift_thresh + " nudge", color: "#ea580c" },
            { y: -cfg.coast_drift_thresh, label: "-" + cfg.coast_drift_thresh + " nudge", color: "#ea580c" }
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
          includeY: [-cfg.steer_max_pct - 2, cfg.steer_max_pct + 2],
          hLines: [
            { y: cfg.steer_max_pct, label: "+" + cfg.steer_max_pct + "% sat", color: "#dc2626" },
            { y: -cfg.steer_max_pct, label: "-" + cfg.steer_max_pct + "% sat", color: "#dc2626" }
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
          includeY: [cfg.track_length_mm / 1000],
          hLines: [
            { y: cfg.target_dist_mm / 1000, label: (cfg.target_dist_mm / 1000).toFixed(2) + "m cutoff", color: "#d97706", below: true },
            { y: cfg.track_length_mm / 1000, label: (cfg.track_length_mm / 1000).toFixed(1) + "m finish", color: "#059669" }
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
            return '<span class="legend-item"><span class="series-dot" style="background:' + colorMap[r.run_id] + '"></span>' + escHtml(r.run_id) + '</span>';
          }).join("")
        : '<span style="color:var(--muted);font-size:12px">No runs selected</span>';
    }
  }

  function renderInspector() {
    var box = document.getElementById("inspector-body");
    var heading = document.getElementById("inspector-title");
    if (!box || !heading) return;
    var run = DATA.runs.find(function(r) { return r.run_id === state.selectedId; }) || DATA.runs[0];
    if (!run) {
      heading.textContent = "Run Inspector";
      box.innerHTML = "<p>Select a run from the table above.</p>";
      return;
    }
    heading.innerHTML = "Run Inspector: <code>" + escHtml(run.run_id) + '</code> <span class="badge badge-' + run.status + '">' + escHtml(run.status) + "</span>";
    function kv(k, v) {
      return '<div class="kv-row"><span class="kv-key">' + escHtml(k) + '</span><span class="kv-val">' + escHtml(v) + "</span></div>";
    }
    box.innerHTML =
      '<div class="inspector-grid">' +
        '<div class="inspector-group"><h4>Timing &amp; Speed</h4>' +
          kv("10 m finish time", run.finish_time_ms !== null ? (run.finish_time_ms / 1000).toFixed(3) + " s" : "short") +
          kv("Active / logged", (run.active_time_ms / 1000).toFixed(2) + " s / " + (run.logged_time_ms / 1000).toFixed(2) + " s") +
          kv("Drive / coast time", (run.drive_time_ms / 1000).toFixed(2) + " s / " + (run.coast_time_ms / 1000).toFixed(2) + " s") +
          kv("Peak speed", (run.peak_speed_mm_s / 1000).toFixed(2) + " m/s @ " + (run.peak_speed_t_ms / 1000).toFixed(2) + " s") +
          kv("Avg / drive speed", (run.avg_speed_mm_s / 1000).toFixed(2) + " / " + (run.avg_drive_speed_mm_s / 1000).toFixed(2) + " m/s") +
          kv("90% rise time", run.rise_time_90_ms !== null ? run.rise_time_90_ms.toFixed(0) + " ms" : "-") +
          kv("Peak accel / coast decel", run.peak_accel_m_s2.toFixed(2) + " / " + (run.coast_decel_m_s2 !== null ? run.coast_decel_m_s2.toFixed(2) : "-") + " m/s²") +
        "</div>" +
        '<div class="inspector-group"><h4>Distance &amp; Odometry</h4>' +
          kv("Total distance", run.total_distance_mm.toFixed(1) + " mm") +
          kv("Drive / coast dist", run.drive_distance_mm.toFixed(0) + " / " + run.coast_distance_mm.toFixed(0) + " mm") +
          kv("Robot end offset", fmtNum(run.robot_end_mm, 1, true) + " mm") +
          kv("Manual end offset", run.manual_end_mm !== null ? fmtNum(run.manual_end_mm, 1, true) + " mm" : "-") +
          kv("Odometry error", run.odometry_error_mm !== null ? fmtNum(run.odometry_error_mm, 1, true) + " mm" : "-") +
          kv("Effective slip", run.effective_slip_pct !== null ? fmtNum(run.effective_slip_pct, 2, true) + "%" : "-") +
        "</div>" +
        '<div class="inspector-group"><h4>Line &amp; Steering</h4>' +
          kv("Line RMS / bias", run.line_rms.toFixed(1) + " / " + fmtNum(run.line_mean_bias, 1, true)) +
          kv("Max |line_pos|", String(run.line_max_abs)) +
          kv("Centered (<200)", run.line_centered_pct.toFixed(1) + "%") +
          kv("Coast nudge (>=400)", run.line_coast_nudge_pct !== null ? run.line_coast_nudge_pct.toFixed(1) + "%" : "-") +
          kv("Steer RMS / max", run.steer_rms_pct.toFixed(1) + "% / " + run.steer_max_pct.toFixed(1) + "%") +
          kv("Steer saturation", run.steer_sat_pct.toFixed(1) + "%") +
          kv("Steer reversals", run.steer_reversals_per_s.toFixed(2) + " /s") +
        "</div>" +
        '<div class="inspector-group"><h4>Encoders, Light &amp; Meta</h4>' +
          kv("Final enc1 / enc2", run.final_enc1 + " / " + run.final_enc2) +
          kv("Wheel diff", fmtNum(run.wheel_diff_mm, 1, true) + " mm (" + fmtNum(run.wheel_diff_pct, 2, true) + "%)") +
          kv("Logged samples", run.sample_count + " / " + DATA.config.log_max_samples) +
          kv("Light start / min / max", run.light_start + " / " + run.light_min + " / " + run.light_max) +
          kv("Captured / port", (run.captured_at || "-") + " / " + (run.port || "-")) +
          kv("Notes", run.notes || "-") +
        "</div>" +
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
      return (
        '<tr class="' + selClass + '" data-run="' + escHtml(r.run_id) + '">' +
          '<td><input type="checkbox" class="run-toggle" data-run="' + escHtml(r.run_id) + '" ' + checked + '></td>' +
          '<td><span class="series-dot" style="background:' + colorMap[r.run_id] + '"></span><strong>' + escHtml(r.run_id) + '</strong></td>' +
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
        '<section class="warnings-banner"><strong>Parse warnings (' + DATA.warnings.length + '):</strong><ul>' +
        DATA.warnings.map(function(w) {
          return "<li><code>" + escHtml(w.file) + "</code>: " + escHtml(w.reason) + "</li>";
        }).join("") +
        "</ul></section>"
      );
    }

    if (!DATA.runs.length) {
      document.getElementById("header-actions").style.display = "none";
      htmlParts.push(
        '<section class="card empty-state">' +
          '<h2>No telemetry runs found yet</h2>' +
          '<p>Capture a run directly from the Tachyon robot over USB serial or drop raw <code>.txt</code> dumps into <code>data/runs/</code>, then rerun analysis.</p>' +
          '<pre>python tools/photofinish.py capture --rebuild\npython tools/photofinish.py analyze data/runs --open</pre>' +
        "</section>"
      );
      app.innerHTML = htmlParts.join("");
      return;
    }

    var s = DATA.summary;
    var cfg = DATA.config;
    var bestVal = s.best_finish ? (s.best_finish.finish_time_ms / 1000).toFixed(3) + " s" : "-";
    var bestSub = s.best_finish ? ("Fastest: " + s.best_finish.run_id) : "No run reached 10.0 m";
    var offsetPrimary = s.manual_end_mm
      ? (fmtStats(s.manual_end_mm, 1, 0, true) + " mm")
      : (fmtStats(s.robot_end_mm, 1, 0, true) + " mm");
    var offsetSub = s.manual_end_mm
      ? ("Manual (" + s.manual_end_mm.count + ") | Robot: " + fmtStats(s.robot_end_mm, 1, 0, true) + " mm")
      : "Robot odometry (add manual.csv for tape)";
    var calVal = s.recommended_target_dist_mm !== null ? (s.recommended_target_dist_mm + " mm") : "-";
    var calDelta = s.recommended_target_dist_mm !== null ? (s.recommended_target_dist_mm - cfg.target_dist_mm) : 0;
    var calSub = s.recommended_target_dist_mm !== null
      ? ("Now " + cfg.target_dist_mm + " mm (" + (calDelta >= 0 ? "+" : "") + calDelta + " mm, " + s.recommendation_basis + ")")
      : "No completed runs";

    htmlParts.push(
      '<section class="kpi-grid">' +
        '<div class="kpi-card"><div class="kpi-label">Runs</div><div class="kpi-value">' + s.completed_runs + ' / ' + s.total_runs + '</div><div class="kpi-sub">Completed (' + s.aborted_runs + ' aborted, ' + s.truncated_runs + ' truncated)</div></div>' +
        '<div class="kpi-card"><div class="kpi-label">Best 10 m Time</div><div class="kpi-value">' + escHtml(bestVal) + '</div><div class="kpi-sub">' + escHtml(bestSub) + '</div></div>' +
        '<div class="kpi-card"><div class="kpi-label">Mean Stop Offset</div><div class="kpi-value">' + escHtml(offsetPrimary) + '</div><div class="kpi-sub">' + escHtml(offsetSub) + '</div></div>' +
        '<div class="kpi-card"><div class="kpi-label">Mean Line RMS</div><div class="kpi-value">' + escHtml(fmtStats(s.line_rms, 1, 0, false)) + '</div><div class="kpi-sub">Peak speed: ' + escHtml(fmtStats(s.peak_speed_mm_s, 0.001, 2, false)) + ' m/s</div></div>' +
        '<div class="kpi-card"><div class="kpi-label">Calibration Hint (TARGET_DIST_MM)</div><div class="kpi-value">' + escHtml(calVal) + '</div><div class="kpi-sub">' + escHtml(calSub) + '</div></div>' +
      "</section>"
    );

    htmlParts.push(
      '<section class="card">' +
        '<div class="card-header"><h2>Run Comparison</h2>' +
          '<div class="controls-bar">' +
            '<button type="button" class="btn-light active" data-filter="all">All</button>' +
            '<button type="button" class="btn-light" data-filter="completed">Completed</button>' +
            '<input type="search" class="input-search" id="run-search" placeholder="Filter run or notes...">' +
            '<button type="button" class="btn-light" id="btn-sel-all">Select All</button>' +
            '<button type="button" class="btn-light" id="btn-sel-none">None</button>' +
          '</div>' +
        '</div>' +
        '<div class="table-wrap"><table class="runs-table"><thead><tr>' +
          '<th>Show</th>' +
          '<th data-sort="run_id">Run</th>' +
          '<th data-sort="status">Status</th>' +
          '<th class="num" data-sort="finish_time_ms">10 m (s)</th>' +
          '<th class="num" data-sort="peak_speed_mm_s">Peak (m/s)</th>' +
          '<th class="num" data-sort="total_distance_mm">Dist (mm)</th>' +
          '<th class="num" data-sort="coast_distance_mm">Coast (mm)</th>' +
          '<th class="num" data-sort="robot_end_mm">Robot End (mm)</th>' +
          '<th class="num" data-sort="manual_end_mm">Manual End (mm)</th>' +
          '<th class="num" data-sort="odometry_error_mm">Odo Err (mm)</th>' +
          '<th class="num" data-sort="line_rms">Line RMS</th>' +
          '<th class="num" data-sort="wheel_diff_mm">Wheel Diff (mm)</th>' +
          '<th data-sort="notes">Notes</th>' +
        '</tr></thead><tbody id="runs-tbody"></tbody></table></div>' +
      "</section>"
    );

    function chartCard(title, divId, filename) {
      return (
        '<div class="card">' +
          '<div class="card-header"><h3>' + escHtml(title) + '</h3>' +
            '<button type="button" class="btn-light svg-dl" data-chart="' + divId + '" data-file="' + filename + '">Download SVG</button>' +
          '</div>' +
          '<div class="chart-wrap" id="' + divId + '"></div>' +
        '</div>'
      );
    }

    htmlParts.push(
      '<section class="charts-toolbar">' +
        '<div class="controls-bar">' +
          '<span style="font-weight:700;font-size:13px">Trajectory X-Axis:</span>' +
          '<button type="button" class="btn-light active" data-xmode="dist">Distance (m)</button>' +
          '<button type="button" class="btn-light" data-xmode="time">Time (s)</button>' +
        '</div>' +
        '<div class="legend-list" id="chart-legend"></div>' +
      "</section>"
    );

    htmlParts.push(
      '<section class="charts-grid">' +
        chartCard("Speed Profile (m/s)", "chart-speed", "speed_profile.svg") +
        chartCard("Central Line Deviation (line_pos)", "chart-line", "line_deviation.svg") +
        chartCard("PD Steering Effort (% duty)", "chart-steer", "pd_steering.svg") +
        chartCard("Wheel Differential (enc1 - enc2, mm)", "chart-wheel", "wheel_differential.svg") +
        chartCard("End-of-Track Stop Accuracy (mm from 10.0 m)", "chart-stop", "stop_accuracy.svg") +
        chartCard("Distance vs. Time (m)", "chart-dist-time", "distance_vs_time.svg") +
      "</section>"
    );

    htmlParts.push(
      '<details class="card">' +
        '<summary><span class="summary-label">Start-Light Sensor (light ADC)</span>' +
          '<button type="button" class="btn-light svg-dl" data-chart="chart-light" data-file="start_light.svg">Download SVG</button>' +
        '</summary>' +
        '<div class="chart-wrap" id="chart-light"></div>' +
      "</details>"
    );

    htmlParts.push(
      '<section class="card">' +
        '<div class="card-header"><h2 id="inspector-title">Run Inspector</h2></div>' +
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
