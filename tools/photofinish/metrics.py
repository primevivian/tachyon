from __future__ import annotations

import math
import statistics
from collections.abc import Sequence

from photofinish.models import (
    DerivedSample,
    FleetSummary,
    MetricStats,
    ParsedRun,
    Phase,
    RunMetrics,
    RunStatus,
    TrackConfig,
)


def _compute_stats(values: Sequence[float]) -> MetricStats | None:
    if not values:
        return None
    mean = statistics.fmean(values)
    stdev = statistics.stdev(values) if len(values) >= 2 else 0.0
    return MetricStats(
        count=len(values),
        mean=mean,
        stdev=stdev,
        min_val=min(values),
        max_val=max(values),
    )


def _interpolate_crossing(
    xs: Sequence[float],
    ys: Sequence[float],
    threshold: float,
) -> float | None:
    for idx, y in enumerate(ys):
        if y >= threshold:
            if idx == 0:
                return float(xs[0])
            y0, y1 = ys[idx - 1], y
            x0, x1 = xs[idx - 1], xs[idx]
            if y1 <= y0:
                return float(x1)
            frac = (threshold - y0) / (y1 - y0)
            return x0 + frac * (x1 - x0)
    return None


def analyze_run(run: ParsedRun, config: TrackConfig = TrackConfig()) -> RunMetrics:
    samples = run.samples
    if not samples:
        raise ValueError(f"Run '{run.run_id}' has no samples")

    mm_per_edge = config.mm_per_edge
    dist_m1 = [s.enc1 * mm_per_edge for s in samples]
    dist_m2 = [s.enc2 * mm_per_edge for s in samples]
    dists = [((s.enc1 + s.enc2) / 2.0) * mm_per_edge for s in samples]

    active_end_idx = 0
    for idx in range(1, len(samples)):
        if samples[idx].enc1 > samples[idx - 1].enc1 or samples[idx].enc2 > samples[idx - 1].enc2:
            active_end_idx = idx

    drive_cutoff_idx: int | None = None
    for idx, dist in enumerate(dists):
        if dist >= config.target_dist_mm:
            drive_cutoff_idx = idx
            break

    derived: list[DerivedSample] = []
    for idx, sample in enumerate(samples):
        if idx > active_end_idx:
            phase = Phase.STOPPED
        elif drive_cutoff_idx is None or idx < drive_cutoff_idx:
            phase = Phase.DRIVE
        else:
            phase = Phase.COAST
        derived.append(
            DerivedSample(
                sample=sample,
                dist_mm=dists[idx],
                dist_m1_mm=dist_m1[idx],
                dist_m2_mm=dist_m2[idx],
                wheel_diff_mm=dist_m1[idx] - dist_m2[idx],
                phase=phase,
            )
        )

    total_distance_mm = dists[-1]
    last_moving = samples[-1].speed_mm_s > 0 or (
        len(samples) >= 2
        and (samples[-1].enc1 > samples[-2].enc1 or samples[-1].enc2 > samples[-2].enc2)
    )
    if len(samples) >= config.log_max_samples and last_moving:
        status = RunStatus.TRUNCATED
    elif total_distance_mm >= config.target_dist_mm:
        status = RunStatus.COMPLETED
    else:
        status = RunStatus.ABORTED

    active_samples = derived[: active_end_idx + 1]
    drive_samples = [d for d in derived if d.phase is Phase.DRIVE]
    coast_samples = [d for d in derived if d.phase is Phase.COAST]

    drive_distance_mm = drive_samples[-1].dist_mm if drive_samples else 0.0
    coast_distance_mm = max(0.0, total_distance_mm - drive_distance_mm)
    robot_end_mm = total_distance_mm - config.track_length_mm
    manual_end_mm = run.metadata.manual_end_mm

    odometry_error_mm: float | None = None
    effective_slip_pct: float | None = None
    if manual_end_mm is not None:
        odometry_error_mm = robot_end_mm - manual_end_mm
        actual_dist_mm = config.track_length_mm + manual_end_mm
        if actual_dist_mm > 0.0:
            effective_slip_pct = (total_distance_mm - actual_dist_mm) / actual_dist_mm * 100.0

    active_time_ms = samples[active_end_idx].t_ms
    logged_time_ms = samples[-1].t_ms
    drive_time_ms = drive_samples[-1].sample.t_ms if drive_samples else 0
    coast_time_ms = max(0, active_time_ms - drive_time_ms)
    times = [float(s.t_ms) for s in samples]
    finish_time_ms = _interpolate_crossing(times, dists, float(config.track_length_mm))

    peak_speed_mm_s = max(s.speed_mm_s for s in samples)
    peak_speed_t_ms = next(s.t_ms for s in samples if s.speed_mm_s == peak_speed_mm_s)
    avg_speed_mm_s = total_distance_mm / (active_time_ms / 1000.0) if active_time_ms > 0 else 0.0
    avg_drive_speed_mm_s = (
        drive_distance_mm / (drive_time_ms / 1000.0) if drive_time_ms > 0 else 0.0
    )

    rise_time_90_ms: float | None = None
    if peak_speed_mm_s > 0:
        speeds = [float(s.speed_mm_s) for s in samples]
        rise_time_90_ms = _interpolate_crossing(times, speeds, 0.9 * peak_speed_mm_s)

    peak_accel_m_s2 = 0.0
    for idx in range(1, len(samples)):
        dt_ms = samples[idx].t_ms - samples[idx - 1].t_ms
        if dt_ms > 0:
            accel = (samples[idx].speed_mm_s - samples[idx - 1].speed_mm_s) / dt_ms
            if accel > peak_accel_m_s2:
                peak_accel_m_s2 = accel

    coast_decel_m_s2: float | None = None
    if coast_time_ms > 0 and drive_samples:
        cutoff_speed_mm_s = drive_samples[-1].sample.speed_mm_s
        coast_decel_m_s2 = cutoff_speed_mm_s / coast_time_ms

    active_line = [d.sample.line_pos for d in active_samples]
    line_rms = math.sqrt(sum(p * p for p in active_line) / len(active_line))
    line_mean_bias = sum(active_line) / len(active_line)
    line_max_abs = max(abs(p) for p in active_line)
    line_centered_pct = (
        sum(1 for p in active_line if abs(p) < config.line_centered_thresh)
        / len(active_line)
        * 100.0
    )
    line_coast_nudge_pct: float | None = None
    if coast_samples:
        nudge_hits = sum(
            1 for d in coast_samples if abs(d.sample.line_pos) >= config.coast_drift_thresh
        )
        line_coast_nudge_pct = nudge_hits / len(coast_samples) * 100.0

    drive_steers = [d.sample.pd_steer for d in drive_samples]
    if drive_steers:
        steer_rms_pct = math.sqrt(
            sum((v / 10.0) ** 2 for v in drive_steers) / len(drive_steers)
        )
        steer_max_pct = max(abs(v) / 10.0 for v in drive_steers)
        steer_sat_pct = (
            sum(1 for v in drive_steers if abs(v) >= config.steer_max)
            / len(drive_steers)
            * 100.0
        )
        reversals = 0
        prev_sign = 0
        for value in drive_steers:
            if value == 0:
                continue
            sign = 1 if value > 0 else -1
            if prev_sign != 0 and sign != prev_sign:
                reversals += 1
            prev_sign = sign
        steer_reversals_per_s = (
            reversals / (drive_time_ms / 1000.0) if drive_time_ms > 0 else 0.0
        )
    else:
        steer_rms_pct = 0.0
        steer_max_pct = 0.0
        steer_sat_pct = 0.0
        steer_reversals_per_s = 0.0

    final_enc1 = samples[-1].enc1
    final_enc2 = samples[-1].enc2
    wheel_diff_mm = (final_enc1 - final_enc2) * mm_per_edge
    avg_enc = (final_enc1 + final_enc2) / 2.0
    wheel_diff_pct = ((final_enc1 - final_enc2) / avg_enc * 100.0) if avg_enc > 0.0 else 0.0

    lights = [s.light for s in samples]

    return RunMetrics(
        run_id=run.run_id,
        path=run.path,
        status=status,
        metadata=run.metadata,
        sample_count=len(samples),
        derived_samples=tuple(derived),
        total_distance_mm=total_distance_mm,
        drive_distance_mm=drive_distance_mm,
        coast_distance_mm=coast_distance_mm,
        robot_end_mm=robot_end_mm,
        manual_end_mm=manual_end_mm,
        odometry_error_mm=odometry_error_mm,
        effective_slip_pct=effective_slip_pct,
        active_time_ms=active_time_ms,
        logged_time_ms=logged_time_ms,
        drive_time_ms=drive_time_ms,
        coast_time_ms=coast_time_ms,
        finish_time_ms=finish_time_ms,
        peak_speed_mm_s=peak_speed_mm_s,
        peak_speed_t_ms=peak_speed_t_ms,
        avg_speed_mm_s=avg_speed_mm_s,
        avg_drive_speed_mm_s=avg_drive_speed_mm_s,
        rise_time_90_ms=rise_time_90_ms,
        peak_accel_m_s2=peak_accel_m_s2,
        coast_decel_m_s2=coast_decel_m_s2,
        line_rms=line_rms,
        line_mean_bias=line_mean_bias,
        line_max_abs=line_max_abs,
        line_centered_pct=line_centered_pct,
        line_coast_nudge_pct=line_coast_nudge_pct,
        steer_rms_pct=steer_rms_pct,
        steer_max_pct=steer_max_pct,
        steer_sat_pct=steer_sat_pct,
        steer_reversals_per_s=steer_reversals_per_s,
        wheel_diff_mm=wheel_diff_mm,
        wheel_diff_pct=wheel_diff_pct,
        final_enc1=final_enc1,
        final_enc2=final_enc2,
        light_start=lights[0],
        light_min=min(lights),
        light_max=max(lights),
    )


def summarize_fleet(
    runs: Sequence[RunMetrics],
    config: TrackConfig = TrackConfig(),
) -> FleetSummary:
    completed = [r for r in runs if r.status is RunStatus.COMPLETED]
    aborted = sum(1 for r in runs if r.status is RunStatus.ABORTED)
    truncated = sum(1 for r in runs if r.status is RunStatus.TRUNCATED)

    if completed:
        pool = completed
        pool_basis = "completed"
    elif runs:
        pool = list(runs)
        pool_basis = "all"
    else:
        pool = []
        pool_basis = "none"

    finish_times = [r.finish_time_ms for r in pool if r.finish_time_ms is not None]
    manual_ends = [r.manual_end_mm for r in pool if r.manual_end_mm is not None]
    odo_errors = [r.odometry_error_mm for r in pool if r.odometry_error_mm is not None]

    recommended_target_dist_mm: int | None = None
    recommendation_basis = "none"
    if manual_ends:
        recommended_target_dist_mm = round(config.target_dist_mm - statistics.fmean(manual_ends))
        recommendation_basis = "manual"
    elif pool:
        recommended_target_dist_mm = round(
            config.target_dist_mm - statistics.fmean([r.robot_end_mm for r in pool])
        )
        recommendation_basis = "robot"

    return FleetSummary(
        total_runs=len(runs),
        completed_runs=len(completed),
        aborted_runs=aborted,
        truncated_runs=truncated,
        pool_basis=pool_basis,
        finish_time_ms=_compute_stats(finish_times),
        active_time_ms=_compute_stats([float(r.active_time_ms) for r in pool]),
        peak_speed_mm_s=_compute_stats([float(r.peak_speed_mm_s) for r in pool]),
        avg_speed_mm_s=_compute_stats([r.avg_speed_mm_s for r in pool]),
        total_distance_mm=_compute_stats([r.total_distance_mm for r in pool]),
        coast_distance_mm=_compute_stats([r.coast_distance_mm for r in pool]),
        robot_end_mm=_compute_stats([r.robot_end_mm for r in pool]),
        manual_end_mm=_compute_stats(manual_ends),
        odometry_error_mm=_compute_stats(odo_errors),
        line_rms=_compute_stats([r.line_rms for r in pool]),
        wheel_diff_mm=_compute_stats([r.wheel_diff_mm for r in pool]),
        recommended_target_dist_mm=recommended_target_dist_mm,
        recommendation_basis=recommendation_basis,
    )
