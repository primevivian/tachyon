from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from pathlib import Path

CSV_HEADER = "t_ms,speed_mm_s,enc1,enc2,line_pos,pd_steer,light"
CSV_COLUMNS = ("t_ms", "speed_mm_s", "enc1", "enc2", "line_pos", "pd_steer", "light")
NO_LOG_DATA_MARKER = "no log data"


@dataclass(frozen=True)
class TrackConfig:
    wheel_circ_tenths_mm: float = 2042.0
    wheel_cpr: int = 338
    target_dist_mm: int = 9250
    track_length_mm: int = 10000
    coast_drift_thresh: int = 400
    line_centered_thresh: int = 200
    steer_max: int = 400
    log_max_samples: int = 109
    log_period_ms: int = 100
    launch_ramp_ms: int = 200

    @property
    def wheel_circ_mm(self) -> float:
        return self.wheel_circ_tenths_mm / 10.0

    @property
    def mm_per_edge(self) -> float:
        return self.wheel_circ_mm / self.wheel_cpr


class Phase(Enum):
    DRIVE = "drive"
    COAST = "coast"
    STOPPED = "stopped"


class RunStatus(Enum):
    COMPLETED = "completed"
    ABORTED = "aborted"
    TRUNCATED = "truncated"


@dataclass(frozen=True)
class Sample:
    t_ms: int
    speed_mm_s: int
    enc1: int
    enc2: int
    line_pos: int
    pd_steer: int
    light: int


@dataclass(frozen=True)
class DerivedSample:
    sample: Sample
    dist_mm: float
    dist_m1_mm: float
    dist_m2_mm: float
    wheel_diff_mm: float
    phase: Phase


@dataclass(frozen=True)
class RunMetadata:
    manual_end_mm: float | None = None
    notes: str = ""
    captured_at: str = ""
    port: str = ""


@dataclass(frozen=True)
class ParsedRun:
    run_id: str
    path: Path
    samples: tuple[Sample, ...]
    metadata: RunMetadata = RunMetadata()


@dataclass(frozen=True)
class ParseWarning:
    path: Path
    reason: str


@dataclass(frozen=True)
class RunMetrics:
    run_id: str
    path: Path
    status: RunStatus
    metadata: RunMetadata
    sample_count: int
    derived_samples: tuple[DerivedSample, ...]
    total_distance_mm: float
    drive_distance_mm: float
    coast_distance_mm: float
    robot_end_mm: float
    manual_end_mm: float | None
    odometry_error_mm: float | None
    effective_slip_pct: float | None
    active_time_ms: int
    logged_time_ms: int
    drive_time_ms: int
    coast_time_ms: int
    finish_time_ms: float | None
    peak_speed_mm_s: int
    peak_speed_t_ms: int
    avg_speed_mm_s: float
    avg_drive_speed_mm_s: float
    rise_time_90_ms: float | None
    peak_accel_m_s2: float
    coast_decel_m_s2: float | None
    line_rms: float
    line_mean_bias: float
    line_max_abs: int
    line_centered_pct: float
    line_coast_nudge_pct: float | None
    steer_rms_pct: float
    steer_max_pct: float
    steer_sat_pct: float
    steer_reversals_per_s: float
    wheel_diff_mm: float
    wheel_diff_pct: float
    final_enc1: int
    final_enc2: int
    light_start: int
    light_min: int
    light_max: int


@dataclass(frozen=True)
class MetricStats:
    count: int
    mean: float
    stdev: float
    min_val: float
    max_val: float


@dataclass(frozen=True)
class FleetSummary:
    total_runs: int
    completed_runs: int
    aborted_runs: int
    truncated_runs: int
    pool_basis: str
    finish_time_ms: MetricStats | None
    active_time_ms: MetricStats | None
    peak_speed_mm_s: MetricStats | None
    avg_speed_mm_s: MetricStats | None
    total_distance_mm: MetricStats | None
    coast_distance_mm: MetricStats | None
    robot_end_mm: MetricStats | None
    manual_end_mm: MetricStats | None
    odometry_error_mm: MetricStats | None
    line_rms: MetricStats | None
    wheel_diff_mm: MetricStats | None
    recommended_target_dist_mm: int | None
    recommendation_basis: str
