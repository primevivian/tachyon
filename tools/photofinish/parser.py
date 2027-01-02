from __future__ import annotations

import csv
import re
from collections.abc import Collection
from pathlib import Path

from photofinish.models import (
    CSV_HEADER,
    NO_LOG_DATA_MARKER,
    ParsedRun,
    ParseWarning,
    RunMetadata,
    Sample,
)

_ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
_NAT_SPLIT_RE = re.compile(r"(\d+)")
_SUPPORTED_SUFFIXES = frozenset({".txt", ".csv"})
_IGNORED_NAMES = frozenset({"manual.csv", "summary.csv", "photofinish_summary.csv"})
_SUMMARY_CSV_PREFIX = "run_id,status,"


def natural_sort_key(text: str) -> tuple[object, ...]:
    parts = _NAT_SPLIT_RE.split(text.lower())
    return tuple((0, int(p)) if p.isdigit() else (1, p) for p in parts if p)


def _clean_line(line: str) -> str:
    cleaned = _ANSI_ESCAPE_RE.sub("", line).replace("\x00", "")
    return cleaned.strip()


def _parse_optional_float(raw: str) -> float | None:
    text = raw.strip()
    if not text:
        return None
    if "," in text and "." not in text:
        text = text.replace(",", ".")
    try:
        return float(text)
    except ValueError:
        return None


def _parse_sample_row(line: str) -> Sample | None:
    parts = line.split(",")
    if len(parts) != 7:
        return None
    try:
        values = [int(p.strip()) for p in parts]
    except ValueError:
        return None
    return Sample(
        t_ms=values[0],
        speed_mm_s=values[1],
        enc1=values[2],
        enc2=values[3],
        line_pos=values[4],
        pd_steer=values[5],
        light=values[6],
    )


def _parse_comment_metadata(lines: list[str]) -> RunMetadata:
    manual_end_mm: float | None = None
    manual_end_cm: float | None = None
    notes = ""
    captured_at = ""
    port = ""

    for raw_line in lines:
        line = _clean_line(raw_line)
        if not line.startswith("#"):
            continue
        body = line[1:].strip()
        if ":" not in body:
            continue
        key_raw, value_raw = body.split(":", 1)
        key = key_raw.strip().lower().replace("-", "_").replace(" ", "_")
        value = value_raw.strip()
        if not value:
            continue
        if key == "manual_end_mm":
            parsed = _parse_optional_float(value)
            if parsed is not None:
                manual_end_mm = parsed
        elif key == "manual_end_cm":
            parsed = _parse_optional_float(value)
            if parsed is not None:
                manual_end_cm = parsed
        elif key == "notes":
            notes = value
        elif key == "captured_at":
            captured_at = value
        elif key == "port":
            port = value

    if manual_end_mm is None and manual_end_cm is not None:
        manual_end_mm = manual_end_cm * 10.0

    return RunMetadata(
        manual_end_mm=manual_end_mm,
        notes=notes,
        captured_at=captured_at,
        port=port,
    )


def _is_generated_summary_csv(path: Path) -> bool:
    if path.suffix.lower() != ".csv":
        return False
    try:
        with path.open("r", encoding="utf-8-sig", errors="replace") as fh:
            for _ in range(5):
                line = fh.readline()
                if not line:
                    break
                stripped = line.strip().lower()
                if stripped:
                    return stripped.startswith(_SUMMARY_CSV_PREFIX)
    except OSError:
        return False
    return False


def _discover_run_files(runs_dir: Path, ignore_paths: Collection[Path] = ()) -> list[Path]:
    if not runs_dir.is_dir():
        return []
    ignored_resolved = {p.resolve() for p in ignore_paths}
    candidates: list[Path] = []
    for entry in runs_dir.iterdir():
        if not entry.is_file():
            continue
        name = entry.name
        if name.startswith(".") or name.lower() in _IGNORED_NAMES:
            continue
        if entry.suffix.lower() not in _SUPPORTED_SUFFIXES:
            continue
        if entry.resolve() in ignored_resolved:
            continue
        if _is_generated_summary_csv(entry):
            continue
        candidates.append(entry)
    candidates.sort(key=lambda p: natural_sort_key(p.name))
    return candidates


def _load_manual_overrides(
    runs_dir: Path,
) -> tuple[dict[str, tuple[float | None, str]], list[ParseWarning]]:
    manual_path = runs_dir / "manual.csv"
    if not manual_path.is_file():
        return {}, []

    overrides: dict[str, tuple[float | None, str]] = {}
    warnings: list[ParseWarning] = []
    try:
        with manual_path.open("r", encoding="utf-8-sig", newline="") as fh:
            reader = csv.DictReader(fh)
            if not reader.fieldnames:
                return {}, []
            norm_fields = {f.strip().lower(): f for f in reader.fieldnames if f}
            file_col = norm_fields.get("file") or norm_fields.get("run") or norm_fields.get("run_id")
            if not file_col:
                warnings.append(ParseWarning(manual_path, "Missing 'file' column in manual.csv"))
                return {}, warnings
            mm_col = norm_fields.get("manual_end_mm")
            cm_col = norm_fields.get("manual_end_cm")
            notes_col = norm_fields.get("notes")

            for row_num, row in enumerate(reader, start=2):
                raw_key = (row.get(file_col) or "").strip()
                if not raw_key or raw_key.startswith("#"):
                    continue
                manual_mm: float | None = None
                raw_mm = (row.get(mm_col) or "").strip() if mm_col else ""
                raw_cm = (row.get(cm_col) or "").strip() if cm_col else ""
                if raw_mm:
                    manual_mm = _parse_optional_float(raw_mm)
                    if manual_mm is None:
                        warnings.append(
                            ParseWarning(
                                manual_path,
                                f"Invalid manual_end_mm '{raw_mm}' on row {row_num}",
                            )
                        )
                elif raw_cm:
                    cm_val = _parse_optional_float(raw_cm)
                    if cm_val is None:
                        warnings.append(
                            ParseWarning(
                                manual_path,
                                f"Invalid manual_end_cm '{raw_cm}' on row {row_num}",
                            )
                        )
                    else:
                        manual_mm = cm_val * 10.0

                notes = (row.get(notes_col) or "").strip() if notes_col else ""
                overrides[raw_key] = (manual_mm, notes)
    except OSError as exc:
        warnings.append(ParseWarning(manual_path, f"Could not read manual.csv: {exc}"))
    return overrides, warnings


def _lookup_manual_override(
    path: Path,
    overrides: dict[str, tuple[float | None, str]],
) -> tuple[float | None, str] | None:
    for key in (path.name, path.stem):
        if key in overrides:
            return overrides[key]
    lower_map = {k.lower(): v for k, v in overrides.items()}
    for key in (path.name.lower(), path.stem.lower()):
        if key in lower_map:
            return lower_map[key]
    return None


def _merge_metadata(
    inline: RunMetadata,
    override: tuple[float | None, str] | None,
) -> RunMetadata:
    if override is None:
        return inline
    override_mm, override_notes = override
    return RunMetadata(
        manual_end_mm=override_mm if override_mm is not None else inline.manual_end_mm,
        notes=override_notes if override_notes else inline.notes,
        captured_at=inline.captured_at,
        port=inline.port,
    )


def parse_run_file(
    path: Path,
    manual_override: tuple[float | None, str] | None = None,
) -> tuple[ParsedRun | None, ParseWarning | None]:
    try:
        raw_text = path.read_text(encoding="utf-8-sig", errors="replace")
    except OSError as exc:
        return None, ParseWarning(path, f"Could not read file: {exc}")

    lines = raw_text.splitlines()
    header_idx: int | None = None
    saw_no_log_data = False

    for idx, raw_line in enumerate(lines):
        cleaned = _clean_line(raw_line)
        if not cleaned:
            continue
        if cleaned == CSV_HEADER or cleaned.endswith(CSV_HEADER):
            header_idx = idx
            break
        if cleaned.lower() == NO_LOG_DATA_MARKER:
            saw_no_log_data = True

    if header_idx is None:
        if saw_no_log_data:
            return None, ParseWarning(path, "Firmware reported 'no log data'")
        return None, ParseWarning(path, f"CSV header '{CSV_HEADER}' not found")

    inline_meta = _parse_comment_metadata(lines[:header_idx])
    samples: list[Sample] = []

    for raw_line in lines[header_idx + 1 :]:
        cleaned = _clean_line(raw_line)
        if not cleaned:
            if samples:
                break
            continue
        sample = _parse_sample_row(cleaned)
        if sample is None:
            if samples:
                break
            continue
        samples.append(sample)

    if not samples:
        return None, ParseWarning(path, "CSV header found but no valid telemetry rows followed")

    metadata = _merge_metadata(inline_meta, manual_override)
    return (
        ParsedRun(
            run_id=path.stem,
            path=path,
            samples=tuple(samples),
            metadata=metadata,
        ),
        None,
    )


def load_runs_dir(
    runs_dir: Path,
    *,
    ignore_paths: Collection[Path] = (),
) -> tuple[list[ParsedRun], list[ParseWarning]]:
    runs: list[ParsedRun] = []
    warnings: list[ParseWarning] = []

    if not runs_dir.exists():
        warnings.append(ParseWarning(runs_dir, "Runs directory does not exist"))
        return runs, warnings

    overrides, manual_warnings = _load_manual_overrides(runs_dir)
    warnings.extend(manual_warnings)

    for file_path in _discover_run_files(runs_dir, ignore_paths=ignore_paths):
        override = _lookup_manual_override(file_path, overrides)
        parsed, warning = parse_run_file(file_path, manual_override=override)
        if warning is not None:
            warnings.append(warning)
        if parsed is not None:
            runs.append(parsed)

    return runs, warnings


def write_manual_template(runs_dir: Path) -> Path:
    runs_dir.mkdir(parents=True, exist_ok=True)
    manual_path = runs_dir / "manual.csv"

    existing_rows: list[dict[str, str]] = []
    existing_keys: set[str] = set()
    fieldnames = ["file", "manual_end_mm", "notes"]

    if manual_path.is_file():
        with manual_path.open("r", encoding="utf-8-sig", newline="") as fh:
            reader = csv.DictReader(fh)
            if reader.fieldnames:
                norm_fields = [f.strip() for f in reader.fieldnames if f and f.strip()]
                if "file" in [f.lower() for f in norm_fields]:
                    fieldnames = norm_fields
                    file_col = next(f for f in norm_fields if f.lower() == "file")
                    for row in reader:
                        cleaned_row = {f: (row.get(f) or "").strip() for f in fieldnames}
                        key = cleaned_row.get(file_col, "")
                        if not key:
                            continue
                        existing_rows.append(cleaned_row)
                        existing_keys.add(key.lower())
                        existing_keys.add(Path(key).stem.lower())

    file_col = next(f for f in fieldnames if f.lower() == "file")
    for run_file in _discover_run_files(runs_dir):
        if run_file.name.lower() in existing_keys or run_file.stem.lower() in existing_keys:
            continue
        new_row = {f: "" for f in fieldnames}
        new_row[file_col] = run_file.name
        existing_rows.append(new_row)
        existing_keys.add(run_file.name.lower())
        existing_keys.add(run_file.stem.lower())

    with manual_path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        writer.writerows(existing_rows)

    return manual_path
