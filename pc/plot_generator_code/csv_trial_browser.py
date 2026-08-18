from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import csv
import json
import math
import re
from typing import Iterable

_DATE_RE = re.compile(r"^(\d{2})_(\d{2})_(\d{4})$")
_TRIAL_RE = re.compile(
    r"^trial_(?P<number>\d+)_(?P<hhmm>\d{4})_(?P<mode>[A-Za-z0-9_-]+)$",
    flags=re.IGNORECASE,
)


@dataclass(frozen=True)
class TrialInfo:
    folder: Path
    date_text: str
    trial_name: str
    trial_number: int
    time_text: str
    mode: str
    csv_name: str
    row_count: int
    duration_s: float | None
    columns: tuple[str, ...]

    @property
    def display_name(self) -> str:
        # Intentionally matches the compact Thesis_master browser convention:
        # only date | trial, without absolute paths or metadata noise.
        return f"{self.date_text} | {self.trial_name}"

    @property
    def sort_key(self) -> tuple[datetime, int, str]:
        try:
            date = datetime.strptime(self.date_text, "%d_%m_%Y")
        except ValueError:
            date = datetime.min
        return date, self.trial_number, self.time_text


def _as_float(value: object) -> float | None:
    if value is None:
        return None
    text = str(value).strip()
    if not text:
        return None
    try:
        out = float(text)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def _read_csv(path: Path) -> list[dict[str, str]]:
    if not path.is_file():
        return []
    with path.open("r", newline="", encoding="utf-8-sig") as handle:
        return list(csv.DictReader(handle))


def load_trial_data(trial_folder: Path) -> tuple[list[dict[str, str]], str]:
    """Load the richest available CSV for a trial.

    telemetry.csv is the source of truth for offline plotting because it contains
    all characterization, motor and IMU fields. characterization.csv remains a
    stable fallback for old/partial trials.
    """
    telemetry = _read_csv(trial_folder / "telemetry.csv")
    if telemetry:
        return telemetry, "telemetry.csv"

    characterization = _read_csv(trial_folder / "characterization.csv")
    if characterization:
        return characterization, "characterization.csv"

    raise ValueError(
        f"No recorded samples found in {trial_folder}. "
        "telemetry.csv and characterization.csv are empty or missing."
    )


def _duration_s(rows: list[dict[str, str]]) -> float | None:
    if not rows:
        return None

    times = [_as_float(row.get("time_s")) for row in rows]
    finite_times = [value for value in times if value is not None]
    if len(finite_times) >= 2:
        return max(0.0, finite_times[-1] - finite_times[0])

    times_ms = [_as_float(row.get("t_ms")) for row in rows]
    finite_ms = [value for value in times_ms if value is not None]
    if len(finite_ms) >= 2:
        return max(0.0, (finite_ms[-1] - finite_ms[0]) / 1000.0)
    return None


def inspect_trial(trial_folder: Path) -> TrialInfo | None:
    date_text = trial_folder.parent.name
    match = _TRIAL_RE.match(trial_folder.name)
    if match is None:
        return None

    try:
        rows, csv_name = load_trial_data(trial_folder)
    except ValueError:
        # Keep empty trials visible in the browser; this is useful when a trial
        # failed to record and the operator wants to inspect the folder.
        rows = []
        if (trial_folder / "telemetry.csv").exists():
            csv_name = "telemetry.csv"
        elif (trial_folder / "characterization.csv").exists():
            csv_name = "characterization.csv"
        else:
            csv_name = "—"

    columns: tuple[str, ...] = tuple(rows[0].keys()) if rows else tuple()
    hhmm = match.group("hhmm")
    time_text = f"{hhmm[:2]}:{hhmm[2:]}"
    return TrialInfo(
        folder=trial_folder,
        date_text=date_text,
        trial_name=trial_folder.name,
        trial_number=int(match.group("number")),
        time_text=time_text,
        mode=match.group("mode").lower(),
        csv_name=csv_name,
        row_count=len(rows),
        duration_s=_duration_s(rows),
        columns=columns,
    )


def discover_trials(recordings_root: Path) -> list[TrialInfo]:
    trials: list[TrialInfo] = []
    if not recordings_root.exists():
        return trials

    for date_folder in recordings_root.iterdir():
        if not date_folder.is_dir() or _DATE_RE.match(date_folder.name) is None:
            continue
        for trial_folder in date_folder.iterdir():
            if not trial_folder.is_dir():
                continue
            info = inspect_trial(trial_folder)
            if info is not None:
                trials.append(info)

    trials.sort(key=lambda item: item.sort_key, reverse=True)
    return trials


def filter_trials(trials: Iterable[TrialInfo], query: str) -> list[TrialInfo]:
    needle = query.strip().lower()
    if not needle:
        return list(trials)
    return [
        item
        for item in trials
        if needle in item.date_text.lower()
        or needle in item.trial_name.lower()
        or needle in item.mode.lower()
        or needle in item.time_text.lower()
    ]


def load_config_snapshot(trial_folder: Path) -> dict[str, object]:
    path = trial_folder / "config_snapshot.json"
    if not path.is_file():
        return {}
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}
