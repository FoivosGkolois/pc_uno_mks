from __future__ import annotations

from datetime import datetime
from pathlib import Path
import csv
import json
import re
import time


TELEMETRY_FIELDS = [
    "host_time_iso",
    "pc_frame_seq",
    "seq",
    "t_ms",
    "time_s",
    "fault",
    "effort_cmd",
    "target_iq_a",
    "iq_a",
    "id_a",
    "velocity_rad_s",
    "thread_force_raw_adc",
    "thread_force_N",
    "imu_status",
    "thigh_imu_configured",
    "thigh_imu_ok",
    "shank_imu_configured",
    "shank_imu_ok",
    "knee_angle_valid",
    "knee_angle_deg",
    "knee_speed_deg_s",
    "thigh_gx_raw",
    "thigh_gy_raw",
    "thigh_gz_raw",
    "thigh_ax_raw",
    "thigh_ay_raw",
    "thigh_az_raw",
    "thigh_gx_dps",
    "thigh_gy_dps",
    "thigh_gz_dps",
    "thigh_ax_g",
    "thigh_ay_g",
    "thigh_az_g",
    "shank_gx_raw",
    "shank_gy_raw",
    "shank_gz_raw",
    "shank_ax_raw",
    "shank_ay_raw",
    "shank_az_raw",
    "shank_gx_dps",
    "shank_gy_dps",
    "shank_gz_dps",
    "shank_ax_g",
    "shank_ay_g",
    "shank_az_g",
    "mks_last_control_seq",
    "dropped_samples_total",
]


# Stable characterization export requested by the experimental workflow.
# This remains intentionally small even though telemetry.csv keeps the full
# raw/debug sensor record.
CHARACTERIZATION_FIELDS = [
    "time_s",
    "effort_cmd",
    "thread_force_N",
    "knee_angle_deg",
]

PC_UNO_TRACE_FIELDS = [
    "host_time_iso",
    "direction",
    "transport",
    "record_type",
    "frame_seq",
    "command_id",
    "status",
    "detail",
    "raw",
]

UNO_MKS_TRACE_FIELDS = [
    "host_time_iso",
    "record_type",
    "direction",
    "mks_t_ms",
    "sequence",
    "last_control_sequence",
    "control_frames_sent",
    "control_frames_received",
    "sequence_gaps",
    "uno_rx_errors",
    "mks_rx_errors",
    "uno_tx_errors",
    "mks_tx_errors",
    "max_control_gap_us",
    "command_age_ms",
    "usb_frames_produced",
    "usb_frames_sent",
    "usb_frames_dropped",
    "status",
]


def _safe_label(value: str) -> str:
    normalized = re.sub(r"[^A-Za-z0-9_-]+", "_", value.strip())
    return normalized.strip("_") or "trial"


def _trial_mode(config: dict[str, object], label: str) -> str:
    value = str(config.get("test_mode", label)).strip().lower()
    value = re.sub(r"_?trial$", "", value)
    return _safe_label(value).lower()


def _next_trial_number(day_folder: Path) -> int:
    highest = 0
    if day_folder.exists():
        for child in day_folder.iterdir():
            if not child.is_dir():
                continue
            match = re.match(r"trial_(\d+)_", child.name, flags=re.IGNORECASE)
            if match:
                highest = max(highest, int(match.group(1)))
    return highest + 1


class SessionLogger:
    def __init__(self, root: Path):
        self.root = root
        self.folder: Path | None = None
        self.events_handle = None
        self.telemetry_handle = None
        self.characterization_handle = None
        self.pc_uno_handle = None
        self.uno_mks_handle = None
        self.telemetry_writer: csv.DictWriter | None = None
        self.characterization_writer: csv.DictWriter | None = None
        self.pc_uno_writer: csv.DictWriter | None = None
        self.uno_mks_writer: csv.DictWriter | None = None
        self._last_flush = 0.0

    @property
    def active(self) -> bool:
        return self.folder is not None

    def start(self, config: dict[str, object], label: str = "trial") -> Path:
        self.close()
        now = datetime.now()
        day_folder = self.root / now.strftime("%d_%m_%Y")
        day_folder.mkdir(parents=True, exist_ok=True)
        trial_number = _next_trial_number(day_folder)
        mode = _trial_mode(config, label)
        self.folder = day_folder / (
            f"trial_{trial_number}_{now.strftime('%H%M')}_{mode}"
        )
        self.folder.mkdir(parents=False, exist_ok=False)

        snapshot = dict(config)
        snapshot.update({
            "recording_date": now.strftime("%d_%m_%Y"),
            "recording_time": now.strftime("%H:%M:%S"),
            "trial_number": trial_number,
            "trial_mode": mode,
        })
        (self.folder / "config_snapshot.json").write_text(
            json.dumps(snapshot, indent=2), encoding="utf-8"
        )
        self.events_handle = (self.folder / "events.log").open("a", encoding="utf-8")
        self.telemetry_handle = (self.folder / "telemetry.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self.characterization_handle = (self.folder / "characterization.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self.pc_uno_handle = (self.folder / "pc_uno_trace.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self.uno_mks_handle = (self.folder / "uno_mks_trace.csv").open(
            "w", newline="", encoding="utf-8"
        )
        self.telemetry_writer = csv.DictWriter(
            self.telemetry_handle, fieldnames=TELEMETRY_FIELDS, extrasaction="ignore"
        )
        self.characterization_writer = csv.DictWriter(
            self.characterization_handle,
            fieldnames=CHARACTERIZATION_FIELDS,
            extrasaction="ignore",
        )
        self.pc_uno_writer = csv.DictWriter(
            self.pc_uno_handle, fieldnames=PC_UNO_TRACE_FIELDS, extrasaction="ignore"
        )
        self.uno_mks_writer = csv.DictWriter(
            self.uno_mks_handle, fieldnames=UNO_MKS_TRACE_FIELDS, extrasaction="ignore"
        )
        for writer in (
            self.telemetry_writer,
            self.characterization_writer,
            self.pc_uno_writer,
            self.uno_mks_writer,
        ):
            writer.writeheader()
        self._flush_all()
        self._last_flush = time.monotonic()
        return self.folder

    @staticmethod
    def _host_time() -> str:
        return datetime.now().isoformat(timespec="milliseconds")

    def event(self, text: str) -> None:
        if self.events_handle is None:
            return
        self.events_handle.write(f"{self._host_time()} {text}\n")
        self.events_handle.flush()

    def sample(self, row: dict[str, object]) -> None:
        self._write(self.telemetry_writer, TELEMETRY_FIELDS, row)
        if row.get("time_s", "") != "":
            self._write(self.characterization_writer, CHARACTERIZATION_FIELDS, row)

    def pc_uno(self, row: dict[str, object]) -> None:
        self._write(self.pc_uno_writer, PC_UNO_TRACE_FIELDS, row)

    def uno_mks(self, row: dict[str, object]) -> None:
        self._write(self.uno_mks_writer, UNO_MKS_TRACE_FIELDS, row)

    def _write(
        self,
        writer: csv.DictWriter | None,
        fields: list[str],
        row: dict[str, object],
    ) -> None:
        if writer is None:
            return
        data = dict(row)
        data["host_time_iso"] = self._host_time()
        writer.writerow({key: data.get(key, "") for key in fields})
        now = time.monotonic()
        if now - self._last_flush >= 0.5:
            self._flush_all()
            self._last_flush = now

    def _flush_all(self) -> None:
        for handle in (
            self.telemetry_handle,
            self.characterization_handle,
            self.pc_uno_handle,
            self.uno_mks_handle,
        ):
            if handle is not None:
                handle.flush()

    def close(self) -> None:
        for handle in (
            self.events_handle,
            self.telemetry_handle,
            self.characterization_handle,
            self.pc_uno_handle,
            self.uno_mks_handle,
        ):
            if handle is not None:
                try:
                    handle.flush()
                    handle.close()
                except Exception:
                    pass
        self.folder = None
        self.events_handle = None
        self.telemetry_handle = None
        self.characterization_handle = None
        self.pc_uno_handle = None
        self.uno_mks_handle = None
        self.telemetry_writer = None
        self.characterization_writer = None
        self.pc_uno_writer = None
        self.uno_mks_writer = None
        self._last_flush = 0.0
