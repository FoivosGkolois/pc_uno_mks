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
    "mks_last_control_seq",
    "dropped_samples_total",
]

# Stable characterization export requested by the experimental workflow.
# knee_angle_deg is intentionally reserved now and remains empty until the
# separate IMU integration patch is validated on hardware.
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
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.folder = self.root / f"{stamp}_{_safe_label(label)}"
        self.folder.mkdir(parents=True, exist_ok=False)
        (self.folder / "config_snapshot.json").write_text(
            json.dumps(config, indent=2), encoding="utf-8"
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
