from __future__ import annotations

from dataclasses import dataclass


FAULT_NAMES = {
    0: "NONE",
    1: "COMMAND_TIMEOUT",
    2: "INIT_FAILED",
    3: "INTERNAL_ERROR",
}

TELEMETRY_FIELDS = (
    "pc_frame_seq",
    "seq",
    "t_ms",
    "target_iq_ma",
    "iq_ma",
    "id_ma",
    "fault_code",
    "mks_last_control_seq",
)

LINK_DIAGNOSTIC_FIELDS = (
    "pc_frame_seq",
    "t_ms",
    "uno_last_control_seq_sent",
    "uno_control_frames_sent",
    "uno_control_frames_late",
    "uno_max_control_gap_us",
    "uno_link_tx_errors",
    "uno_mks_rx_error_total",
    "mks_last_control_seq_received",
    "mks_control_frames_received",
    "mks_rx_error_total",
    "mks_tx_errors",
    "mks_command_age_ms",
    "mks_telemetry_last_seq",
    "mks_telemetry_gaps",
    "usb_ascii_frames_produced",
    "usb_ascii_frames_sent",
    "usb_ascii_frames_dropped",
    "usb_critical_drops",
)


@dataclass(frozen=True)
class StreamError:
    code: str
    detail: str


class AsciiStreamParser:
    """Reassembles fragmented newline-delimited ASCII records."""

    def __init__(self, max_line: int = 512):
        self.max_line = max_line
        self.buffer = bytearray()
        self.discarding = False

    def feed(self, data: bytes) -> list[tuple[str, str | StreamError]]:
        records: list[tuple[str, str | StreamError]] = []
        for value in data:
            if value == 13:
                continue
            if value == 10:
                if self.discarding:
                    records.append(
                        ("error", StreamError("ASCII_OVERFLOW", "line exceeded parser capacity"))
                    )
                    self.discarding = False
                    self.buffer.clear()
                    continue
                if self.buffer:
                    records.append(("ascii", self.buffer.decode("ascii", errors="replace")))
                    self.buffer.clear()
                continue
            if self.discarding:
                continue
            if value == 0:
                self.buffer.clear()
                self.discarding = True
                continue
            if len(self.buffer) >= self.max_line:
                self.buffer.clear()
                self.discarding = True
                continue
            self.buffer.append(value)
        return records


@dataclass(slots=True)
class ParsedLine:
    tag: str
    values: dict[str, object]
    raw: str


def _coerce(text: str) -> object:
    value = text.strip()
    if value == "":
        return ""
    lower = value.lower()
    if lower in {"nan", "+nan", "-nan"}:
        return float("nan")
    try:
        if all(marker not in lower for marker in (".", "e")):
            return int(value)
        return float(value)
    except ValueError:
        return value


def _parse_positional(
    parts: list[str], fields: tuple[str, ...]
) -> dict[str, object] | None:
    if len(parts) != len(fields) + 1:
        return None
    values: dict[str, object] = {}
    try:
        for field, token in zip(fields, parts[1:], strict=True):
            values[field] = int(token, 10)
    except ValueError:
        return None
    return values


def parse_line(raw: str) -> ParsedLine | None:
    line = raw.strip()
    if not line:
        return None
    parts = [part.strip() for part in line.split(",")]
    tag = parts[0]

    if tag == "T":
        values = _parse_positional(parts, TELEMETRY_FIELDS)
        if values is None:
            return None
        fault_code = int(values["fault_code"])
        values["fault"] = FAULT_NAMES.get(fault_code, f"UNKNOWN_{fault_code}")
        return ParsedLine(tag, values, line)

    if tag == "L":
        values = _parse_positional(parts, LINK_DIAGNOSTIC_FIELDS)
        if values is None:
            return None
        return ParsedLine(tag, values, line)

    values: dict[str, object] = {}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        values[key.strip()] = _coerce(value)
    return ParsedLine(tag, values, line)


def build_command(command_id: int, name: str, **values: object) -> str:
    if not name or "," in name or "=" in name:
        raise ValueError("Invalid command name")
    fields = ["CMD", f"id={int(command_id)}", f"name={name}"]
    for key, value in values.items():
        if not key or "," in key or "=" in key:
            raise ValueError(f"Invalid command field: {key!r}")
        if isinstance(value, bool):
            value = 1 if value else 0
        text = str(value)
        if "," in text or "\n" in text or "\r" in text:
            raise ValueError(f"Invalid command value for {key}")
        fields.append(f"{key}={text}")
    line = ",".join(fields)
    if len(line) >= 370:
        raise ValueError("Command is too long")
    return line


def milli(value: float) -> int:
    return int(round(float(value) * 1000.0))


def microseconds(value_seconds: float) -> int:
    return int(round(float(value_seconds) * 1_000_000.0))
