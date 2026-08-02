from __future__ import annotations

from dataclasses import dataclass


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


def parse_line(raw: str) -> ParsedLine | None:
    line = raw.strip()
    if not line:
        return None
    parts = [part.strip() for part in line.split(",")]
    values: dict[str, object] = {}
    for part in parts[1:]:
        if "=" not in part:
            continue
        key, value = part.split("=", 1)
        values[key.strip()] = _coerce(value)
    return ParsedLine(parts[0], values, line)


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
