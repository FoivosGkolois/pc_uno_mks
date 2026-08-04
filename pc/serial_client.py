from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import Any

import serial
from serial.tools import list_ports


if __package__:
    from .binary_stream_protocol import (BinaryFrame, MixedStreamParser, StreamError, encode_effort_command, EFFORT_FLAG_START, EFFORT_FLAG_END, EFFORT_FLAG_ABORT)
else:
    from binary_stream_protocol import (BinaryFrame, MixedStreamParser, StreamError, encode_effort_command, EFFORT_FLAG_START, EFFORT_FLAG_END, EFFORT_FLAG_ABORT)


class SerialClient:
    KEEPALIVE_PERIOD_S = 1.0
    KEEPALIVE_LINE = "CMD,id=0,name=KEEPALIVE"

    def __init__(self, on_record: Callable[[dict[str, Any]], None]):
        self.on_record = on_record
        self.serial: serial.Serial | None = None
        self._reader_thread: threading.Thread | None = None
        self._keepalive_thread: threading.Thread | None = None
        self._effort_lock = threading.Lock()
        self._effort_sequence = 0
        self._profile: dict[str, float | bool] | None = None
        self._stop = threading.Event()
        self._keepalive_enabled = threading.Event()
        self._tx_lock = threading.Lock()
        self._command_lock = threading.Lock()
        self._command_id = 0

    @staticmethod
    def available_ports() -> list[str]:
        return [port.device for port in list_ports.comports()]

    @property
    def connected(self) -> bool:
        return self.serial is not None and self.serial.is_open

    def connect(self, port: str, baud: int = 115200) -> None:
        if not port:
            raise ValueError("Select the UNO Q serial port")
        self.disconnect()
        self.serial = serial.Serial(
            port=port,
            baudrate=baud,
            timeout=0.05,
            write_timeout=0.5,
        )
        # Remove stale bytes from a previous firmware/session before RESET_SESSION.
        self.serial.reset_input_buffer()
        self.serial.reset_output_buffer()
        self._stop.clear()
        self._keepalive_enabled.clear()
        serial_port = self.serial
        self._reader_thread = threading.Thread(
            target=self._reader, args=(serial_port,), daemon=True
        )
        self._keepalive_thread = threading.Thread(
            target=self._keepalive_worker, args=(serial_port,), daemon=True
        )
        self._reader_thread.start()
        self._keepalive_thread.start()

    def disconnect(self) -> None:
        self._keepalive_enabled.clear()
        self._stop.set()
        serial_port = self.serial
        reader_thread = self._reader_thread
        keepalive_thread = self._keepalive_thread
        self.serial = None
        self._reader_thread = None
        self._keepalive_thread = None
        if serial_port is not None:
            try:
                serial_port.close()
            except Exception:
                pass
        current = threading.current_thread()
        if reader_thread is not None and reader_thread is not current:
            reader_thread.join(timeout=0.5)
        if keepalive_thread is not None and keepalive_thread is not current:
            keepalive_thread.join(timeout=0.5)

    def set_keepalive_enabled(self, enabled: bool) -> None:
        if enabled:
            self._keepalive_enabled.set()
        else:
            self._keepalive_enabled.clear()

    def _reader(self, serial_port: serial.Serial) -> None:
        parser = MixedStreamParser()
        while (
            not self._stop.is_set()
            and self.serial is serial_port
            and serial_port.is_open
        ):
            try:
                data = serial_port.read(512)
                if not data:
                    continue
                for kind, value in parser.feed(data):
                    if kind == "ascii":
                        self.on_record({"kind": "ascii_rx", "line": value})
                    elif kind == "binary":
                        assert isinstance(value, BinaryFrame)
                        self.on_record(
                            {
                                "kind": "binary_rx",
                                "frame_type": value.frame_type,
                                "frame_sequence": value.frame_sequence,
                                "values": dict(value.values),
                            }
                        )
                    else:
                        assert isinstance(value, StreamError)
                        self.on_record(
                            {
                                "kind": "transport_error",
                                "code": value.code,
                                "detail": value.detail,
                            }
                        )
            except Exception as exc:
                if not self._stop.is_set():
                    self.on_record(
                        {
                            "kind": "transport_error",
                            "code": "CLIENT_ERROR",
                            "detail": str(exc),
                        }
                    )
                break

    def start_effort_profile(self, effort: float, hold_s: float, iq_limit_a: float, slew_a_s: float) -> None:
        if iq_limit_a <= 0 or slew_a_s <= 0:
            raise ValueError("iq_limit_a and slew_a_s must be positive")
        now = time.monotonic()
        target = max(-1.0, min(1.0, float(effort)))
        effort_slew_per_s = float(slew_a_s) / float(iq_limit_a)
        with self._effort_lock:
            self._profile = {
                "active": True, "aborting": False, "start_pending": True,
                "target": target, "current": 0.0,
                "hold_s": float(hold_s), "slew_per_s": effort_slew_per_s,
                "phase": 0.0, "phase_started": now, "last_update": now,
            }

    def abort_effort_profile(self) -> None:
        with self._effort_lock:
            if self._profile is not None and bool(self._profile.get("active")):
                self._profile["aborting"] = True
                self._profile["phase"] = 2.0
                self._profile["phase_started"] = time.monotonic()

    def _next_effort_command(self, now: float) -> tuple[int, int]:
        flags = 0
        effort = 0.0
        with self._effort_lock:
            profile = self._profile
            if profile is not None and bool(profile.get("active")):
                dt = max(0.0, min(0.1, now - float(profile["last_update"])))
                profile["last_update"] = now
                current = float(profile["current"])
                phase = int(float(profile["phase"]))
                target = float(profile["target"]) if phase < 2 else 0.0
                step = float(profile["slew_per_s"]) * dt
                if current < target:
                    current = min(target, current + step)
                elif current > target:
                    current = max(target, current - step)
                profile["current"] = current
                if bool(profile.get("start_pending")):
                    flags |= EFFORT_FLAG_START
                    profile["start_pending"] = False
                if phase == 0 and current == float(profile["target"]):
                    profile["phase"] = 1.0
                    profile["phase_started"] = now
                elif phase == 1 and now - float(profile["phase_started"]) >= float(profile["hold_s"]):
                    profile["phase"] = 2.0
                    profile["phase_started"] = now
                elif phase == 2 and current == 0.0:
                    flags |= EFFORT_FLAG_END
                    if bool(profile.get("aborting")):
                        flags |= EFFORT_FLAG_ABORT
                    profile["active"] = False
                effort = current
        return int(round(max(-1.0, min(1.0, effort)) * 1000.0)), flags

    def _send_effort_to(self, serial_port: serial.Serial, effort_milli: int, flags: int) -> None:
        self._effort_sequence = (self._effort_sequence + 1) & 0xFFFF
        if self._effort_sequence == 0:
            self._effort_sequence = 1
        payload = encode_effort_command(self._effort_sequence, effort_milli, flags)
        with self._tx_lock:
            if self.serial is not serial_port or not serial_port.is_open:
                raise RuntimeError("Serial port is not connected")
            written = serial_port.write(payload)
        self.on_record({"kind": "binary_tx", "frame_type": "EFFORT_COMMAND", "frame_sequence": self._effort_sequence, "effort_milli": effort_milli, "flags": flags, "bytes": written})

    def _keepalive_worker(self, serial_port: serial.Serial) -> None:
        next_effort = time.monotonic()
        next_keepalive = next_effort
        while (not self._stop.is_set() and self.serial is serial_port and serial_port.is_open):
            now = time.monotonic()
            try:
                if self._keepalive_enabled.is_set() and now >= next_effort:
                    effort_milli, flags = self._next_effort_command(now)
                    self._send_effort_to(serial_port, effort_milli, flags)
                    next_effort += 0.010
                    if now - next_effort > 0.050:
                        next_effort = now + 0.010
                elif not self._keepalive_enabled.is_set() and now >= next_keepalive:
                    next_keepalive = now + self.KEEPALIVE_PERIOD_S
            except Exception as exc:
                if not self._stop.is_set():
                    self.on_record({"kind": "transport_error", "code": "CLIENT_ERROR", "detail": str(exc)})
                break
            self._stop.wait(0.001)

    def next_id(self) -> int:
        with self._command_lock:
            self._command_id += 1
            return self._command_id

    def _send_to(self, serial_port: serial.Serial, line: str, source: str) -> None:
        if self.serial is not serial_port or not serial_port.is_open:
            raise RuntimeError("Serial port is not connected")
        payload = (line.rstrip() + "\n").encode("ascii")
        with self._tx_lock:
            if self.serial is not serial_port or not serial_port.is_open:
                raise RuntimeError("Serial port is not connected")
            written = serial_port.write(payload)
        self.on_record(
            {
                "kind": "ascii_tx",
                "line": line.rstrip(),
                "source": source,
                "bytes": written,
            }
        )

    def send(self, line: str) -> None:
        serial_port = self.serial
        if serial_port is None:
            raise RuntimeError("Serial port is not connected")
        self._send_to(serial_port, line, "command")
