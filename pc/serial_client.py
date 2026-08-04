from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

import serial
from serial.tools import list_ports


if __package__:
    from .binary_stream_protocol import BinaryFrame, MixedStreamParser, StreamError
else:
    from binary_stream_protocol import BinaryFrame, MixedStreamParser, StreamError


class SerialClient:
    KEEPALIVE_PERIOD_S = 1.0
    KEEPALIVE_LINE = "CMD,id=0,name=KEEPALIVE"

    def __init__(self, on_record: Callable[[dict[str, Any]], None]):
        self.on_record = on_record
        self.serial: serial.Serial | None = None
        self._reader_thread: threading.Thread | None = None
        self._keepalive_thread: threading.Thread | None = None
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
            raise ValueError("Select the UNO R4 WiFi serial port")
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

    def _keepalive_worker(self, serial_port: serial.Serial) -> None:
        while (
            not self._stop.is_set()
            and self.serial is serial_port
            and serial_port.is_open
        ):
            if self._keepalive_enabled.is_set():
                try:
                    self._send_to(serial_port, self.KEEPALIVE_LINE, "keepalive")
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
            self._stop.wait(self.KEEPALIVE_PERIOD_S)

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
