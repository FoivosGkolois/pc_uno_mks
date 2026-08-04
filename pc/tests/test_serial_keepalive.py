from __future__ import annotations

import threading
import time
import unittest
from pathlib import Path
import sys
import types

# The repository test environment does not require pyserial. Provide the
# minimal import surface needed to test the keepalive worker in isolation.
serial_stub = types.ModuleType("serial")
serial_stub.Serial = object
serial_tools_stub = types.ModuleType("serial.tools")
serial_list_ports_stub = types.ModuleType("serial.tools.list_ports")
serial_list_ports_stub.comports = lambda: []
serial_tools_stub.list_ports = serial_list_ports_stub
sys.modules.setdefault("serial", serial_stub)
sys.modules.setdefault("serial.tools", serial_tools_stub)
sys.modules.setdefault("serial.tools.list_ports", serial_list_ports_stub)

ROOT = Path(__file__).resolve().parents[2]
PC = ROOT / "pc"
if str(PC) not in sys.path:
    sys.path.insert(0, str(PC))

from serial_client import SerialClient


class FakeSerial:
    def __init__(self):
        self.is_open = True
        self.writes: list[bytes] = []
        self.lock = threading.Lock()

    def write(self, payload: bytes) -> int:
        with self.lock:
            self.writes.append(payload)
        return len(payload)

    def flush(self) -> None:
        return None

    def close(self) -> None:
        self.is_open = False


class SerialKeepaliveTests(unittest.TestCase):
    def test_keepalive_runs_outside_gui_periodic_loop(self):
        client = SerialClient(lambda _line: None)
        fake = FakeSerial()
        client.serial = fake
        client._stop.clear()
        client.set_keepalive_enabled(True)
        self.assertEqual(client.KEEPALIVE_PERIOD_S, 1.0)
        client.KEEPALIVE_PERIOD_S = 0.05
        worker = threading.Thread(target=client._keepalive_worker, args=(fake,))
        worker.start()
        time.sleep(0.12)
        client._stop.set()
        worker.join(timeout=1.0)

        payloads = [payload.decode("ascii").strip() for payload in fake.writes]
        self.assertGreaterEqual(len(payloads), 2)
        self.assertTrue(all(line == "CMD,id=0,name=KEEPALIVE" for line in payloads))

    def test_disabled_keepalive_sends_nothing(self):
        client = SerialClient(lambda _line: None)
        fake = FakeSerial()
        client.serial = fake
        client._stop.clear()
        client.set_keepalive_enabled(False)
        worker = threading.Thread(target=client._keepalive_worker, args=(fake,))
        worker.start()
        time.sleep(0.14)
        client._stop.set()
        worker.join(timeout=1.0)
        self.assertEqual(fake.writes, [])


if __name__ == "__main__":
    unittest.main()
