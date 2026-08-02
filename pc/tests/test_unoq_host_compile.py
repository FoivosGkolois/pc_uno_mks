from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class GatewayHostCompileTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is not installed")
    def test_gateway_translation_unit_compiles_for_unoq_and_unor4(self):
        variants = [
            ("unoq_zephyr", ["-DARDUINO_UNO_Q=1", "-DCONFIG_ARDUINO_API_SERIAL_BUFFER_SIZE=64"]),
            ("unoq_host", ["-DARDUINO_UNO_Q=1", "-DGATEWAY_HOST_TEST=1", "-DCONFIG_ARDUINO_API_SERIAL_BUFFER_SIZE=64"]),
            ("unor4_wifi", ["-DARDUINO_UNOR4_WIFI=1"]),
            ("unor4_minima", ["-DARDUINO_UNOR4_MINIMA=1"]),
        ]
        with tempfile.TemporaryDirectory() as temporary:
            for name, defines in variants:
                executable = Path(temporary) / f"gateway_{name}"
                command = [
                    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    *defines,
                    "-I", str(ROOT / "pc" / "tests" / "stubs"),
                    "-I", str(ROOT / "firmware" / "UNOQ_UART_MASTER_STEP1"),
                    str(ROOT / "pc" / "tests" / "unoq_gateway_host_compile.cpp"),
                    "-o", str(executable),
                ]
                subprocess.run(command, check=True, capture_output=True, text=True)
                subprocess.run([str(executable)], check=True, capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
