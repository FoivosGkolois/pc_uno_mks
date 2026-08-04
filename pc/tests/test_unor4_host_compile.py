from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class GatewayHostCompileTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is not installed")
    def test_gateway_translation_unit_compiles_for_unor4_wifi_only(self):
        variants = [
            ("unor4_wifi", ["-DARDUINO_UNOR4_WIFI=1"]),
            ("host_test", ["-DGATEWAY_HOST_TEST=1"]),
        ]
        with tempfile.TemporaryDirectory() as temporary:
            for name, defines in variants:
                executable = Path(temporary) / f"gateway_{name}"
                command = [
                    "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    *defines,
                    "-I", str(ROOT / "pc" / "tests" / "stubs"),
                    "-I", str(ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY"),
                    str(ROOT / "pc" / "tests" / "unor4_gateway_host_compile.cpp"),
                    "-o", str(executable),
                ]
                subprocess.run(command, check=True, capture_output=True, text=True)
                subprocess.run([str(executable)], check=True, capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
