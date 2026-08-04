from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class GatewayRuntimeLogicTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is not installed")
    def test_timed_test_and_slew_state_machine(self):
        with tempfile.TemporaryDirectory() as temporary:
            executable = Path(temporary) / "gateway_runtime_logic_test"
            command = [
                "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "firmware" / "UNOR4_WIFI_MKS_GATEWAY"),
                str(ROOT / "pc" / "tests" / "gateway_runtime_logic_test.cpp"),
                "-o", str(executable),
            ]
            subprocess.run(command, check=True, capture_output=True, text=True)
            subprocess.run([str(executable)], check=True, capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
