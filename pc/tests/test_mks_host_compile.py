from __future__ import annotations

import shutil
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class MksHostCompileTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "g++ is not installed")
    def test_mks_translation_unit_passes_strict_syntax_check(self):
        command = [
            "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-fsyntax-only",
            "-I", str(ROOT / "pc" / "tests" / "mks_stubs"),
            "-I", str(ROOT / "firmware" / "MKS_UART_SLAVE_STEP1"),
            "-x", "c++",
            str(ROOT / "firmware" / "MKS_UART_SLAVE_STEP1" / "MKS_UART_SLAVE_STEP1.ino"),
        ]
        subprocess.run(command, check=True, capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
