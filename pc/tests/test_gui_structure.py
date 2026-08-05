from __future__ import annotations

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "pc" / "app.py"
SERIAL_CLIENT = ROOT / "pc" / "serial_client.py"


class GuiStructureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = APP.read_text(encoding="utf-8")
        cls.tree = ast.parse(cls.source)

    def test_minimal_sections_exist(self):
        for label in (
            "1. Exclusive initialization",
            "2. Current-mode PI",
            "3. Timed effort test",
        ):
            self.assertIn(label, self.source)

    def test_removed_bench_and_profile_ui(self):
        self.assertNotIn("RUN +Iq", self.source)
        self.assertNotIn("Motor specs (PC profile", self.source)
        self.assertNotIn("RUN_CURRENT_BENCH", self.source)

    def test_required_actions_exist(self):
        methods = {
            node.name for node in ast.walk(self.tree) if isinstance(node, ast.FunctionDef)
        }
        for method in (
            "initialize_foc", "apply_pi", "enable_motor", "start_test",
            "abort_test", "disable_motor", "reset_fault", "stop", "_after_stop",
        ):
            self.assertIn(method, methods)

    def test_stop_is_confirmed_and_fault_reset_is_explicit(self):
        self.assertIn("STOP CONFIRMED — MOTOR DISABLED", self.source)
        self.assertIn("RESET LATCHED FAULT", self.source)
        self.assertIn('self._send("STOP", on_ack=self._after_stop)', self.source)

    def test_timed_test_fields_and_actions_exist(self):
        self.assertIn("Target hold duration [s]", self.source)
        self.assertIn("START TIMED TEST", self.source)
        self.assertIn("ABORT TEST — RAMP TO ZERO", self.source)
        self.assertIn('"START_TEST"', self.source)
        self.assertIn('"ABORT_TEST"', self.source)


    def test_hardware_fixed_settings_are_not_user_controls(self):
        for removed in (
            "Alignment voltage [V]",
            "Fast FOC period [µs]",
            "PWM modulation",
            "Command direction sign",
            "Displayed velocity sign",
            "Telemetry period [ms]",
        ):
            self.assertNotIn(removed, self.source)
        self.assertIn("Link d/q gains", self.source)

    def test_standalone_test_block_is_explicitly_separated(self):
        self.assertIn("StandaloneTestConfiguration", self.source)
        self.assertIn("_standalone_test_configuration", self.source)
        self.assertIn(".start_fields()", self.source)
        self.assertIn(".enable_fields()", self.source)

    def test_keepalive_exists(self):
        serial_source = SERIAL_CLIENT.read_text(encoding="utf-8")
        self.assertIn('KEEPALIVE_LINE = "CMD,id=0,name=KEEPALIVE"', serial_source)
        self.assertIn("_keepalive_worker", serial_source)
        self.assertIn("set_keepalive_enabled", self.source)
        self.assertIn('"RESET_SESSION"', self.source)


if __name__ == "__main__":
    unittest.main()
