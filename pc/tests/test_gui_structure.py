from __future__ import annotations

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "pc" / "app.py"
SERIAL_CLIENT = ROOT / "pc" / "serial_client.py"
STANDALONE_CONTROLLER = ROOT / "pc" / "standalone_test_controller.py"
MOTOR_COMMAND_INTERFACE = ROOT / "pc" / "motor_command_interface.py"


class GuiStructureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = APP.read_text(encoding="utf-8")
        cls.tree = ast.parse(cls.source)

    def test_minimal_sections_exist(self):
        for label in (
            "1. Exclusive initialization",
            "2. Current-mode PI",
            "3. Deterministic effort profile",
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
        self.assertIn('self.motor_commands.stop(on_ack=self._after_stop)', self.source)

    def test_profile_fields_and_actions_exist(self):
        controller_source = STANDALONE_CONTROLLER.read_text(encoding="utf-8")
        for text in (
            "Profile mode", "Legacy", "Pulse", "Staircase", "Sine",
            "Effort target [-1, +1]", "Hold after Iq target [s]",
            "Time at zero [s]", "Pulse count",
            "Max effort [-1, +1]", "Effort step",
            "Step hold after Iq target [s]",
            "Amplitude", "Frequency [Hz]", "Active sine duration [s]",
            "Effort offset [-1, +1]", "fixed 2 s stabilization",
            "Bypass slew — Step command",
        ):
            self.assertIn(text, self.source)
        self.assertIn("START TEST", self.source)
        self.assertIn("ABORT TEST — RAMP TO ZERO", self.source)
        self.assertIn('notebook.add(characterization_tab, text="Characterization")', self.source)
        self.assertIn('notebook.add(knee_tab, text="Knee angle")', self.source)
        self.assertIn('notebook.add(force_tab, text="Effort / force")', self.source)
        self.assertIn('"knee_angle_source": "2x_LSM6DSOX_Wire1_Qwiic"', self.source)
        self.assertIn('"START_TEST"', controller_source)
        self.assertIn('"ABORT_TEST"', controller_source)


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
        controller_source = STANDALONE_CONTROLLER.read_text(encoding="utf-8")
        self.assertIn("StandaloneTestConfiguration", self.source)
        self.assertIn("StandaloneTestController", self.source)
        self.assertIn("_standalone_test_configuration", self.source)
        self.assertIn(".start_fields()", controller_source)
        self.assertIn(".enable_fields()", controller_source)

    def test_permanent_motor_command_interface_is_explicitly_separated(self):
        interface_source = MOTOR_COMMAND_INTERFACE.read_text(encoding="utf-8")
        self.assertIn("MotorCommandInterface", self.source)
        for command in ("CONFIG_INIT", "INIT_FOC", "APPLY_PI", "ENABLE", "DISABLE", "STOP", "RESET_FAULT"):
            self.assertIn(f'"{command}"', interface_source)

    def test_characterization_fields_are_connected_to_live_plots(self):
        for token in (
            "self.effort_cmd.append(effort_cmd)",
            "self.thread_force.append(thread_force_N)",
            "self.knee_angle.append(",
            "self._redraw(live=True)",
            "Effort command",
            "Thread force [N]",
        ):
            self.assertIn(token, self.source)

    def test_keepalive_exists(self):
        serial_source = SERIAL_CLIENT.read_text(encoding="utf-8")
        self.assertIn('KEEPALIVE_LINE = "CMD,id=0,name=KEEPALIVE"', serial_source)
        self.assertIn("_keepalive_worker", serial_source)
        self.assertIn("set_keepalive_enabled", self.source)
        self.assertIn('"RESET_SESSION"', self.source)


if __name__ == "__main__":
    unittest.main()
