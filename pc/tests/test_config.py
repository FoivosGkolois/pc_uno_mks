from __future__ import annotations

import unittest
from pathlib import Path
import sys

PC = Path(__file__).resolve().parents[1]
if str(PC) not in sys.path:
    sys.path.insert(0, str(PC))

from config_model import ToolConfig


class ConfigTests(unittest.TestCase):
    def test_defaults_are_safe(self):
        cfg = ToolConfig()
        cfg.validate()
        self.assertEqual(cfg.effort, 0.0)
        self.assertLessEqual(cfg.iq_limit_a, 1.0)
        self.assertEqual(cfg.telemetry_ms, 10)
        self.assertEqual(cfg.foc_period_us, 500)
        self.assertEqual(cfg.test_duration_s, 1.5)

    def test_link_dq_mirrors(self):
        cfg = ToolConfig(link_dq=True, p_q=12.0, i_q=3.0, tf_q_s=0.001)
        cfg.validate()
        self.assertEqual((cfg.p_d, cfg.i_d, cfg.tf_d_s), (12.0, 3.0, 0.001))

    def test_effort_range(self):
        with self.assertRaises(ValueError):
            ToolConfig(effort=1.01).validate()

    def test_duration_range(self):
        with self.assertRaises(ValueError):
            ToolConfig(test_duration_s=0.1).validate()
        with self.assertRaises(ValueError):
            ToolConfig(test_duration_s=121.0).validate()

    def test_iq_limit_range(self):
        ToolConfig(iq_limit_a=7.0).validate()
        with self.assertRaises(ValueError):
            ToolConfig(iq_limit_a=7.1).validate()

    def test_foc_period_has_no_tuning_floor(self):
        ToolConfig(foc_period_us=1).validate()
        ToolConfig(foc_period_us=250).validate()
        with self.assertRaises(ValueError):
            ToolConfig(foc_period_us=0).validate()

    def test_lpf_accepts_zero_and_values_above_old_limit(self):
        ToolConfig(tf_q_s=0.0, tf_d_s=0.0).validate()
        ToolConfig(tf_q_s=0.5, tf_d_s=0.5).validate()

    def test_sign_validation(self):
        with self.assertRaises(ValueError):
            ToolConfig(command_sign=0).validate()

    def test_voltage_limit_accepts_36_v(self):
        cfg = ToolConfig(voltage_limit_v=36.0)
        cfg.validate()

    def test_voltage_limit_rejects_above_36_v(self):
        cfg = ToolConfig(voltage_limit_v=36.001)
        with self.assertRaises(ValueError):
            cfg.validate()


if __name__ == "__main__":
    unittest.main()
