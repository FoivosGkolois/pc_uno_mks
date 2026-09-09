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
        self.assertEqual(cfg.test_duration_s, 1.5)
        self.assertFalse(cfg.bypass_slew)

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

    def test_lpf_accepts_zero_and_values_above_old_limit(self):
        ToolConfig(tf_q_s=0.0, tf_d_s=0.0).validate()
        ToolConfig(tf_q_s=0.5, tf_d_s=0.5).validate()


    def test_profile_defaults_are_valid(self):
        cfg = ToolConfig()
        cfg.validate()
        self.assertEqual(cfg.test_mode, "Legacy")
        self.assertEqual(cfg.pulse_count, 3)
        self.assertEqual(cfg.staircase_effort_step, 0.25)
        self.assertEqual(cfg.sine_offset, 0.0)

    def test_sine_must_stay_inside_normalized_effort_range(self):
        ToolConfig(test_mode="Sine", sine_offset=0.5, sine_amplitude=0.5).validate()
        with self.assertRaises(ValueError):
            ToolConfig(test_mode="Sine", sine_offset=0.5, sine_amplitude=0.51).validate()

    def test_pulse_count_must_be_positive_integer(self):
        with self.assertRaises(ValueError):
            ToolConfig(test_mode="Pulse", pulse_count=0).validate()
        with self.assertRaises(ValueError):
            ToolConfig(test_mode="Pulse", pulse_count=1.5).validate()

    def test_staircase_step_must_be_positive(self):
        with self.assertRaises(ValueError):
            ToolConfig(test_mode="Staircase", staircase_effort_step=0.0).validate()



if __name__ == "__main__":
    unittest.main()
