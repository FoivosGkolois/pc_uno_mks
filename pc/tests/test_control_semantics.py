from __future__ import annotations

import unittest


def desired_iq_ma(effort_milli: int, iq_limit_ma: int, command_sign: int) -> int:
    return command_sign * (effort_milli * iq_limit_ma // 1000)


def slew_step(current_ma: int, desired_ma: int, slew_ma_s: int, dt_us: int) -> int:
    max_delta = max(1, slew_ma_s * dt_us // 1_000_000)
    delta = desired_ma - current_ma
    if delta > max_delta:
        return current_ma + max_delta
    if delta < -max_delta:
        return current_ma - max_delta
    return desired_ma


class ControlSemanticsTests(unittest.TestCase):
    def test_effort_mapping_and_direction(self):
        self.assertEqual(desired_iq_ma(500, 1000, 1), 500)
        self.assertEqual(desired_iq_ma(500, 1000, -1), -500)
        self.assertEqual(desired_iq_ma(-1000, 1200, -1), 1200)

    def test_slew_is_incremental(self):
        value = 0
        for _ in range(10):
            value = slew_step(value, 1000, 300, 10_000)
        self.assertEqual(value, 30)

    def test_zero_uses_same_slew(self):
        value = slew_step(100, 0, 300, 10_000)
        self.assertEqual(value, 97)

    def test_timeout_layer_order(self):
        uno_pc_timeout_ms = 350
        mks_target_timeout_ms = 200
        self.assertLess(mks_target_timeout_ms, uno_pc_timeout_ms)


if __name__ == "__main__":
    unittest.main()
