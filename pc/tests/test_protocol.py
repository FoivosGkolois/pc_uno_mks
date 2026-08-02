from __future__ import annotations

import unittest

from pathlib import Path
import sys

PC = Path(__file__).resolve().parents[1]
if str(PC) not in sys.path:
    sys.path.insert(0, str(PC))

from protocol import build_command, microseconds, milli, parse_line


class ProtocolTests(unittest.TestCase):
    def test_round_trip_key_values(self):
        line = build_command(7, "ENABLE", iq_limit_ma=1000, command_sign=-1)
        parsed = parse_line(line)
        self.assertIsNotNone(parsed)
        assert parsed is not None
        self.assertEqual(parsed.tag, "CMD")
        self.assertEqual(parsed.values["id"], 7)
        self.assertEqual(parsed.values["name"], "ENABLE")
        self.assertEqual(parsed.values["command_sign"], -1)

    def test_scaling(self):
        self.assertEqual(milli(1.234), 1234)
        self.assertEqual(microseconds(0.002), 2000)

    def test_rejects_delimiter_in_value(self):
        with self.assertRaises(ValueError):
            build_command(1, "BAD", x="a,b")

    def test_parse_sample(self):
        parsed = parse_line(
            "SAMPLE,seq=3,state=ENABLED,target_iq_ma=250,iq_ma=245,id_ma=-4"
        )
        assert parsed is not None
        self.assertEqual(parsed.values["seq"], 3)
        self.assertEqual(parsed.values["iq_ma"], 245)
        self.assertEqual(parsed.values["id_ma"], -4)


if __name__ == "__main__":
    unittest.main()
