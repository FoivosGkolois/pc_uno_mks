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


    def test_parse_compact_telemetry(self):
        parsed = parse_line("T,7,42,1234,1000,973,-12,0,500")
        assert parsed is not None
        self.assertEqual(parsed.tag, "T")
        self.assertEqual(parsed.values["pc_frame_seq"], 7)
        self.assertEqual(parsed.values["seq"], 42)
        self.assertEqual(parsed.values["iq_ma"], 973)
        self.assertEqual(parsed.values["fault"], "NONE")
        self.assertEqual(parsed.values["mks_last_control_seq"], 500)

    def test_parse_compact_link_diagnostics(self):
        parsed = parse_line("L,8,2000,100,1000,2,11000,0,1,99,998,2,0,9,77,3,1001,1000,1,0")
        assert parsed is not None
        self.assertEqual(parsed.tag, "L")
        self.assertEqual(parsed.values["pc_frame_seq"], 8)
        self.assertEqual(parsed.values["mks_control_frames_received"], 998)
        self.assertEqual(parsed.values["usb_ascii_frames_dropped"], 1)

    def test_rejects_malformed_compact_telemetry(self):
        self.assertIsNone(parse_line("T,1,2,3"))
        self.assertIsNone(parse_line("T,1,2,3,4,not_int,6,0,8"))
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
