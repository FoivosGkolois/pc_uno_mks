from __future__ import annotations

import csv
import json
import tempfile
import unittest
from pathlib import Path

from pc.session_logger import CHARACTERIZATION_FIELDS, SessionLogger, TELEMETRY_FIELDS


class LoggerTests(unittest.TestCase):
    def test_session_outputs_are_reproducible(self):
        with tempfile.TemporaryDirectory() as temp:
            logger = SessionLogger(Path(temp))
            folder = logger.start({"firmware": "test", "effort": 0.0, "test_mode": "Pulse"}, label="pulse_trial")
            self.assertRegex(folder.parent.name, r"^\d{2}_\d{2}_\d{4}$")
            self.assertRegex(folder.name, r"^trial_1_\d{4}_pulse$")
            logger.event("CONNECTED")
            logger.sample({
                "seq": 1, "time_s": 0.0, "effort_cmd": 0.5, "iq_a": 0.0,
                "thread_force_N": 4.2, "knee_angle_deg": 42.5,
                "knee_angle_valid": 1, "thigh_ax_raw": 100, "shank_ax_raw": 200,
            })
            logger.pc_uno({"direction": "PC_TO_UNO", "record_type": "COMMAND", "status": "WRITE_OK"})
            logger.uno_mks({"direction": "MKS_TO_UNO_TO_PC", "record_type": "TELEMETRY", "sequence": 1})
            logger.close()

            config = json.loads((folder / "config_snapshot.json").read_text(encoding="utf-8"))
            self.assertEqual(config["effort"], 0.0)
            self.assertEqual(config["trial_number"], 1)
            self.assertEqual(config["trial_mode"], "pulse")
            self.assertIn("CONNECTED", (folder / "events.log").read_text(encoding="utf-8"))
            with (folder / "telemetry.csv").open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[0]["seq"], "1")
            self.assertEqual(list(rows[0].keys()), TELEMETRY_FIELDS)
            self.assertNotIn("effort_requested", TELEMETRY_FIELDS)
            with (folder / "characterization.csv").open(newline="", encoding="utf-8") as handle:
                characterization_rows = list(csv.DictReader(handle))
            self.assertEqual(list(characterization_rows[0].keys()), CHARACTERIZATION_FIELDS)
            self.assertEqual(characterization_rows[0]["effort_cmd"], "0.5")
            self.assertEqual(characterization_rows[0]["thread_force_N"], "4.2")
            self.assertEqual(characterization_rows[0]["knee_angle_deg"], "42.5")
            self.assertIn("thigh_ax_raw", TELEMETRY_FIELDS)
            self.assertIn("shank_ax_raw", TELEMETRY_FIELDS)
            self.assertIn("knee_angle_valid", TELEMETRY_FIELDS)
            self.assertTrue((folder / "pc_uno_trace.csv").exists())
            self.assertTrue((folder / "uno_mks_trace.csv").exists())
            with (folder / "pc_uno_trace.csv").open(newline="", encoding="utf-8") as handle:
                self.assertEqual(list(csv.DictReader(handle))[0]["status"], "WRITE_OK")
            with (folder / "uno_mks_trace.csv").open(newline="", encoding="utf-8") as handle:
                self.assertEqual(list(csv.DictReader(handle))[0]["sequence"], "1")


    def test_trial_number_increments_inside_date_folder(self):
        with tempfile.TemporaryDirectory() as temp:
            logger = SessionLogger(Path(temp))
            first = logger.start({"test_mode": "Sine"}, label="sine_trial")
            logger.close()
            second = logger.start({"test_mode": "Staircase"}, label="staircase_trial")
            logger.close()
            self.assertEqual(first.parent, second.parent)
            self.assertTrue(first.name.startswith("trial_1_"))
            self.assertTrue(second.name.startswith("trial_2_"))
            self.assertTrue(first.name.endswith("_sine"))
            self.assertTrue(second.name.endswith("_staircase"))


if __name__ == "__main__":
    unittest.main()
