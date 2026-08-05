from __future__ import annotations

import csv
import json
import tempfile
import unittest
from pathlib import Path

from pc.session_logger import SessionLogger, TELEMETRY_FIELDS


class LoggerTests(unittest.TestCase):
    def test_session_outputs_are_reproducible(self):
        with tempfile.TemporaryDirectory() as temp:
            logger = SessionLogger(Path(temp))
            folder = logger.start({"firmware": "test", "effort": 0.0})
            logger.event("CONNECTED")
            logger.sample({"seq": 1, "iq_a": 0.0})
            logger.pc_uno({"direction": "PC_TO_UNO", "record_type": "COMMAND", "status": "WRITE_OK"})
            logger.uno_mks({"direction": "MKS_TO_UNO_TO_PC", "record_type": "TELEMETRY", "sequence": 1})
            logger.close()

            config = json.loads((folder / "config_snapshot.json").read_text(encoding="utf-8"))
            self.assertEqual(config["effort"], 0.0)
            self.assertIn("CONNECTED", (folder / "events.log").read_text(encoding="utf-8"))
            with (folder / "telemetry.csv").open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[0]["seq"], "1")
            self.assertEqual(list(rows[0].keys()), TELEMETRY_FIELDS)
            self.assertNotIn("effort_requested", TELEMETRY_FIELDS)
            for field in ("uq_v", "ud_v", "uvector_v"):
                self.assertIn(field, TELEMETRY_FIELDS)
            self.assertTrue((folder / "pc_uno_trace.csv").exists())
            self.assertTrue((folder / "uno_mks_trace.csv").exists())
            with (folder / "pc_uno_trace.csv").open(newline="", encoding="utf-8") as handle:
                self.assertEqual(list(csv.DictReader(handle))[0]["status"], "WRITE_OK")
            with (folder / "uno_mks_trace.csv").open(newline="", encoding="utf-8") as handle:
                self.assertEqual(list(csv.DictReader(handle))[0]["sequence"], "1")


if __name__ == "__main__":
    unittest.main()
