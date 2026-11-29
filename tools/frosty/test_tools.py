"""Tests for the analysis tools, on SYNTHETIC fixtures only.

  python3 -m unittest discover -s tools/frosty -p 'test_*.py'
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze  # noqa: E402
import frostylog  # noqa: E402
import make_synthetic_log  # noqa: E402
import state_diagrams  # noqa: E402


class ToolTests(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_synthetic_log_is_labelled_and_analysed_separately(self):
        path = make_synthetic_log.main(os.path.join(self.tmp, "logs"))
        runs = frostylog.load([path])
        self.assertEqual(1, len(runs))
        self.assertEqual(frostylog.SYNTHETIC, runs[0].provenance)
        out = os.path.join(self.tmp, "out")
        self.assertEqual(0, analyze.main([path, "--out", out]))
        folder = os.path.join(out, "SYNTHETIC_SYNTH-fixture-1")
        with open(os.path.join(folder, "summary.md")) as f:
            summary = f.read()
        self.assertIn("Provenance: **SYNTHETIC**", summary)
        self.assertIn("flywheel-dip launch events: 2", summary)
        self.assertTrue(os.path.exists(os.path.join(folder, "p3_reasons.csv")))

    def test_comparison_tables_say_not_measured_without_sheet_rows(self):
        sheet = os.path.join(self.tmp, "p1.csv")
        with open(sheet, "w") as f:
            f.write("trial_id,mode,scored,launched,excluded\nEXAMPLE-1,assisted,Y,Y,N\n")
        lines = analyze.p1_table(sheet)
        self.assertTrue(any("NOT YET MEASURED" in l for l in lines))

    def test_comparison_table_counts_only_valid_rows(self):
        sheet = os.path.join(self.tmp, "p1.csv")
        with open(sheet, "w") as f:
            f.write("trial_id,mode,scored,launched,excluded,time_tip_to_ready_s,wrong_feed_permission,unneeded_inhibit\n"
                    "T1,assisted,Y,Y,N,0.8,N,N\nT2,assisted,N,Y,N,,N,Y\nT3,assisted,Y,Y,Y,,N,N\n")
        table = "\n".join(analyze.p1_table(sheet))
        self.assertIn("| assisted | 2 | 1 | 1 of 2 | 2 of 2 | 0 | 1 | 0.80 |", table)

    def test_corrupt_log_line_is_reported_not_skipped(self):
        p = os.path.join(self.tmp, "bad.jsonl")
        with open(p, "w") as f:
            f.write(json.dumps({"t_ns": 1, "run": "R", "seq": 0, "type": "x"}) + "\n{not json\n")
        with self.assertRaises(ValueError):
            frostylog.load([p])

    def test_state_diagrams_cover_every_state(self):
        text = state_diagrams.shooting()
        for s in ("ACQUIRE", "ALIGN", "READY", "FEED", "RECOVER", "FAULT", "MANUAL"):
            self.assertIn(s, text)
        self.assertIn("FEED --> RECOVER", text)
        coll = state_diagrams.collection()
        for s in ("SEARCH", "SELECT", "APPROACH", "FINAL", "COLLECT", "VERIFY", "DONE", "CANCELLED"):
            self.assertIn(s, coll)


if __name__ == "__main__":
    unittest.main()
