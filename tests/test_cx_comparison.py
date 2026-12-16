"""Ensure coverage and the sign of failure and success changes agree."""
import unittest

from cx.comparison import CSV, REPORT, generate, rows


class TableTests(unittest.TestCase):
    def test_files(self):
        data, body = generate()
        self.assertEqual(CSV.read_text(), data)
        self.assertIn(body, REPORT.read_text())

    def test_identities_and_counts(self):
        panels = list(rows())
        keys = [(r['benchmark'], r['mode'], r['candidate'], r['group'], r['metric']) for r in panels]
        self.assertEqual(len(set(keys)), len(panels))
        for r in panels:
            self.assertLessEqual(r["losses"]+r["gains"], r["n"])
            self.assertAlmostEqual((r["gains"]-r["losses"])*100/r["n"], r["gain_pp"], places=3)
        silent, = [r for r in panels if r["metric"] == "silent" and r["candidate"] == "Fable watch"]
        self.assertEqual((silent["gains"],silent["losses"]), (39,0))
        self.assertGreater(silent["gain_lo_pp"], 0)
