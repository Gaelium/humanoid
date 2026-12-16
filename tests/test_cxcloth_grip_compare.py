"""Check acquisition from every 200 Hz offset on both radii."""
import copy
import csv
import json
from unittest import TestCase

import numpy as np

from cxcloth import grip_compare as panel


class GripCheck(TestCase):
    def test_all_offsets_and_inclusive_threshold(self):
        load = np.full(480,.05)
        load[::20] = .040
        load[1:50:20] = .001
        r = panel.paired_loads(load)
        self.assertEqual((r["sampled"],r["best_offset"],r["passes"]),(0,24,18))
        self.assertEqual(r["over_threshold"],453)
        with self.assertRaises(ValueError):
            panel.paired_loads(load[:-1])
        load[1] = np.inf
        with self.assertRaises(ValueError):
            panel.paired_loads(load)

    def test_records_agree(self):
        root = panel.FOLDER
        proofs = json.loads((root/"cxcloth09_grip_compare.json").read_bytes())
        data = panel.table(proofs)
        self.assertEqual(data,(root/"cxcloth09_grip_compare.csv").read_text())
        rows = list(csv.DictReader(data.splitlines()))
        self.assertEqual(len(rows),10)
        self.assertEqual([int(r["sampled"]) for r in rows[:5]],[0,0,0,24,24])
        self.assertEqual([int(r["priority"]) for r in rows[:5]],[0,0,0,0,1])
        self.assertEqual([int(r["missing_in"]) for r in rows[5:7]],[2117,0])
        self.assertEqual([int(r["sampled"]) for r in rows[5:9]],[0,0,0,24])
        self.assertEqual([int(r["priority"]) for r in rows[5:9]],[0,0,0,1])
        for change in ("chain_sha256","report_sha256","reactions_sha256"):
            bad = copy.deepcopy(proofs)
            bad[8][change] = ""
            with self.assertRaises(ValueError):
                panel.table(bad)
        with self.assertRaises(ValueError):
            panel.table(proofs[:-1])
