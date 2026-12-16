"""Synthetic thermal interruption, checkpoint integrity and promotion gates."""
from pathlib import Path
import tempfile
import unittest

import numpy as np

from cxcloth.strip_model import COMPILER, Strip, ROOT
from cxcloth.strip_scores import decision
from cxcloth.strip_study import SCHEDULE, checkpoint, recover, solve
from robot.textile import rectangle
from tests.test_cxcloth_strip import CONFIG, poses


class Promotion(unittest.TestCase):
    def test_both_controls_are_required(self):
        fine = np.zeros((80, 24))
        fine[:, :4] = [.01, -.0078, -.01, .0078]
        old = fine.copy()
        old[::3] = 0.
        meta = dict(status="complete", scores=dict(valid=True, archive_aligned=True))
        data = {(r, sub): (meta, old.copy() if r == "nodes" else fine.copy())
                for c, r, sub in SCHEDULE if c == 0}
        self.assertTrue(decision(data)["advance"])
        data["aligned48", 60][1][:] = 0.
        check = decision(data)
        self.assertFalse(check["fine_ok"])
        self.assertFalse(check["advance"])
        del data["aligned48", 60]
        self.assertFalse(decision(data)["complete"])

    @unittest.skipUnless(COMPILER, "C++17 required")
    def test_resume_without_replacing_evidence(self):
        sheet = rectangle((7, 5), (.024, .016))
        mass = sheet.area*2.
        model = Strip(sheet, CONFIG, mass, "nodes", 60, .002)
        motion = poses(221, model.rest().sections[0, 1]+.003985, speed=-.015)
        inputs = dict(radius_mm=2.), sheet, CONFIG, mass, motion, np.zeros((len(motion), 2))
        reference = model.advance(model.rest(), motion)
        folder = ROOT/".local/cxcloth"
        folder.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            root = Path(tmp)
            self.assertIsNone(solve(root, {}, 0, inputs, [1]))
            path = root/"case_00"/"tick_00000.npz"
            archive = path.read_bytes()
            mtime = path.stat().st_mtime_ns
            report, after = solve(root, {}, 0, inputs, [1])
            self.assertEqual(report["status"], "complete")
            self.assertTrue(report["scores"]["valid"])
            np.testing.assert_array_equal(after, reference.observations)
            self.assertEqual(solve(root, {}, 0, inputs, [0])[0], report)
            self.assertEqual(path.read_bytes(), archive)
            self.assertEqual(path.stat().st_mtime_ns, mtime)
            with self.assertRaises(ValueError):
                solve(root, {"different": True}, 0, inputs, [0])
            with self.assertRaises(ValueError):
                recover(path, "unrelated", model, 0, 200)
            with self.assertRaises(FileExistsError):
                checkpoint(path, "other", model, reference, .1)
