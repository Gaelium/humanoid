"""Synthetic tests for optical scoring and logged request integrity."""
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from cxsense import policy, study
from robot import home_layout


class StudyTests(unittest.TestCase):
    def test_independent_gates(self):
        mug = dict(home_layout.nominal("mug"), shape="variant", neighbors=[[.10, .12, .0]])
        r = study.quality(mug, mug)
        self.assertTrue(r["pose"])
        self.assertFalse(r["target"])
        self.assertAlmostEqual(r["handle_deg"], 180.)
        cup = dict(home_layout.nominal("cup"), neighbors=[[.10, .12, .0]])
        self.assertTrue(study.quality(cup, cup)["scene"])
        y = study.quality(cup, dict(cup, neighbors=[]))
        self.assertTrue(y["target"])
        self.assertFalse(y["scene"])
        wall = study.quality(dict(cup, skirt=-1), cup)
        self.assertEqual(wall["missed"], 1)
        self.assertFalse(wall["scene"])

    def test_log_guards(self):
        meta = dict(batch="cxdummy", threads={"OMP_NUM_THREADS": "1"})
        jobs = {"item": (1,)}
        with tempfile.TemporaryDirectory() as d, patch.object(study, "SCRATCH", Path(d)):
            def run(x):
                return {"input": x}
            with self.assertRaises(ValueError):
                study.checked_log(dict(meta, batch="fx"), False, jobs, run)
            study.checked_log(meta, False, jobs, run)
            with self.assertRaises(FileExistsError):
                study.checked_log(meta, False, jobs, run)
            with self.assertRaises(ValueError):
                study.checked_log(dict(meta, changed=True), True, jobs, run)
            study.checked_log(meta, True, jobs, run)
            rows = (Path(d)/"cxdummy"/"rows.jsonl").read_text().splitlines()
            self.assertEqual(len(rows), 1)
            self.assertEqual(json.loads(rows[0])["input"], 1)

    def test_fabricated_scene_roundtrip(self):
        world = dict(home_layout.nominal("cup"), x=.504, y=.103, z=.846)
        case = dict(mode="A", camera_mount="right", task="cup", cell="fixture", seed=611, room_spec=world)
        result = study.screen(case, "nominal")
        self.assertEqual(set(result["methods"]), set(policy.METHODS))
        self.assertTrue(result["methods"]["S"]["pose"])
        self.assertTrue(result["methods"]["R"]["target"])
        rows = [json.loads(study.compact(result))]
        out = io.StringIO()
        study.export(rows, out)
        self.assertEqual(len(out.getvalue().splitlines()), len(policy.METHODS)+1)
        self.assertEqual(study.summarize(rows)["cases"], 1)
