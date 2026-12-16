"""Fresh-process controller and snapshot checks are separate from these unit tests."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cx.panel import DIAGNOSTIC, Job, jobs, recovery_cases
from cx.worker import compact, store


class JobTests(unittest.TestCase):
    def test_ledger(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"done.json"
            store(path, {"trial": "a"})
            with self.assertRaises(FileExistsError):
                store(path, {"trial": "b"})
            self.assertEqual(json.loads(path.read_text()), {"trial":"a"})
            with self.assertRaises(ValueError):
                compact({"seconds": float("nan")})

    def test_only_registered_studies(self):
        self.assertEqual(len(set(DIAGNOSTIC)), 8)
        self.assertEqual(Job({"seed":45},"B",("M","E")).key, "B-45")
        for name in ("fx", "other", "../invalid"):
            with self.assertRaises(ValueError):
                jobs(name)

    def test_admission_inventory_and_order(self):
        sample = [dict(run=f"fxrecover07-eval-{100*i+j:03d}-none-watch-A", task=str(i),
                       cell="item", seed=10*i+j, policy_name="watch", kind="none")
                  for i in range(4) for j in range(7)]
        with patch("cx.panel.committed", return_value=sample):
            rows, first = jobs("cxrecover01")
            self.assertEqual((len(rows), first), (280,40))
            self.assertEqual({r.case["task"] for r in rows[:first]}, {"0","1","2","3"})
            self.assertEqual(len(set(j.key for j in rows)), 280)
        with patch("cx.panel.committed", return_value=sample[:-1]):
            with self.assertRaises(ValueError):
                recovery_cases()
