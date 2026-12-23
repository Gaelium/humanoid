"""A patched or edited reference function is found, however early the patch came."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from fable import plan
from rig import kernel, planner, reference
from robot import series

ROOT = Path(__file__).resolve().parents[1]
EARLY = """
from fable import plan
from robot import series
series.Regulator.duty = lambda self, theta: 0.
plan.Planner.within = lambda *_: True
from rig import kernel, planner
print(kernel.reference().why())
print(planner.reference().why())
"""


class Patches(unittest.TestCase):
    def test_nothing_is_patched(self):
        for r in (kernel.reference(), planner.reference()):
            self.assertIsNone(r.why())
            self.assertEqual(json.loads(reference.HASHES.read_text())[r.name], r.hashes())

    def test_patch_before_the_kernel_is_imported(self):
        out = subprocess.run([sys.executable, "-B", "-c", EARLY], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(out.stdout.splitlines(), ["robot.series.Regulator.duty is patched", "fable.plan.Planner.within is patched"], out.stderr)

    def test_patch_now(self):
        with mock.patch.object(series.Coupling, "effort", lambda *_: 0.):
            self.assertEqual(kernel.reference().why(), "robot.series.Coupling.effort is patched")
        with mock.patch.object(plan.Planner, "edge", plan.Planner.slide):
            self.assertEqual(planner.reference().why(), "fable.plan.Planner.edge is patched")
        self.assertIsNone(kernel.reference().why())

    def test_edited_source(self):
        """The text of a reference function no longer is the one the C file was written from."""
        known = json.loads(reference.HASHES.read_text())
        known["rig/kernel.c"]["robot.series.Regulator.duty"] = "0" * 16
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "hashes.json"
            path.write_text(json.dumps(known))
            with mock.patch.object(reference, "HASHES", path):
                self.assertIn("robot.series.Regulator.duty is not the text rig/kernel.c was written from", kernel.reference().why())
                self.assertIsNone(planner.reference().why())


if __name__ == "__main__":
    unittest.main()
