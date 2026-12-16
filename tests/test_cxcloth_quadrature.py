"""Scope of the separate pressure experiment. No accelerator is required."""
import unittest
from unittest.mock import patch

from cx import device
from cxcloth import quadrature as q


class PressureControls(unittest.TestCase):
    def test_scope_closed_on_fault(self):
        old_cells = dict(q.setup.CELLS)
        old_root = q.setup.BASE
        original = q.worker.prerequisite
        with self.assertRaises(ArithmeticError):
            with q.configured():
                for key in ("coarse2","aligned2","dense2"):
                    cell = q.setup.CELLS[key]
                    self.assertEqual((cell.end,cell.aim_mm,cell.deeper_mm),(2,5.5,.25))
                    self.assertIn(key,q.frames.CELLS)
                    self.assertIn(key,q.worker.CELLS)
                self.assertEqual(q.frames.BASE,q.worker.BASE)
                self.assertNotEqual(q.setup.BASE,q.worker.BASE)
                self.assertIs(q.setup.weights,q.weights)
                self.assertIs(q.worker.prerequisite,q.validate_inputs)
                raise ArithmeticError()
        self.assertEqual(q.setup.CELLS,old_cells)
        self.assertEqual(q.frames.BASE,old_root)
        self.assertEqual(q.worker.BASE,old_root)
        self.assertIs(q.worker.prerequisite,original)
        self.assertIs(q.setup.weights,q.WEIGHTS)

    def test_closed_labels(self):
        labels = {k:v for k,v in device.TASKS.items() if k.startswith("cloth-q-")}
        self.assertEqual(len(labels),9)
        for cell in q.CELLS:
            self.assertEqual(labels["cloth-q-"+cell+"-grip"],("cxcloth.quadrature","grip",cell))
            self.assertNotIn("cloth-q-"+cell+"-full",labels)
            self.assertEqual(labels["cloth-q-"+cell+"-full-resume"],
                             ("cxcloth.quadrature","full",cell,"--resume"))

    def test_coarse_uses_original_stencil(self):
        with patch.object(q,"WEIGHTS") as source:
            q.weights("g","s","legacy")
            source.assert_called_once_with("g","s","nodes")
        with self.assertRaises(ValueError):
            q.weights("g","s","stagger12")
