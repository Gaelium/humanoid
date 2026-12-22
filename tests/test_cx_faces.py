import csv
import math
from unittest import TestCase

from hardware.cx_gripper import faces


class FaceDrawingTest(TestCase):
    def test_unchanged_core_and_nominal_budget(self):
        for name in faces.OPTIONS:
            whole = faces.volume(name,0.,1.)
            self.assertAlmostEqual(sum(faces.volume(name,*d) for d in faces.LAYERS.values()),whole)
            self.assertAlmostEqual(whole,64*(24+1.5*math.pi)+(4576 if name=="continuous" else 0))
        self.assertAlmostEqual(faces.volume("continuous",0.,.9)-faces.volume("cap",0.,.9),.9*44*104)
        for a,b in ((1.,1.),(.9,1.001),(-.01,.9),(.8,.4),(0.,float("nan"))):
            with self.assertRaises(ValueError):
                faces.volume("cap",a,b)
        with self.assertRaises(ValueError):
            faces.volume("overlay",0.,1.)

    def test_displacement_columns(self):
        with (faces.HERE/"blank_retention.csv").open() as f:
            row, = list(csv.reader(f))
        self.assertEqual(len(row),len(set(row)))
        self.assertTrue({"acquisition","partial_rise_min_mm","partial_rise_max_mm","slip_displacement_mm",
                         "lift_reference","slip_reference","normal_left_N","normal_right_N","lost_at_s",
                         "retained_through_cutoff","release_observed","post_open_force_N"}.issubset(row))
