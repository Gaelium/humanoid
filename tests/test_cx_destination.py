import unittest
from cx.destination import bounds


class Bounds(unittest.TestCase):
    def evaluate(self,d,**kw):
        p = dict(foot=.0557,z=.002,neighbor=.029,top=.124,bottom=.040,
                 count=16,radial=.074,width=.017,height=.046)
        return bounds(d,**dict(p,**kw))

    def test_inner_disk_and_abstention(self):
        self.assertEqual(self.evaluate(.042)["witness"],"foot")
        self.assertFalse(self.evaluate(.114)["blocked"])
        self.assertFalse(self.evaluate(.114,foot=.092)["blocked"])

    def test_witness_complement(self):
        r = self.evaluate(.060)
        self.assertLess(r["foot_limit_mm"],r["far_mm"])
        self.assertTrue(r["blocked"])
        self.assertEqual(r["witness"],"foot and walls")
        self.assertLess(r["wall_distance_bound_mm"],28.)
        for opts in (dict(width=.003,count=6),dict(height=.10),dict(neighbor=.016)):
            self.assertFalse(self.evaluate(.060,**opts)["blocked"])

    def test_sensor_dimensions(self):
        for values in (dict(foot=.0001),dict(top=.012),dict(bottom=.014),dict(count=2)):
            with self.assertRaises(RuntimeError):
                self.evaluate(.040,**values)
