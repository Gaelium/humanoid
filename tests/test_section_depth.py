import unittest
import numpy as np
from robot.section_depth import slack,depth_range


class SectionDepth(unittest.TestCase):
    def test_mid_edge_unseen_by_quadrature(self):
        t=[[-1.,0.,8.4],[9.,0.,8.4],[8.,1.,12.]]
        d=depth_range(t,[9.,22.,9.],"roller",2)
        self.assertLess(d["sampled_mm"],.55)
        self.assertLessEqual(d["lower_mm"],.6)
        self.assertGreaterEqual(d["upper_mm"],.6)
        self.assertLess(d["upper_mm"]-d["lower_mm"],.000011)
        self.assertAlmostEqual(sum(d["barycentric"]),1.)

    def test_interior_axis_and_end_cap(self):
        t=np.array([[-12.,21.,-12.],[12.,21.,-12.],[0.,21.,13.]])
        self.assertAlmostEqual(depth_range(t,[9.,22.,9.],"roller",2)["lower_mm"],1.)
        t[:,1]=0.
        d=depth_range(t,[9.,22.,9.],"roller",2)
        self.assertAlmostEqual(d["lower_mm"],9.)
        self.assertAlmostEqual(d["upper_mm"],9.)
        self.assertLess(d["sampled_mm"],4.)

    def test_rounded_end_has_a_straight_section(self):
        h=[8.,52.,29.]
        t=[[7.,0.,-20.],[7.,1.,20.],[7.,-1.,0.]]
        self.assertAlmostEqual(depth_range(t,h,"round",3)["lower_mm"],1.)
        self.assertAlmostEqual(slack([0.,0.,-28.],h,"round"),1.)
        self.assertAlmostEqual(slack([0.,0.,29.6],h,"round"),-.6)
        with self.assertRaises(ValueError):
            depth_range(t,h,"stepped",3)
