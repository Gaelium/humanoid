import unittest
import numpy as np
from robot.fingers import distance,tips
from robot.shoulder_depth import clearance,shoulder_range

HALF=(8.,52.,29.)


class Shoulder(unittest.TestCase):
    def check(self,tri,expected):
        d=shoulder_range(tri,HALF,22.,14.,2)
        self.assertLessEqual(d["lower_mm"],expected)
        self.assertGreaterEqual(d["upper_mm"],expected)
        self.assertLess(d["upper_mm"]-d["lower_mm"],.000011)
        self.assertAlmostEqual(d["barycentric"].sum(),1.)
        self.assertTrue((d["barycentric"]>=0.).all())
        v=clearance(d["local_mm"],HALF,22.,14.)
        self.assertAlmostEqual(max(v,0.),expected,delta=.000011)
        return d

    def test_inside_corner_and_heel(self):
        for s in (-1,1):
            # The conservative check covers a square. Its corner is circular.
            for d in (.25,.4):
                t=np.array([[0.,22.-d,-15.+d],[1.,22.,-15.+d],[0.,22.-d,-15.]])
                t[:,1]*=s
                self.check(t,d*np.sqrt(2))
            self.check([[0.,40.*s,-14.],[7.,49.*s,-14.],[1.,45.*s,-15.]],1.)

    def test_arc_and_subtriangle(self):
        d=self.check([[-2.,0.,-28.4],[8.,0.,-28.4],[8.,1.,-31.]],.6)
        self.assertLess(d["sampled_mm"],.5)
        self.check([[-9.,-48.,10.],[9.,-47.,10.],[1.,48.,10.]],8.)
        self.check([[0.,30.,-20.],[0.,31.,-20.],[1.,30.,-19.]],0.)

    def test_matches_pose_evaluator(self):
        rng=np.random.default_rng(357)
        tip=tips(dict(gripper="stepped",cutback=.014))[0]
        pts=rng.uniform(-1.,1.,size=(20000,3))*[10.,54.,31.]
        truth=-1000*distance(pts*.001,np.array([0.,0.,0.,0.,0.,0.,1.]),tip)
        d=clearance(pts,HALF,22.,14.)
        np.testing.assert_allclose(np.maximum(truth,0.),np.maximum(d,0.),atol=1.e-10)

    def test_denser_sampling_cannot_beat_bound(self):
        rng=np.random.default_rng(187)
        w=rng.dirichlet(np.ones(3),5000)
        for _ in range(30):
            tri=rng.uniform(-1.,1.,size=(3,3))*[12.,22.,17.]+[0.,20.,-15.]
            d=shoulder_range(tri,HALF,22.,14.,2)
            sample=clearance(w@tri,HALF,22.,14.).max()
            self.assertGreaterEqual(d["upper_mm"],sample)
            self.assertGreaterEqual(d["lower_mm"]+1.e-7,d["sampled_mm"])
        with self.assertRaises(ValueError):
            shoulder_range(tri,HALF,22.,7.,2)
