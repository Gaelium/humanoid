import unittest
from types import SimpleNamespace
import numpy as np

from robot import cover_probe, rim_clearance
from robot.bus_time import plan
from scripts import cover_trials


def sweep(data):
    return SimpleNamespace(half=np.array([.0171, .082, .026]), count=len(data),
                           r=.110, h=.005, data=np.asarray(data))


def result(s):
    return cover_probe.evaluate(s,rim_clearance.Sweep.result(s),.00025)


class CoverTest(unittest.TestCase):
    def test_partition_and_switch(self):
        # Old minimum front = 1.5 mm. Relief should expose the rear at 2.1.
        # Place the disk over the outer X limit of each region.
        data=[[68.,.0171,0.,-.1375,0.,-1.,0.],
              [68.00025,-.0171,0.,-.1381,0.,-1.,0.]]
        a=sweep(data)
        z=result(a)
        full=z["unions"]["partition"]
        self.assertEqual(full["upper_part"],"front")
        self.assertAlmostEqual(full["upper_mm"],1.5,places=5)
        self.assertEqual(full["events"],["gap_margin"])
        split=z["unions"]["nominal"]
        self.assertEqual(split["upper_part"],"rear")
        self.assertAlmostEqual(split["upper_mm"],2.1,places=5)
        self.assertEqual(split["events"],[])
        self.assertEqual(z["approach_s_mm_axis"].shape,(1,7))
        self.assertEqual(a.data.tolist(),data)

    def test_prior_nearest_pose_and_failure_paths(self):
        axis=np.array([.000165,-.999998,.001736])
        axis/=np.linalg.norm(axis)
        a=sweep([[69.6445,.035054201,-.000271773,-.135890736,*axis]])
        z=result(a)
        self.assertLess(z["unions"]["partition"]["upper_mm"],1.35)
        self.assertGreater(z["unions"]["nominal"]["lower_mm"],2.32)
        self.assertEqual(result(sweep([]))["events"],["no_transfer"])
        self.assertRaises(ValueError,result,sweep([a.data[0],a.data[0]]))
        a.half*=2.
        self.assertRaises(ValueError,result,a)

    def test_context(self):
        rows=list(cover_trials.cases())
        self.assertEqual(len(rows),48)
        for i in range(0,len(rows),3):
            c=rows[i]
            for k,hz in enumerate((4000,8000,16000)):
                self.assertEqual(rows[i+k],dict(c,dt=1./hz))
                self.assertEqual(plan("three",1./hz).apply,2000)
