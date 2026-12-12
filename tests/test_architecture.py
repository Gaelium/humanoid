import unittest
import numpy as np

from robot.architecture import chain, demand, evaluate, limits
from robot.machine import rot


class ScreenTest(unittest.TestCase):
    def test_reconstruction(self):
        for design in ["twin","serial","aha","boom"]:
            case = dict(design=design,stress=False,revision="direct",task="load")
            d = limits(case)[0]
            point = np.array([.54, .12, .82, .3, .45, .17])
            q, space, axes, origins, slides, *rest = chain(d,design,point,1)
            self.assertGreater(space,0)
            root = rest[-1]
            if design == "serial":
                pre = rot(q[0],q[1]+q[2])
                wrist = root + .445*(rot(q[0],q[1])[:,0]+pre[:,0])
            elif design == "boom":
                pre = np.eye(3)
                wrist = root+[q[2],q[1],0]
            else:
                pre = rot(q[1]+q[2],0)
                wrist = root+d.link*(rot(q[1],0)[:,0]+pre[:,0])
            orient = pre @ rot(*q[3:])
            np.testing.assert_allclose(orient,rot(*point[3:]),atol=1e-9)
            np.testing.assert_allclose(wrist+d.offset*orient[:,0],point[:3],atol=1e-9)

    def test_identical_tasks(self):
        for task in ["vacuum","fold","counter","sink","load","door","rack","swiffer","unload"]:
            for side in [1,-1]:
                baseline = demand(dict(design="aha",task=task,revision="direct",stress=True),side)
                comparison = demand(dict(design="boom",task=task,revision="direct",stress=True),side)
                for a, b in zip(baseline, comparison):
                    np.testing.assert_array_equal(a,b)

    def test_no_forgiven_overreach(self):
        _, events, _ = evaluate(dict(design="aha",stress=True,revision="direct",task="counter"))
        self.assertIn("reach", events)
