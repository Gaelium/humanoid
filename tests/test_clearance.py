import unittest
from math import sin,cos
import numpy as np
from robot import home_motion as motion,home_domain as domain,home_transfer as transfer
from scripts.clearance_trials import pairs,TARGETS
from robot.run import expand


class Confined(unittest.TestCase):
    def test_fixed_goals(self):
        for c in expand(pairs(False)):
            d=domain.conditions(c)
            settings=dict(domain.program(c,d),neutral=True,clearance=True,design=c["design"])
            if c["task"] in ("plate","bowl"):
                settings.update(maneuver="normal",along=True,shallow=True)
            p=motion.make(settings)
            point,angle=motion.destination(p.scene)
            np.testing.assert_allclose(point,motion.destination(d)[0])
            self.assertEqual(angle,motion.destination(d)[1])
            if c["task"]=="handoff":
                prev=p.path.values[p.names.index("Receive"):p.names.index("Receive")+2,7:13]
                delta=prev[1,:2]-prev[0,:2]
                np.testing.assert_allclose(delta,.118*np.array([cos(d["yaw"]),sin(d["yaw"])]))
                self.assertAlmostEqual(prev[1,2]-d["z"],.110)
            if c["task"]=="shelf":
                self.assertIn("Raise outside",p.names)
                lift=p.names.index("Lift")
                start,end=p.path.values[lift:lift+2,3]
                self.assertLessEqual(end-start,.014001)
                self.assertGreater(end-start,.00599)
            if c["task"]=="rack":
                j=p.names.index("Withdraw")
                start,end=p.path.values[j:j+2,1:4]
                np.testing.assert_allclose(end-start,[-.11,0.,0.])
            if c["task"] in ("plate","bowl"):
                points=motion.targets(p.scene)
                self.assertAlmostEqual(points[0][1][3]+points[3][1][3],-np.pi)
                self.assertAlmostEqual(points[1][1][2]-points[0][1][2],.054)

    def test_nominal(self):
        for c in expand(pairs(True))[:len(TARGETS)]:
            _,p,i=transfer.commands(c)
            self.assertTrue(i["executed"],c["task"])
            self.assertTrue(p.check["feasible"],c["task"])
