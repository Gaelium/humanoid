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

    def test_packed_depth(self):
        from robot import home_room
        from scripts.carrier_trials import cases
        import mujoco as mj
        c=next(c for c in cases(False)["cases"] if c["task"]=="handoff" and c["cell"]=="item")
        z,p,i=transfer.commands(c)
        self.assertTrue(i["executed"])
        _,m,v,_,_=home_room.build(z,p)
        mj.mj_forward(m,v)
        for tag,part in (("a","acarrier"),("b","bguide")):
            arm=v.site(tag+"tcp")
            case=v.geom(part)
            longitudinal=arm.xmat.reshape(3,3)[:,0]
            offset=longitudinal@(case.xpos-arm.xpos)
            radius=np.abs(longitudinal@case.xmat.reshape(3,3))@m.geom(part).size
            self.assertAlmostEqual(offset+radius,-.0336,places=5)
        _,_,_,grip=motion.contact(p.scene)
        self.assertAlmostEqual(grip[0]+p.scene["dims"][0]*.5,.027)
        self.assertAlmostEqual(motion.targets(p.scene)[1][1][0],motion.targets(p.scene)[3][1][0])

    def test_force_does_not_move_the_goal(self):
        from scripts.carrier_trials import cases
        from robot.home_layout import nominal
        for c in cases(True,True)["cases"][:2]:
            d=nominal(c["task"])
            before=motion.make(dict(c,room=d,maneuver="normal",trim_force=False))
            after=motion.make(dict(c,room=d,maneuver="normal"))
            np.testing.assert_array_equal(before.path.values,after.path.values)
            self.assertAlmostEqual(before.effort,6.)
            self.assertAlmostEqual(after.effort,4.5)

    def test_rack_options(self):
        from robot.home_routes import paths
        from scripts.carrier_trials import cases
        c=cases(False)["cases"][-1]
        d=domain.conditions(c)
        candidates=list(paths(c,d))
        self.assertFalse(candidates[0][1]["clearance"])
        k=next(opt for _,opt in candidates if opt.get("steep"))
        p=motion.make(dict(c,room=d,maneuver="arc",neutral=True,**k))
        self.assertTrue(p.check["feasible"])
        self.assertGreater(p.check["axis_margin"][0],.004)
        self.assertAlmostEqual(motion.contact(p.scene)[0][4],.935)
