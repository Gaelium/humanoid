import unittest
import numpy as np
import mujoco as mj
from robot import floor_reach as reach
from robot.run import expand
from scripts.floor_trials import access


class Descent(unittest.TestCase):
    def test_bound(self):
        cases=expand(access())
        self.assertEqual(len(cases),28)
        for case in (cases[0],cases[14]):
            z,p,info=reach.commands(case)
            self.assertEqual(info["executed"],case["design"]=="outboard155")
            if not info["executed"]:
                self.assertEqual(reach.faults(p),["axis_lift"])
                self.assertAlmostEqual(info["program"]["axis_margin"][0],-.042)
            else:
                self.assertAlmostEqual(info["program"]["axis_margin"][0],.018)
                b=reach.home_room.mobile(z,p)
                m,v,_=b.create()
                a=reach.Audit(m,v)
                self.assertEqual(len(a.pairs),35)
                self.assertEqual(len(a.noses),6)
                np.testing.assert_allclose(a.tcp,reach.motion.stowed()[0,:3],atol=1e-8)
                for j in a.noses:
                    measured=mj.mj_geomDistance(m,v,m.geom("floor").id,j,2.,None)
                    self.assertAlmostEqual(reach.lowest(m,v,j),measured,places=6)

    def test_furniture_and_target_survive_repark(self):
        d=reach.domain.generate("sock",610420,"both")
        for u in reach.domain.offsets(d):
            old=reach.points(d)
            e=reach.domain.shift(d,u)
            g=reach.points(e)
            self.assertAlmostEqual(g[0]+e["drive"],old[0]+d["drive"])
            self.assertAlmostEqual(e["wall"]+e["drive"],d["wall"]+d["drive"])
            self.assertAlmostEqual(g[2]-.029,d["dims"][2])
            np.testing.assert_allclose(g[1:],old[1:])
