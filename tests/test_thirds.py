import json
import unittest
import mujoco as mj
import numpy as np
from robot import thirds
from robot.ledger import ROOT
from robot.run import expand


class Thirds(unittest.TestCase):
    def test_parallel_leaf(self):
        c=expand(json.loads((ROOT/"scenes/thirdstart.json").read_text()))[0]
        b,m,v,_,s=thirds.build(c)
        self.assertNotIn(m.joint("fold").id,m.actuator_trnid[:,0])
        for t in np.linspace(s.start,s.top,9):
            v.joint("fold").qpos[0]=s.turn.at(t)[0][0]
            mj.mj_forward(m,v)
            np.testing.assert_allclose(v.body("pin").xpos,s.command(t)[0][:3],atol=1.e-7)
        grid=v.flexvert_xpos.reshape(7,5,3).copy()
        primary=grid.copy()
        primary[:2]=grid[3:5][::-1]+[0,0,.01]
        post=primary.copy()
        post[5:]=grid[2:4][::-1]+[0,0,.02]
        self.assertAlmostEqual(thirds.primary(primary,grid,7,5)["p90_mm"],0.)
        m=thirds.final(post,primary,7,5)
        self.assertAlmostEqual(m["cross90_mm"],0.)
        self.assertEqual(m["across"],1.)
        self.assertEqual(m["retained_mm"],0.)
        self.assertGreater(thirds.final(primary,primary,7,5)["cross_mm"],100.)

    def test_inverted_wrist(self):
        from robot.machine import rot
        for side in (1,-1):
            desired=rot(0,np.pi/2,side*np.pi/2)
            for s in np.linspace(0,np.pi,15):
                q=thirds.edges([.48,1.,np.pi/2,s],.108)[int(side<0)]
                np.testing.assert_allclose(rot(*q[3:]),desired,atol=1e-12)
            for p in (2.1,2.4,2.65):
                q=thirds.edges([.48,1.,np.pi-p,np.pi],.108)[int(side<0)]
                np.testing.assert_allclose(rot(*q[3:]),rot(0,p,side*np.pi/2),atol=1e-12)
