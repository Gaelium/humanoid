import json
import unittest

import mujoco as mj
import numpy as np

from robot import flap
from robot.ledger import ROOT
from robot.run import expand


class Board(unittest.TestCase):
    def test_free_panel_kinematics(self):
        for c in expand(json.loads((ROOT/"scenes/paneltime.json").read_text())):
            b,m,v,xml,s=flap.build(c)
            self.assertEqual(m.opt.jacobian,mj.mjtJacobian.mjJAC_DENSE)
            self.assertEqual(m.joint("fold").type[0],mj.mjtJoint.mjJNT_HINGE)
            self.assertNotIn(m.joint("fold").id,m.actuator_trnid[:,0])
            self.assertEqual(len(m.flex_vertbodyid),35)
            for t in np.linspace(s.start,s.top,6):
                v.joint("fold").qpos[0]=s.turn.at(t)[0][0]
                mj.mj_forward(m,v)
                np.testing.assert_allclose(v.body("pin").xpos,s.command(t)[0][:3],atol=1e-8)
            for t in [s.first.duration,s.arrive,s.start,s.open,s.home]:
                np.testing.assert_allclose(s.command(t-1.e-6),s.command(t+1.e-6),atol=1e-7)

    def test_ideal_mirrored_crossfold(self):
        c=expand(json.loads((ROOT/"scenes/paneltime.json").read_text()))[0]
        b,m,v,xml,s=flap.build(c)
        initial=v.flexvert_xpos.reshape(7,5,3).copy()
        initial[:3]=initial[-3:][::-1]+[0,0,.01]
        x=initial.copy()
        x[:,3:]=x[:,:2][:,::-1]+[0,0,.02]
        results=flap.folded(x,initial,7,5)
        self.assertEqual(results["across"],1.)
        self.assertLess(results["cross90_mm"],1.e-6)
        self.assertLess(results["retained90_mm"],1.e-6)

    def test_press_from_opposite_side(self):
        c=expand(json.loads((ROOT/"scenes/holdline.json").read_text()))[0]
        b,m,v,xml,s=flap.build(c)
        self.assertLess(s.command(s.start)[1][1],0)
        self.assertLess(s.command(s.top)[1][1],-.36)
        self.assertGreater(s.command(s.start)[0][0]-s.command(s.duration)[0][0],.08)
        for t in [s.first.duration,s.arrive,s.start,s.start+8,s.clear_time,s.open,s.home]:
            np.testing.assert_allclose(s.command(t-1e-6),s.command(t+1e-6),atol=1e-7)
