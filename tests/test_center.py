"""The extra passive joint must carry both pads together and leave the other hand alone."""
import unittest
import mujoco as mj
import numpy as np

from robot.stand import build
from scripts.center_trials import floating,guide


class Float(unittest.TestCase):
    def test_guides(self):
        c=dict(guide()["cases"][0],probe_force=1.25,slide_friction=.28,variation=False)
        _,old,start,*_=build(c)
        b,m,v,*_=build(dict(c,center_guides=floating(260)))
        self.assertAlmostEqual(m.body_mass.sum(),old.body_mass.sum())
        self.assertEqual(m.nq,old.nq+1)
        self.assertEqual(m.nu,old.nu)
        self.assertEqual(m.neq,old.neq)
        before=[v.geom(k).xpos.copy() for k in ("blpad","brpad","bguide","bpalm","alpad")]
        v.joint("bcenter").qpos[0]=.002
        mj.mj_forward(m,v)
        for i,k in enumerate(("blpad","brpad","bguide","bpalm","alpad")):
            d=v.geom(k).xpos-before[i]
            self.assertAlmostEqual(np.linalg.norm(d),.002 if i<3 else 0.)
        self.assertLess(m.geom("bpalm").pos[0]+m.geom("bpalm").size[0],
                        m.geom("blstem").pos[0]-m.geom("blstem").size[0])
        with self.assertRaisesRegex(ValueError,"guide"):
            build(dict(c,center_guides=floating(-1)))
