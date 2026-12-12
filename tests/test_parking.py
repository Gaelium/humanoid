import json
import unittest

import mujoco as mj

from robot import parking
from robot.ledger import ROOT
from robot.run import expand


class Parked(unittest.TestCase):
    def test_only_free_tool(self):
        g=expand(json.loads((ROOT/"scenes/rest.json").read_text()))
        for i in (0,36):
            m,v,_=parking.build(g[i])
            self.assertEqual(m.nu,0)
            self.assertEqual(m.joint("floating").type[0],mj.mjtJoint.mjJNT_FREE)
            self.assertEqual(m.njnt,3)
            self.assertEqual(mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,"base"),-1)
            self.assertEqual(mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,"stand")>=0,i==36)
