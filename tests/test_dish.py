import json
import unittest
import mujoco as mj

from robot.dish import build,solve
from robot.run import expand
from robot.ledger import ROOT


class Transfer(unittest.TestCase):
    def setUp(self):
        self.cases = expand(json.loads((ROOT/"scenes"/"plates.json").read_text()))

    def test_plate_is_free_and_unlinked(self):
        b,m,v,xml,path,release,start,end = build(self.cases[0])
        self.assertEqual(m.joint("plate").type[0], mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.neq, 2)
        self.assertTrue(all(t==mj.mjtEq.mjEQ_JOINT for t in m.eq_type))
        self.assertNotIn(m.joint("plate").id, set(m.eq_obj1id) | set(m.eq_obj2id))
        self.assertTrue(m.opt.enableflags & mj.mjtEnableBit.mjENBL_MULTICCD)
        self.assertGreater(path.duration-release, 2.)

    def test_contact_carry_release(self):
        row = {}
        solve(self.cases[0],row)
        self.assertEqual(row["outcome"],"pass",row["events"])
        metrics = row["metrics"]
        self.assertTrue(metrics["retained"])
        self.assertGreater(metrics["reaction_p05_N"],20)
        self.assertGreater(metrics["lift_end_mm"],130)
        self.assertGreater(metrics["separation_mm"],80)
