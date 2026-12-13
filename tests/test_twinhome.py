import unittest
import numpy as np

from scripts.house_trials import suite,chained
from robot import home_sequence,home_motion,home_layout,home_transfer
from robot.run import expand


class Integrated(unittest.TestCase):
    def test_same_platform(self):
        for s in (suite(True),suite(False),chained()):
            for c in expand(s):
                self.assertEqual(c["design"],"outboard155")
                self.assertEqual(c["short_end"],"ab")
                self.assertTrue(c["low_return"])
        modes=expand(suite(True))
        for mode in "ME":
            self.assertEqual([c["task"] for c in modes if c["mode"]==mode],list(home_layout.FULL))
        for a,b in zip(modes[:15],modes[15:],strict=True):
            self.assertEqual(dict(a,mode="E"),b)

    def test_kitchen_stow_and_continuity(self):
        c=expand(chained())[0]
        a,b,q=home_sequence.programs(c)
        np.testing.assert_array_equal(a.plan.path.values[0,1:].reshape(2,6),home_motion.stowed())
        for s,t in ((a,b),(b,q)):
            self.assertTrue(s.plan.check["feasible"])
            self.assertAlmostEqual(s.end,t.start)
            np.testing.assert_array_equal(s.plan.path.values[-1,1:],t.plan.path.values[0,1:])
        self.assertTrue(q.plan.check["feasible"])

    def test_open_donor_moves_away(self):
        c=next(c for c in expand(suite(True)) if c["task"]=="handoff")
        z,p,record=home_transfer.commands(c)
        self.assertTrue(record["executed"])
        i=p.names.index("Separate")
        self.assertEqual(p.grips[i],"b")
        rise=p.path.values[i+1,1:]-p.path.values[i,1:]
        self.assertAlmostEqual(rise[2],.072)
        np.testing.assert_allclose(np.delete(rise,2),0.)
