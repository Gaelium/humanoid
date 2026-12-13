import unittest
from robot import cycle
from scripts.rim_targets import trials,LEVELS


class Target(unittest.TestCase):
    def test_second_unload(self):
        rows=list(trials())
        self.assertEqual(len(rows),36)
        self.assertEqual({(c["matched_case"],c["design"],c["lip"]) for c in rows},
                         {(i,*z) for i in range(144,156) for z in LEVELS})
        for c in rows[:3]:
            plan,_=cycle.reference(c,c["radius"])
            transfer,=[s for s in plan if s.name=="transfer"]
            for t,station in ((transfer.path.t[1],.31),(transfer.release,.85)):
                pose=transfer.pose(t)
                self.assertEqual(list(pose[3:]),[0.,0.,0.])
                self.assertAlmostEqual(pose[2]-station,2*.12+c["lip"])
