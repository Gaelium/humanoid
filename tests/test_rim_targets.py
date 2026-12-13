import unittest
from robot import cycle
from scripts.rim_targets import trials,LEVELS,choose,regression,INPUTS


class Target(unittest.TestCase):
    def test_select_common_reference_and_recheck_both_loads(self):
        from scripts.cloth_report import groups
        g=groups(INPUTS)
        self.assertEqual(choose(g),("packed155",.028))
        rows=list(regression(g))
        self.assertEqual([r["matched_case"] for r in rows],list(range(108,144)))
        self.assertTrue(all(r["lip"]==.028 and r["design"]=="packed155" for r in rows))
        self.assertEqual(sum(r["task"]=="load" for r in rows),24)
        self.assertEqual(sum(r["task"]=="unload" for r in rows),12)
        # One lost clearance changes the whole selection, including other modes.
        g["rimtarget"][1]["metrics"]["guide_sweep"]["lower_mm"]=1.9999
        self.assertEqual(choose(g),("packed159",.028))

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
