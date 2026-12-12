import unittest
from robot.run import expand
from scripts.unified import assemble,ROUTES
from scripts.palm_relief import outboard


class Unified(unittest.TestCase):
    def test_trials(self):
        seeds=set()
        for name,example in zip(ROUTES,(0,9,15,21,27,33,39)):
            study=assemble(name)
            cases=expand(study)
            self.assertEqual(len(cases),300)
            self.assertEqual([r["mode"] for r in cases],list("M"*100+"E"*100+"A"*100))
            for a,b,c in zip(cases[:100],cases[100:200],cases[200:]):
                self.assertEqual(dict(a,mode="E"),b)
                self.assertEqual(dict(b,mode="A"),c)
                self.assertNotIn(a["seed"],seeds)
                seeds.add(a["seed"])
            pilot=expand(outboard())[example]
            fresh=cases[0]
            for k,v in study["common"].items():
                self.assertEqual(v,pilot[k],(name,k))
            self.assertEqual(set(fresh),set(pilot)-{"origin_batch","origin_case"})
        self.assertEqual(seeds,set(range(61000,61700)))
