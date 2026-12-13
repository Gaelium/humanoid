import unittest
from scripts.rim_report import METRICS,paired
from scripts.rim_targets import BASE,choose


class RimAnalysis(unittest.TestCase):
    def test_delta_keeps_the_original_observation(self):
        refs=[dict(id=str(i),matched_case=i,level=0,mode="A",task="Unload",face="Step",motor="M6",
                   seed=24001,passed=False,**dict.fromkeys(METRICS,1.)) for i in range(108,156)]
        new=dict(refs[-1],source="155",id="again",level=2,passed=True,lower_mm=4.)
        pair,=paired(refs+[new])
        self.assertTrue(pair["rescued"])
        self.assertEqual(pair["delta_lower_mm"],3.)
        self.assertEqual(pair["delta_correct_x_mm"],0.)
        with self.assertRaises(AssertionError):
            list(paired(refs+[dict(new,mode="M")]))

    def test_shortest_reach_requires_every_start(self):
        from scripts.rim_targets import LEVELS
        def row(i,level):
            design,lip=level
            return dict(seed=24001 if i>=144 else 24000,design=design,outcome="pass",
                        initial=dict(matched_case=i,lip=lip,design=design),
                        metrics=dict(guide_sweep=dict(lower_mm=4. if level!=BASE else 3.,uncertainty_um=8.),
                                     slip_mm=1.))
        g=dict(reachrack=[row(i,BASE) for i in range(108,156)],stempilot=[],
               rimtarget=[row(i,level) for level in LEVELS for i in range(144,156)])
        self.assertEqual(choose(g),("packed155",.028))
        g["rimtarget"][12]["metrics"]["guide_sweep"]["uncertainty_um"]=11.
        self.assertEqual(choose(g),BASE)
        g["reachrack"][-1]["outcome"]="fail"
        self.assertEqual(choose(g),("packed159",.024))
