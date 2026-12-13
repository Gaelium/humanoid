from unittest import TestCase
from scripts import shoulder_refine,corner_trials,trigger_margin,release_return


class PairedInputs(TestCase):
    def test_controlled_refinements(self):
        before=list(corner_trials.cases())
        new=list(shoulder_refine.cases())
        self.assertEqual(len(new),30)
        for i,(a,b) in enumerate(zip(before,new,strict=True)):
            self.assertEqual(b["dt"],1./96000.)
            self.assertEqual(b["order"],4 if i>=10 else 2)
            self.assertEqual(dict(a,dt=b["dt"],order=b["order"]),b)
            self.assertEqual(b["mesh"],[49,37] if i>=20 else [25,19])
            self.assertTrue(b["face_trace"] and b["inspect_faces"])
            self.assertEqual(b["matched_case"],corner_trials.PICKS[i%10])

    def test_trigger_rate_only(self):
        before=[v for i,v in enumerate(release_return.sticks()) if i%24>=12]
        new=list(trigger_margin.cases())
        self.assertEqual(len(new),24)
        for a,b in zip(before,new,strict=True):
            self.assertEqual(b,dict(a,series=dict(a["series"],opening=b["series"]["opening"])))
            self.assertAlmostEqual(b["series"]["opening"],a["series"]["opening"]+.003)
            self.assertEqual(a["series"]["spring"],b["series"]["spring"])
            self.assertTrue(b["fast_switch"] and b["release_trace"])
