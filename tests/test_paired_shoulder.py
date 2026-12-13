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

    def test_stick_sets_and_reserve(self):
        from scripts import press_broad as broad
        from scripts.wire_transfer import starts
        old=starts("three",.25)
        for setting in broad.PAIRS:
            trials=list(broad.cases(setting))
            self.assertEqual(len(trials),96)
            self.assertEqual(len({c["matched_case"] for c in trials}),96)
            self.assertEqual({c["mode"] for c in trials},{"M","E","A"})
            for c in trials:
                self.assertEqual(c["tool"],"stick")
                a=old[c["matched_case"]]
                self.assertEqual(c,dict(a,series=dict(a["series"],spring=setting[0],opening=setting[1])))
        with self.assertRaises(ValueError):
            list(broad.cases(None))
        g=dict(lastpress=[],pressmargin=[])
        for name,rows in (("lastpress",release_return.sticks()),("pressmargin",trigger_margin.cases())):
            for c in rows:
                z=dict(speed_mm_s=31.,slider_mm_s=28.)
                m=dict(early_fast_mm=1.,early_mm=.9,late_fast_mm=1.78 if name=="lastpress" else 1.55,
                       late_mm=1.5,jaw_drive=dict(a=z,b=z))
                g[name].append(dict(initial=c,metrics=m,events=[]))
        self.assertEqual(broad.choose(g),("middle",.027))
        g["pressmargin"][6]["metrics"]["late_fast_mm"]=1.600001
        self.assertEqual(broad.choose(g),("early",.024))
        g["pressmargin"][0]["metrics"]["jaw_drive"]["b"]["speed_mm_s"]=36.01
        self.assertIsNone(broad.choose(g))
