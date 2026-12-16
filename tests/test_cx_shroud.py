"""Coverage, nesting and margin gates for a physically supported yaw envelope."""
import unittest
import numpy as np

from cx import shroud


class Cover(unittest.TestCase):
    def test_spacing_and_containment(self):
        fit = shroud.channel.fit("K")
        for name,boxes in shroud.shapes().items():
            gaps = shroud.margins(boxes,fit)
            self.assertEqual(gaps["pinion"],3.)
            self.assertAlmostEqual(gaps["rear"],89.8-shroud.REARS.get(name,76.))
        for bad in (shroud.box(76.,157.,61.,45.,123.),shroud.box(87.,157.,62.,45.,123.),
                    shroud.box(76.,158.,62.,45.,123.)):
            with self.assertRaises(ValueError):
                shroud.margins([bad],fit)

    def test_substitute_only_the_case(self):
        d,h,idx,ids = shroud.geometry()
        self.assertEqual((len(d),len(h),len(ids["step"])),(11,11,2))
        np.testing.assert_allclose(d[ids["L"][0]],[.1735,0.])
        np.testing.assert_allclose(h[ids["L"][0]],[.0405,.062,.039])
        self.assertLess(idx.max(),6)
        entry = dict(seed=2,task="drawer",group="witness",scan=dict(
            samples=1,walls=["opposite_return"],executed=True))
        original = dict(task="drawer",group="witness",n=2,walls=["opposite_return"],
                        gaps_mm=dict(C=-5.,forward=8.))
        raw = np.full((len(d),2),.010)
        raw[idx[0,0],1] = -.005
        raw[idx[1,0],1] = .008
        raw[idx[2,0],0] = -.002
        raw[ids["step"][1],1] = .003
        prior, = shroud.channel_screen.score([entry],raw,idx,{2:original})
        from unittest.mock import patch
        with patch.dict(shroud.case_panel.GROUPS,{"witness":1},clear=True):
            scores,details = shroud.analyze([entry],raw,idx,ids,{2:prior},{2:original})
            self.assertEqual(scores["L"]["witness"]["clears"],1)
            self.assertEqual(details["2"]["step"]["gap_mm"],3.)
            raw[ids["long"][0],1] = -.01
            with self.assertRaises(ValueError):
                shroud.analyze([entry],raw,idx,ids,{2:prior},{2:original})

    def test_new_overlap_rejects_even_when_clear_count_rises(self):
        a = dict(witness=dict(clears=34,vs_C=dict(gain=list(range(34))),vs_J=dict(new_overlap=[])),
                 gain=dict(vs_C=dict(loss=[]),vs_J=dict(new_overlap=[])))
        self.assertTrue(shroud.screen_gate(a))
        a["gain"]["vs_J"]["new_overlap"].append(42)
        self.assertFalse(shroud.screen_gate(a))
