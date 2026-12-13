import unittest
from itertools import product
from scripts.loaded_report import FACES,MODES,paired


class MatchedFactors(unittest.TestCase):
    def test_pairing_and_missing_metrics(self):
        rows=[dict(id=str(i),task="Sink",mode=m,motor=k,face=f,seed=s,
                   passed=f=="Step",slip_mm=i,slider_mm_s=i,gap_mm=None,
                   p05=2.,spring_N=30.,duty_ratio=.5,tip_mm=55.)
              for i,(s,m,f,k) in enumerate(product((33,77),MODES,FACES,("M1","M6")))]
        pairs=list(paired(rows[::-1],None))
        self.assertEqual(len(pairs),40)
        self.assertTrue(all(p["delta_gap_mm"] is None for p in pairs))
        self.assertEqual(sum(p["rescued"] for p in pairs),12)
        self.assertTrue(all(p["delta_slip_mm"]==2. for p in pairs if p["factor"]=="face"))
        self.assertEqual(len(list(paired(rows,"M"))),8)
        with self.assertRaises(AssertionError):
            list(paired(rows[1:],None))
