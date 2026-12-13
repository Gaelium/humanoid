from collections import Counter
import unittest

from robot.pin_law import configuration
from scripts import rate_window as cuts


class Sorting(unittest.TestCase):
    def test_windows(self):
        for rule in cuts.EARLIER:
            z=list(cuts.controls(rule))
            self.assertEqual(len(z),432)
            self.assertEqual(len(set(map(cuts.canonical,z))),432)
            for c in z:
                a,b=configuration(c["series"]["cartridge"])[1]
                self.assertTrue(1.<=a<=1.05 and .95<=b<=1.)
            base=list(cuts.reserved(rule))
            self.assertEqual(len(set(k for k,d in base)),18)
            for schedule in (base[::2],base[1::2]):
                for j in range(4,10):
                    self.assertEqual(Counter(k[j] for k,d in schedule),Counter("000111222"))
            for (x,d),(y,e) in zip(base[::2],base[1::2],strict=True):
                self.assertEqual(x[:4],y[:4])
                self.assertEqual(d,-e)

    def test_fresh_stops(self):
        data=list(cuts.fresh())
        self.assertEqual(len(data),288)
        for c in data:
            self.assertNotIn(c["shift_um"],cuts.trial.NEW_SHIFTS+cuts.trial.pin_phase.SHIFTS)
            self.assertEqual(c["jaw_tags"],"b")
            self.assertAlmostEqual(c["dt"],1./48000)

    def test_measurable_bands(self):
        from scripts.rate_report import bands
        for got,target in zip(bands(),[(2.24,2.352,2.296,.056),(17.461,18.38,17.9205,.4595)],strict=True):
            for value,ref in zip(got,target,strict=True):
                self.assertAlmostEqual(value,ref)
            a,b,c,h=got
            self.assertAlmostEqual(c-h,a)
            self.assertAlmostEqual(c+h,b)
        for rule in cuts.EARLIER:
            test={k for k,x in cuts.reserved(rule)}
            self.assertTrue(test.isdisjoint(k for k,x in cuts.bounds(rule)))
            for phase in (0,1):
                rows=list(cuts.reserved(rule))[phase::2]
                self.assertEqual(len({configuration(k)[1] for k,_ in rows}),9)
