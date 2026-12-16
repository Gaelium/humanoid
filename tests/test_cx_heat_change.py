"""Only complete guard intervals can enter the operator-change comparison."""
from unittest import TestCase
from cx.heat_change import Recording, exposure, target_window, summarize, TICKS


class Change(TestCase):
    def test_censored_peak_and_uncovered_gap(self):
        rows = [(s,56.,"rest") for s in range(-30,31,5)]
        r = Recording("native","first",rows)
        record = target_window([r],0.)
        self.assertTrue(record["covered"] and record["below_76"] and record["requested_rest"])
        self.assertIsNone(record["peak_C"])
        self.assertIsNone(summarize([record])["median_C"])
        self.assertIsNone(Recording("device","other",rows).window(0.))
        self.assertIsNone(Recording("native","gap",rows[:6]+rows[7:]).window(0.))
        self.assertFalse(target_window([r],50.)["covered"])
        self.assertRaises(ValueError,target_window,[r,r],0.)

    def test_off_window_time_episodes_and_exact_boundaries(self):
        base = TICKS[3]
        rows = [(base+i/2,86. if i in (-9,-8,-4,-1,0,1,4,8,11) else 50.,
                 "run" if i==0 else "rest") for i in range(-50,51)]
        r = Recording("device","a",rows)
        v = r.window(base)
        self.assertTrue(v["high"])
        self.assertFalse(v["requested_rest"])
        self.assertEqual(r.off(base-25,base+25),(46.,3,4))
        result = exposure([r],base-25,base+25)
        self.assertEqual(result["rates"]["all"],result["rates"]["device"])
        self.assertEqual(result["rates"]["all"]["episodes"],3)
        self.assertRaises(ValueError,exposure,[r,r],base-25,base+25)
        t = summarize([target_window([r],base),dict(covered=False)])
        self.assertEqual((t["planned"],t["covered"],t["hot"],t["hot_sides"],t["sides"]),(2,1,1,0,2))

    def test_gap_time_does_not_inflate_exposure(self):
        rows = [(0.,58.,"rest"),(1.,58.,"rest"),(11.,86.,"rest"),(12.,86.,"rest")]
        self.assertEqual(Recording("native","m",rows).off(0.,12.),(2.,1,1))
        self.assertEqual(Recording("native","m",rows).off(.8,11.),(1.-.8,0,0))
