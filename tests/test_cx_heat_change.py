"""Only complete guard intervals can enter the operator-change comparison."""
from unittest import TestCase
from unittest.mock import patch
from cx.heat_change import Recording, exposure, target_window, summarize, TICKS, PERIOD_S, followup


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

    def test_exact_low_peak_is_below_76_without_censoring(self):
        rows = [(s,55. if s<10 else 76.,"rest") for s in range(-35,36)]
        r = Recording("device","full",rows)
        low = target_window([r],0.)
        edge = target_window([r],10.)
        self.assertEqual((low["below_76"],low["peak_C"]),(True,55.))
        self.assertEqual((edge["below_76"],edge["peak_C"]),(False,76.))
        summary = summarize([low,edge])
        self.assertEqual((summary["above_or_at_76"],summary["median_C"]),(1,65.5))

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

    def test_extension_does_not_score_primary_twice_or_count_predicted_peak_as_other(self):
        first = TICKS[-1]+PERIOD_S
        rows = [(first+i/2,87. if i in (0,1,9) else 62.,"rest") for i in range(-50,51)]
        r = Recording("device","new",rows)
        with patch("cx.heat_change.datetime") as clock,patch("cx.heat_change.guards",return_value=[r]):
            from datetime import datetime
            clock.now.return_value.timestamp.return_value = first+86400.
            clock.fromtimestamp.side_effect = datetime.fromtimestamp
            blocks = [followup(i) for i in (1,2,3)]
            self.assertRaises(ValueError,followup,0)
            self.assertRaises(ValueError,followup,4)
            clock.now.return_value.timestamp.return_value = first
            self.assertRaises(ValueError,followup,1)
        total = blocks[0]["total"]
        self.assertEqual((total["covered"],total["hot"],total["sides"]),(1,1,2))
        self.assertEqual(blocks[0]["outside"]["rates"]["all"]["seconds"],46.)
        self.assertEqual(blocks[0]["outside"]["rates"]["all"]["episodes"],1)
        self.assertEqual(sum(b["total"]["covered"] for b in blocks),1)
        self.assertEqual(len({r["target"] for b in blocks for r in b["observations"]}),36)
        self.assertEqual(len(TICKS),12)
        self.assertEqual(r.off(first-25,first+25),(50.,2,3))
