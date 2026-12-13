import unittest

from robot.park_view import relative
from scripts.switch_corners import cases,EXTREMES


class Timing(unittest.TestCase):
    def test_monitor_window(self):
        for step in (.00025,.000125):
            release=40.06
            mark=round(release/step)
            labels=[(i,t) for i in range(mark-round(.41/step),mark+round(.82/step))
                    if (t:=relative(i,release,step)) is not None]
            self.assertEqual([t for i,t in labels],list(range(-400,800,5)))
            self.assertEqual(labels[114],(mark+round(.17/step),170))
            self.assertIsNone(relative(mark+1,release,step))

    def test_clock_alignment(self):
        for step,release in [(.0003,.3),(.000125,.30001)]:
            self.assertRaises(ValueError,relative,round(release/step),release,step)

    def test_switch_bounds(self):
        grid=list(cases())
        self.assertEqual(len(grid),64)
        for ix in (196,198):
            for dt in (.00025,.000125):
                rows=[c for c in grid if c["matched_case"]==ix and c["dt"]==dt]
                self.assertEqual([(1000*c["diameter"],round(1000*(c["marked_diameter"]-c["diameter"]),1),
                                   c["button_offset"]*1000,c["trigger_k"]) for c in rows],list(EXTREMES))
                self.assertEqual({(c["park_request"],c["series"]["opening"]) for c in rows},{(24,.024)})
