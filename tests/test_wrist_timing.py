import unittest
from robot.stand import Stand
from scripts.wrist_gears import trials as geared
from scripts.wrist_timing import choose,trials,challenge


class Timing(unittest.TestCase):
    def test_preserve_everything_except_tempo(self):
        before={c["wrist_case"]:c for c in geared()
                if c["wrist_plant"]["gears"]=="three" and c.get("park_down",0)>=0.}
        rows=list(trials())
        self.assertEqual(len(rows),24)
        for j,c in enumerate(rows):
            a=before[c["wrist_case"]]
            self.assertEqual(a,dict(c,tempo=a["tempo"]))
            self.assertAlmostEqual(Stand(a).enter,Stand(c).enter)
            self.assertAlmostEqual(Stand(a).duration-Stand(a).exit,Stand(c).duration-Stand(c).exit)
            self.assertAlmostEqual(c["tempo"]/a["tempo"],1.2 if j<12 else 1.4)

    def test_selection_includes_every_motor(self):
        rows=[dict(case=j,initial=c,outcome="pass") for j,c in enumerate(trials())]
        self.assertEqual(choose(list(reversed(rows))),1.2)
        rows[1]["outcome"]="fail"
        self.assertEqual(choose(rows),1.4)
        rows[23]["outcome"]="fail"
        with self.assertRaises(ValueError):
            choose(rows)
        for factor in (1.2,1.4):
            commands=list(challenge(factor))
            self.assertEqual(len({c["wrist_case"] for c in commands}),24)
            self.assertEqual(sum(c["mode"]=="A" for c in commands),12)
