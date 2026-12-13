import unittest
from itertools import product

from scripts import edge_factor, gather_trials, two_drives
from scripts.motor_cut import END_CARD, TEXT, FPS, HOLD, edl
from robot.ledger import canonical


class Identification(unittest.TestCase):
    def test_probe_controls(self):
        prior = list(gather_trials.edges())
        now = list(edge_factor.cases())
        self.assertEqual(now[:3], list(two_drives.cases())[:3])
        self.assertEqual([now[3], now[4], now[8]], prior[:3])
        self.assertEqual(len(set(map(canonical, now))), 20)
        self.assertEqual(len(set(map(canonical, now)) & set(map(canonical, prior))), 9)
        for row, (rate, motor, spring, wire) in zip(now[4:], product(
                (.015, .018), ("m1", "m6"), ("staged", "early"), (False, True)), strict=True):
            p = row["series"]
            self.assertEqual((p["speed"], p["plant"], p["spring"]), (rate, motor, spring))
            self.assertEqual(row.get("jaw_wire"), "three" if wire else None)
            self.assertEqual(row.get("jaw_tags"), "ab" if wire else None)
            self.assertTrue(row["gather_probe"])

    def test_uncut_duration(self):
        clips = [dict(frames=296) for _ in TEXT]
        data = edl(clips)
        self.assertEqual(data["frames"], 3 * 296 + 4 * FPS * HOLD)
        self.assertAlmostEqual(data["seconds"], 64.4)
        self.assertLessEqual(len(END_CARD[-1]), 80)
