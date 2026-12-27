"""Options of arm.player for soft servos (level, calm, patient feeling), and the plate judged by its own axis. All on made-up time; about a minute."""
import unittest
from unittest import mock

import numpy as np

from arm import player, predict, robot, setup, trial, watch

CONFIG = setup.mock_config()
ON = dict(feel="patient", level=True, calm=.4)


def one(kind, arm, i, options, wrap=None):
    return trial.run(predict.frozen(kind)[0][i], CONFIG, predict.draw(predict.ASSUMED, arm), 1000 * arm + i, arm=arm, options=options, wrap=wrap)


class Seen:
    """Around the player: what it wanted, step by step"""
    def __init__(self, inner, *_):
        self.inner, self.rows = inner, []

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def step(self, reading):
        c = self.inner.step(reading)
        if c is not None:
            p = self.inner
            self.rows.append((p.segs[p.k].phase, c.phase, c.q["a"].copy(), p.last.copy(), p.floor))
        return c

    def after(self, *_):
        pass


def watched(kind, arm, i, options):
    kept = []

    def wrap(*x):
        kept.append(Seen(*x))
        return kept[0]
    return one(kind, arm, i, options, wrap), kept[0]


class Options(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.off, cls.plain = watched("spoon", 91001, 0, dict(feel=True))
        cls.on, cls.level = watched("spoon", 91001, 0, ON)

    def test_off_is_the_player_of_before(self):
        """The numbers are of a28ed60"""
        m = self.off["metrics"]
        self.assertEqual((self.off["cause"], m["felt_mm"], round(self.off["duration_s"], 2)), ("gripping", 8.18, 8.34))
        self.assertTrue(all((q == p).all() and floor is None and phase == said for phase, said, q, p, floor in self.plain.rows))

    def test_an_unknown_way_to_feel_is_refused(self):
        with self.assertRaises(ValueError):
            one("spoon", 91001, 0, dict(feel="softly"))

    def test_a_soft_arm_finds_the_table_and_takes_the_spoon(self):
        low = predict.draw(predict.ASSUMED, 91001)["low_mm"]
        self.assertGreater(self.off["metrics"]["felt_mm"] - low, 5.)        # friction took free air for the table
        self.assertLess(abs(self.on["metrics"]["felt_mm"] - low), 3.)
        self.assertTrue(self.on["delivered"], self.on["cause"])

    def test_no_goal_goes_lower_than_the_touch(self):
        rows = [(q, floor) for *_, q, _, floor in self.level.rows if floor is not None]
        self.assertGreater(len(rows), 50)
        self.assertGreater(min(self.level.fingertip(q)[2] - floor for q, floor in rows), -2e-4)

    def test_the_hop_off_the_table_does_not_tremble(self):
        said = [said for phase, said, *_ in self.level.rows if phase == "back off"]
        self.assertEqual(said[:3], ["+feel table"] * 3)                     # and once it is off the table every encoder is asked for a sign of life again
        self.assertEqual(said[-1], "back off")

    def test_what_is_added_stays_small(self):
        self.assertLessEqual(max(np.abs(q - p).max() for _, _, q, p, _ in self.level.rows), player.MOST + .06)      # the last: a goal that the floor lifts

    def test_calm_is_slower(self):
        test, spec = trial.place(predict.frozen("block")[0][0], trial.nominal_sheet()), robot.spec_for(CONFIG)
        fast, slow = (player.plan(test, spec, trial.kin_for(spec), calm=c) for c in (None, .4))
        self.assertTrue(all(np.array_equal(a.path, b.path) and a.seconds <= b.seconds for a, b in zip(fast, slow)))
        self.assertGreater(sum(s.seconds for s in slow), sum(s.seconds for s in fast) + 1.)

    def test_gentle_and_way_change_only_what_they_name(self):
        spec = robot.spec_for(CONFIG)
        kin, test = {robot.TAG: trial.kin_for(spec)}, trial.place(predict.frozen("plate")[0][2], trial.nominal_sheet())
        plain, other = (player.make(test, spec, kin, **o).segs for o in ({}, dict(gentle=2., way=.07)))
        self.assertEqual([s.phase for s in plain], [s.phase for s in other])
        for a, b in zip(plain, other):
            least = dict(lift=2., lower=2., leave=2., home=4.).get(a.phase)
            if least:
                self.assertGreaterEqual(b.seconds, least)
            elif a.phase in ("close", "carry", "open"):
                self.assertEqual(a.seconds, b.seconds)
        tip = lambda s, k: kin[robot.TAG].fk(s.path[k])[0]
        self.assertAlmostEqual(np.linalg.norm(tip(plain[1], 0) - tip(plain[1], -1)), .035, places=3)
        self.assertAlmostEqual(np.linalg.norm(tip(other[1], 0) - tip(other[1], -1)), .07, places=3)
        self.assertLess(np.linalg.norm(tip(plain[1], -1) - tip(other[1], -1)), .001)

    def test_a_frozen_encoder_still_stops_the_arm(self):
        """The options push the goals on when a joint seems to stay behind, so a dead encoder must not be left to them"""
        for k, phase, most in ((2, "carry", 2500), (4, "+feel table", 5500)):       # ms. In the descent nothing trembles: 3.7 s was the median of 18, 4.6 s the worst (study of 26 December 2026)
            row, _ = watch.one(predict.frozen("spoon")[0][0], predict.draw(predict.ASSUMED, 91002), 91002000, 91002, ON, f"encoder {k} freezes", phase, .3)
            self.assertTrue(row["came"], f"the try ended before {phase}, so this shows nothing: take another")
            self.assertNotIn(row["stop"], ("done", "owner_key"), k)
            self.assertLess(row["to_stop_ms"], most, k)


class Plate(unittest.TestCase):
    """A round plate that rolled on in its slot stands as upright as before."""
    def said(self, roll=0., tip=0., heading=0.):
        c, s = lambda d: np.cos(np.radians(d)), lambda d: np.sin(np.radians(d))

        def row(t, z, roll=0., tip=0., heading=0.):
            about = lambda k, d: {"z": np.array([[c(d), -s(d), 0.], [s(d), c(d), 0.], [0., 0., 1.]]), "x": np.array([[1., 0., 0.], [0., c(d), -s(d)], [0., s(d), c(d)]])}[k]
            R = about("z", heading) @ about("x", 90. + tip) @ about("z", roll)          # its own z is the axis of the plate and lies level
            return dict(t=t, p=[0., 0., z], up=R[2].tolist(), x=R[:, 0].tolist(), on=True, fixed=0., moving=0., support=0., table=0.)
        rows = [row(0., .08), row(1., .12)] + [row(2. + .05 * i, .08, roll, tip, heading) for i in range(13)]
        return trial.judge("plate", rows, (0., 0.))

    def test_a_turn_about_its_own_axis_is_no_fall(self):
        worked, m = self.said(roll=22.5)
        self.assertTrue(worked)
        self.assertEqual((m["stands"], m["unturned"]), (True, False))       # the answer by the rule before 27 December 2026 stays in the log, and the forecast counts it apart
        self.assertAlmostEqual(abs(m["rolled_deg"]), 22.5, places=1)
        self.assertTrue(self.said()[1]["unturned"])
        with mock.patch.object(trial, "ROLLS", False):
            self.assertFalse(self.said(roll=22.5)[0])
        turned = dict(delivered=True, strict=True, events=[], cause="none", metrics=dict(m, table_N=0., touch_N=0.))
        self.assertEqual({k: v for k, v in predict.counts([turned, dict(turned, metrics=dict(turned["metrics"], unturned=True))]).items() if k in ("worked", "turned")}, dict(worked=2, turned=1))

    def test_a_plate_that_tips_or_points_elsewhere_does_not_stand(self):
        with mock.patch.object(trial, "ROLLS", True):
            self.assertTrue(self.said(tip=8.)[0])
            for z in (dict(tip=12.), dict(heading=12.), dict(tip=12., roll=22.5)):
                self.assertFalse(self.said(**z)[0], z)


if __name__ == "__main__":
    unittest.main()
