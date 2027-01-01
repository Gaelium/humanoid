"""The second form of sight (control/fitted.py): distances and rays, the fit on made-up frames of a made-up arm, the play of the joints, what two looks say together, and that it is off by default. No simulator."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from control import fitted, sight
from robot import home_view

CAM = home_view.calibration("right")
EYE = np.asarray(CAM.eye)


def some(rng, n=9):
    kind = np.array([6, 3, 5, 2] * 3)[:n]
    return fitted.Shapes(kind, rng.uniform(-.1, .1, (n, 3)), Rotation.random(n, random_state=4).as_matrix(), rng.uniform(.01, .05, (n, 3)))


class Geometry(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(1)

    def test_distance_is_that_of_the_first_form(self):
        s, X = some(self.rng), self.rng.uniform(-.2, .2, (500, 3))
        want = sight.least(X, [(int(k), p, R, z) for k, p, R, z in zip(s.kind, s.p, s.R, s.s)])
        d, who, out = s.look(X)
        np.testing.assert_allclose(d, want, atol=1e-12)
        np.testing.assert_allclose(s.least(X)[0], want, atol=1e-12)
        h = 1e-7
        slope = np.column_stack([(s.look(X + h * e)[0] - s.look(X - h * e)[0]) / (2 * h) for e in np.eye(3)])
        smooth = np.abs(np.linalg.norm(slope, axis=1) - 1) < 1e-4
        self.assertGreater(smooth.mean(), .95)
        np.testing.assert_allclose(out[smooth], slope[smooth], atol=1e-3)

    def test_rays_end_on_the_surface_and_pass_nothing(self):
        for i in range(4):
            s = some(self.rng).some([i])
            way = s.p[0] - EYE + self.rng.uniform(-.06, .06, (400, 3))
            t, _ = s.rays(EYE, way)
            hit = np.isfinite(t)
            self.assertGreater(hit.sum(), 30)
            self.assertLess(np.abs(s.least(EYE + way[hit] * t[hit, None])[0]).max(), 1e-9)
            for u in np.linspace(.8, 1.2, 81):            # a ray that is said to miss never comes inside
                self.assertGreater(s.least(EYE + way[~hit] * u)[0].min(), -1e-9)
            for u in np.linspace(.5, .999, 30):
                self.assertGreater(s.least(EYE + way[hit] * t[hit, None] * u)[0].min(), -1e-9)


def arm(place):
    """A hand of a palm and two fingers on a forearm, seen from the camera, that six joints move: three along the axes, three about them"""
    turn = Rotation.from_euler("xyz", (.3, -.4, .5)).as_matrix()
    at = np.array([[0., 0., 0.], [.05, .04, -.07], [.05, -.04, -.07], [-.16, 0., .05]])
    half = np.array([[.05, .06, .03], [.012, .012, .05], [.012, .012, .05], [.12, .03, .025]])
    names = ["apalm", "alpad", "arpad", "afore"]
    p, tip = place + at @ turn.T, place + turn @ (.05, 0., -.11)
    root = place + (-.35, 0., .1)
    dp, dw = np.zeros((6, 4, 3)), np.zeros((6, 4, 3))
    dt = np.zeros((3, 6))
    for j in range(3):
        dp[j], dt[:, j] = np.eye(3)[2 - j], np.eye(3)[2 - j]
        dw[3 + j], dp[3 + j], dt[:, 3 + j] = np.eye(3)[j], np.cross(np.eye(3)[j], p - root), np.cross(np.eye(3)[j], tip - root)
    return SimpleNamespace(names=names, kind=np.full(4, 6), size=half, hand=sight.HAND, p=p, R=np.tile(turn, (4, 1, 1)), tcp=dict(a=tip), dt=dict(a=dt), dp=dp, dw=dw, base=0., of=dict(a=np.ones(4, bool)), others=np.zeros(4, bool),
                           shapes=lambda which: fitted.Shapes(np.full(4, 6)[which], p[which], np.tile(turn, (4, 1, 1))[which], half[which]))


def frame(robot, t=(0., 0., 0.), y=np.zeros(6), w=np.zeros(3), wall=1.6, seed=0):
    """What the camera sees of it, when it stands t off, its joints y off and the camera is turned by w; a wall behind"""
    a, rng = fitted.Arm(robot, "a"), np.random.default_rng(seed)
    s = a.at(np.asarray(y, dtype=float)).moved(np.asarray(t, dtype=float), np.zeros(3))
    way = CAM.rays - np.cross(w, CAM.rays)          # a point p shows at p + w x (p - eye)
    way = way / (way @ CAM.axes[2])[:, None]
    z = np.minimum(s.rays(EYE, way)[0], wall)
    z = z + rng.normal(0., 1., len(z)) * .0012 * (.5 + .5 * z * z)
    return np.where((z > .28) & (rng.random(len(z)) > .055), np.rint(1e3 * z), 0).astype(np.uint16).reshape(CAM.height, CAM.width)


AHEAD = EYE + .8 * CAM.axes[2]


class Fit(unittest.TestCase):
    def test_finds_a_hand_that_stands_off_and_joints_that_read_wrong(self):
        robot = arm(AHEAD)
        for t, y in (((.009, -.007, .005), np.zeros(6)), ((-.006, .008, -.007), np.array([0., 0., 0., .004, -.004, .005]))):
            f = fitted.fit(frame(robot, t, y), CAM, robot, "a")
            self.assertLess(np.linalg.norm(f["seen"] - t - robot.dt["a"] @ y), .001)
            self.assertTrue(fitted.believed(f, fitted.Settings()))

    def test_a_corner_at_the_border_does_not_slide_one_step_on(self):
        side = AHEAD - .56 * CAM.axes[0]                                      # only the tips and an edge of the palm are in the picture
        robot, t = arm(side), np.array([-.005, .006, -.006])
        image = frame(robot, t)
        f = fitted.fit(image, CAM, robot, "a")
        self.assertLess(f["points"], 4000)
        self.assertLess(np.linalg.norm(f["seen"] - t), .003)

    def test_does_not_believe_what_is_no_hand(self):
        robot, s = arm(AHEAD), fitted.Settings()
        rng = np.random.default_rng(0)
        empty = np.where(rng.random((CAM.height, CAM.width)) > .05, 1600, 0).astype(np.uint16)
        self.assertIsNone(fitted.fit(empty, CAM, robot, "a"))
        self.assertIsNone(fitted.fit(np.zeros_like(empty), CAM, robot, "a"))
        flat = np.where(CAM.rays[:, 2].reshape(empty.shape) < 0, 800, 0).astype(np.uint16)       # a board where the hand should be
        self.assertFalse(fitted.believed(fitted.fit(flat, CAM, robot, "a"), s))
        self.assertFalse(fitted.believed(fitted.fit(frame(robot, (.06, .0, .0)), CAM, robot, "a"), s) and np.linalg.norm(fitted.fit(frame(robot, (.06, 0., 0.)), CAM, robot, "a")["seen"] - (.06, 0., 0.)) > .004)

    def test_a_turned_camera(self):
        robot, w = arm(AHEAD), np.array([.004, -.003, .002])
        f = fitted.fit(frame(robot, w=w), CAM, robot, "a")
        self.assertLess(np.linalg.norm(f["seen"] - np.cross(w, robot.tcp["a"] - EYE)), .001)


class Play(unittest.TestCase):
    def test_lies_on_the_side_of_the_last_motion(self):
        q, off = np.zeros(6), np.array([.0005, .007, -.007, .007, -.007, .007])
        np.testing.assert_allclose(fitted.ahead(None, [q + .001, q - np.r_[0., np.full(5, .1)]], q, off)[1:], .007)      # driven down: the joints lag above
        np.testing.assert_allclose(fitted.ahead(None, [q + np.r_[0., np.full(5, .1)]], q, off)[1:], -.007)
        still = fitted.ahead(None, [q, q], q, off)
        np.testing.assert_allclose(still[1:], off[1:])

    def test_small_readings_are_no_play(self):
        self.assertIsNone(fitted.ahead(None, [np.ones(6)], np.zeros(6), np.full(6, .001)))


class Looks(unittest.TestCase):
    def test_two_looks_tell_more_than_one_and_the_other_hand_gets_what_both_share(self):
        s, robot, t = fitted.Settings(), arm(AHEAD), np.array([.008, -.006, .004])
        m = fitted.Memory(s)
        m.add(dict(a=fitted.fit(frame(robot, t, seed=1), CAM, robot, "a", s)))
        r, dt = robot.tcp["a"] - EYE, robot.dt["a"]
        L = m.lever("a", dt, r)
        one = np.trace(L @ m.P @ L.T)
        self.assertLess(np.linalg.norm(L @ m.x - t), .001)
        other = m.lever("b", dt, r + (0., .3, 0.)) @ m.x
        self.assertLess(np.linalg.norm(other - t), .005)
        m.add(dict(a=fitted.fit(frame(robot, t, seed=2), CAM, robot, "a", s)))
        self.assertLess(np.trace(L @ m.P @ L.T), one)
        self.assertLess(np.linalg.norm(L @ m.x - t), .001)


class Told(unittest.TestCase):
    """The whole of it on a made-up robot: what is told is what will be off at the grip, with the play on the side to which the joints go last"""

    def test_what_will_be_off_at_the_grip(self):
        robot, t = arm(AHEAD), np.array([.007, -.005, .004])
        robot.tcp["b"], robot.dt["b"], robot.of["b"] = robot.tcp["a"], robot.dt["a"], np.zeros(4, bool)
        M, home = robot.dt["a"], robot.tcp["a"]                       # the joints that move the made-up arm; q = 0 is where it stands
        kin = SimpleNamespace(fk=lambda q: (home + M @ np.asarray(q), np.eye(3)), nudge=lambda q, d: (np.asarray(q) + np.r_[d[2], d[1], d[0], 0., 0., 0.], True))
        play = np.r_[0., np.full(5, .006)]
        for way in (1., -1.):                                         # from the look to the grip every joint goes by 50 mrad, up or down
            goal = way * np.r_[0., np.full(5, .05)]
            grip = SimpleNamespace(name="Grip", grip="a", t0=1., t1=2.)
            prog = SimpleNamespace(segments=[SimpleNamespace(name="Enter", grip="", t0=0., t1=1.), grip], at=lambda s, goal=goal: (0, (goal * min(s, 1.), np.zeros(6)), 0., 0, 0))
            image = frame(robot, t)
            with patch.object(fitted, "Robot", lambda *a, **k: robot):
                form = fitted.Second(prog, dict(a=kin, b=kin), None, CAM, sight.HAND, sight.MOUNT)
                none = {k: np.zeros(3) for k in "ab"}
                out, fits = form(image, "a", 0., 0., dict(a=-play, b=np.zeros(6)), dict(a=np.zeros(6), b=np.zeros(6)), None, none)
            np.testing.assert_allclose(fits["a"]["offset"], t + M @ play, atol=.001)                   # now it stands off by the play besides
            np.testing.assert_allclose(out["a"], t - way * M @ play, atol=.0015)                        # and then it lags behind the last motion
            self.assertTrue(fits["a"]["used"])


class Off(unittest.TestCase):
    def test_by_default(self):
        self.assertIs(sight.Settings().second, False)


if __name__ == "__main__":
    unittest.main()
