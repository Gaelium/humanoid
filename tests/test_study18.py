"""Study 18: the split of the requests, the replay of a form over stored looks and its score. Made-up data, no simulator and nothing from work/study18-looks."""
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from control import sight
from study18 import lists, looks


def shape(half=(.05, .04, .03)):
    """Points on three faces of a box with .3 mm of noise, and the model of it: a palm, and a wall far away"""
    rng = np.random.default_rng(3)
    p = rng.uniform(-1., 1., (6000, 3)) * half
    for axis in range(3):
        p[axis::3, axis] = half[axis] * (1 if axis else -1)
    names = ["apalm", "wall"]
    return p + rng.normal(0., .0003, p.shape), looks.Model(names, np.array([6, 6]), np.array([half, (.01, 1., 1.)]), np.array([[0., 0., 0.], [1., 0., 0.]]), np.tile(np.eye(3).ravel(), (2, 1)))


class Split(unittest.TestCase):
    def test_by_requests_and_even(self):
        z = lists.halves()
        self.assertEqual(len(z), 91)
        self.assertEqual(sorted(sum(x == h for x in z.values()) for h in ("find", "check")), [45, 46])
        for _, name, i, *_ in lists.TROUBLE + lists.PLAIN:
            self.assertIn((name, i), z)
        self.assertEqual(z, lists.halves())

    def test_lists(self):
        self.assertEqual(len(lists.drawn()), 53)
        self.assertEqual(len({x[:3] for x in lists.TROUBLE if x[4] == "refused"}), 27)
        self.assertEqual(sum(x[0] in lists.PAIRS for x in lists.strange()), 2)
        self.assertEqual(len(lists.TROUBLE) + len(lists.PLAIN), 41)


class Find(unittest.TestCase):
    def test_the_stored_model_serves_the_fit_of_sight(self):
        points, model = shape()
        f = looks.find(points + (.006, -.004, .005), model, "a")
        self.assertLess(np.abs(f["offset"] - (.006, -.004, .005)).max(), .0005)
        self.assertGreater(f["points"], sight.Settings.points)

    def test_nothing_stays_patched(self):
        plain = sight.shapes
        looks.find(*shape(), "a")
        self.assertIs(sight.shapes, plain)


class Forms(unittest.TestCase):
    """Two hands, a look at Reach and one at Enter. Hand a: found 8 mm off in height, then right."""

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.home = Path(self.folder.name)
        for x in ("runs", "programs", "truth"):
            (self.home / x).mkdir()
        s = dict(points=300, rest=.0007, firm=.008, most=.025, change=.008, bulk=0.)
        q = {k: [0.] * 6 for k in "ab"}
        fit = lambda x, points=900: dict(offset=x, points=points, rest=.0004, firm=.03)
        look = lambda at, fits, used: dict(at=at, n=1, t=1., exposed=.9, arms="ab", base=0., open=dict(a=.1, b=.1), phase="Reach", plan=q, trim={k: [0.] * 4 for k in "ab"}, shift={k: [0.] * 3 for k in "ab"}, goals={}, now={},
                                           read=dict(q=q), q=q, fits=fits, notes=[dict(hand=k, used=k in used) for k in "ab"])
        seen = [look("Reach", dict(a=fit([0., 0., .008]), b=None), "a"), look("Enter", dict(a=fit([0., 0., -.001]), b=fit([.001, 0., .0065])), "b")]
        meta = dict(run="r", program="p", set="dev150", index=0, task="mug", robot="simple", body="outboard155", hand="broad", settings=s, looks=seen, names=["apalm"], segments=[dict(name="Reach", t0=0., t1=1., grip=""), dict(name="Grip", t0=1., t1=2., grip="ab")],
                    phases=[dict(phase="Grip", plan=q, base=0., trim={}, goals={}, now=dict(a=[1., 1., .5, 0.], b=[1., 1., 1., 0.]))])
        f = io.BytesIO()
        np.savez(f, images=np.zeros((2, 384, 512), np.uint16), xpos=np.zeros((2, 1, 3)), xmat=np.zeros((2, 1, 9)), type=np.array([6]), size=np.ones((1, 3)), meta=np.frombuffer(json.dumps(meta).encode(), dtype=np.uint8))
        (self.home / "runs" / "r.npz").write_bytes(f.getvalue())
        (self.home / "index.json").write_text(json.dumps([dict(run="r", program="p", set="dev150", index=0, task="mug", robot="simple", half="find", looks=2)]))
        hands = {k: dict(true_mm=[0., 0., 0.], turn_mrad=[0., 0., 0.], sent_mm=[0., 0., 0.]) for k in "ab"}
        (self.home / "truth" / "truth.json").write_text(json.dumps(dict(r=dict(condition="none", variant=None, why="plain", ok=True, true=dict(looks=[dict(t=1., hands=hands)] * 2, phases=[dict(phase="Grip", t=2., hands=hands)])))))

    def tearDown(self):
        self.folder.cleanup()

    def test_the_form_of_today(self):
        run, = looks.load("find", home=self.home)
        z = looks.play(run, looks.stored)
        self.assertEqual([sorted(x) for x in z["found"]], [["a"], ["b"]])           # the first holds for both hands, and a second one 9 mm from it is refused
        np.testing.assert_allclose(z["goals"]["a"], [0., 0., -.008])
        np.testing.assert_allclose(z["goals"]["b"], [-.001, 0., -.0065])

    def test_score(self):
        run, = looks.load(home=self.home)
        z = looks.play(run, looks.stored)
        hands, believed = looks.errors(dict(r=z), self.home)
        self.assertAlmostEqual(hands["r", "a"]["off"], 4.)                          # 8 mm, of which the arm makes half
        self.assertAlmostEqual(hands["r", "b"]["off"], float(np.hypot(1., 6.5)))
        self.assertEqual({x["best"] for x in hands.values()}, {0.})
        self.assertEqual([round(x["off"], 3) for x in believed], [8., round(float(np.hypot(1., 6.5)), 3)])
        self.assertEqual(looks.score(dict(r=z), self.home, quiet=True)["simple, all"], (1, 2, 2, 2))

    def test_a_form_that_sees_nothing(self):
        run, = looks.load(home=self.home)
        z = looks.play(run, lambda look, goals, state: {})
        self.assertTrue(z["again"])
        self.assertEqual((z["goals"], [x["off"] for x in looks.errors(dict(r=z), self.home)[0].values()]), ({}, [0., 0.]))

    def test_the_other_half_is_empty(self):
        self.assertEqual(list(looks.load("check", home=self.home)), [])


class Kept(unittest.TestCase):
    def test_the_counts_of_the_two_halves_make_the_whole(self):
        """study18/present.json, the line to beat"""
        kept = json.loads((Path(looks.__file__).parent / "present.json").read_text())
        for title, whole in kept["both"].items():
            self.assertEqual([a + b for a, b in zip(kept["find"][title], kept["check"][title], strict=True)], whole, title)
        for robot in looks.ROBOTS:
            parts = [kept["both"][f"{robot}, {x}"] for x in ("moved camera or no error", "turned camera")]
            self.assertEqual([sum(x) for x in zip(*parts)], kept["both"][f"{robot}, all"])


if __name__ == "__main__":
    unittest.main()
