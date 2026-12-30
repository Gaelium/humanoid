"""The further frames of the robot's own camera (plant/frames.py), the turned camera as a condition, and options that hold for some tasks only (control.chosen). Everything simulated."""
import copy
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

import bodies
import control
import plant
from control import sight
from plant import attempts, candidate7, frames
from rig import api
from robot.home_layout import FULL
from score import conditions, controllers, run, sets

SHELF = dict(sight=dict(skip=["shelf"]), edge=dict(tasks=["shelf"]))


def known(index, name="dev150", **planner):
    case = sets.request(name, index)
    return controllers.known(controllers.brief(case, {}), case["room"], **planner).prog


class Chosen(unittest.TestCase):
    def test_what_the_three_words_do(self):
        for value, item, want in ((True, "cup", True), (None, "cup", None), (False, "cup", False), ({}, "cup", {}), (dict(near=22), "cup", dict(near=22)), (1.8, "cup", 1.8), ("either", "mug", "either"),
                                  (dict(skip=["shelf"]), "shelf", False), (dict(skip=["shelf"]), "cup", True), (dict(tasks=["shelf"]), "cup", False), (dict(tasks=["shelf"]), "shelf", True),
                                  (dict(tasks=["shelf"], a=1), "shelf", dict(a=1)), (dict(a=1, more=dict(bin=dict(a=2, b=3))), "bin", dict(a=2, b=3)), (dict(a=1, more=dict(bin=dict(b=3))), "cup", dict(a=1)),
                                  (dict(more=dict(bin=dict(b=3))), "cup", True)):
            before = copy.deepcopy(value)
            self.assertEqual(control.chosen(value, item), want, (value, item))
            self.assertEqual(value, before)
        self.assertEqual(control.chosen(dict(skip=["bin"]), SimpleNamespace(c=dict(room=dict(item="bin")))), False)

    def test_no_part_has_a_setting_of_such_a_name(self):
        import importlib
        from pathlib import Path
        for path in sorted(Path(control.__file__).parent.glob("*.py")):
            s = getattr(importlib.import_module("control" if path.stem == "__init__" else f"control.{path.stem}"), "Settings", None)
            self.assertFalse({"tasks", "skip", "more"} & {*getattr(s, "__dataclass_fields__", ())}, path.stem)

    def test_every_request_is_called_by_its_article(self):
        for i in range(15):
            case = sets.request("dev150", i)
            self.assertEqual((case["task"], case["room"]["item"]), (FULL[i], FULL[i]))


class Shelf(unittest.TestCase):
    """A shelf keeps edge and gets no look, and the robot and the controller for it are those of candidate 7. Whole runs: python -m plant.same8 check shelves."""

    def test_the_planner_feels_for_edges_at_a_shelf_only(self):
        on = dict(roomy=True, ample=True)
        for index, there in ((39, True), (15, False)):
            before, now, without = (known(index, **on, **more) for more in (dict(edge=True), dict(edge=SHELF["edge"]), {}))
            self.assertEqual(before.c["room"]["item"], FULL[index % 15])
            self.assertEqual(run.sha([now.recipe(), now.notes]), run.sha([(before if there else without).recipe(), (before if there else without).notes]))
        self.assertIn("edge", known(39, **on, edge=SHELF["edge"]).notes)

    def test_neither_controller_nor_robot_know_of_sight_there(self):
        seven, eight = candidate7.OPTIONS, dict(candidate7.OPTIONS, sight=SHELF["sight"])
        for index, there in ((39, False), (0, True)):
            prog = known(index)
            ctl = [control.make(copy.deepcopy(prog), SPEC.spec, SPEC.kin, **{k: v for k, v in o.items() if k != "guard"}) for o in (seven, eight)]
            names = [[type(p).__name__ for p in c.parts] for c in ctl]
            self.assertEqual(("Sight" in names[1], names[0] == names[1]), (there, not there))
            a, b = (attempts.allowance(prog, {k: control.chosen(v, prog) for k, v in o.items()}) for o in (seven, eight))
            self.assertEqual((a == b, b.get("sight")), (not there, sight.Settings().limit if there else None))
        shelf = known(39)
        robots = [plant.robot(shelf, o, seed=3) for o in (seven, eight)]
        self.assertEqual((robots[0].allowed, robots[1].own, robots[0].metrics["initial_sha256"]), (robots[1].allowed, None, robots[1].metrics["initial_sha256"]))


class Bins(unittest.TestCase):
    """What round 8 tries for bins acts on bins and on nothing else, although fade alone would act on dishes too."""
    MORE = dict(gentle=dict(more=dict(bin=dict(stand=8, fade=.6, follow=.001, firm=.3, edge=.3, middle=.01))), centre=dict(share=.03, rest=.01))

    def test_the_settings(self):
        for index in sorted(FULL.index(t) for t in ("cup", "bowl", "plate", "spoon", "handoff", "bin")):
            prog = known(index)
            item, off, on = prog.c["room"]["item"], dict(candidate7.OPTIONS), dict(candidate7.OPTIONS, **self.MORE)
            a, b = ({type(p).__name__: p for p in control.make(copy.deepcopy(prog), SPEC.spec, SPEC.kin, **{k: v for k, v in o.items() if k != "guard"}).parts} for o in (off, on))
            self.assertEqual((a["Gentle"].s == b["Gentle"].s, a["Centre"].s == replace(b["Centre"].s, rest=a["Centre"].s.rest)), (item != "bin", True), item)
            self.assertEqual(b["Centre"].rests, item == "bin", item)            # control/centre.py asks for the article itself
            if item == "bin":
                self.assertEqual((b["Gentle"].s.stand, b["Gentle"].s.fade, b["Gentle"].s.firm), (8, .6, .3))
            else:
                self.assertEqual((b["Gentle"].s.stand, b["Gentle"].s.fade, b["Gentle"].s.level), (0., 0., 0.))


class Refused(unittest.TestCase):
    def test_lower_with_nearer(self):
        p = dict(set="dev150", index=0, controller="camera", study=True, planner=dict(lower=True, nearer=True))
        for f in (lambda: run.scored(p), lambda: controllers.picture({}, {}, 1, lower=True, nearer=True), lambda: controllers.camera(dict(task="cup"), None, None, None, None, lower=True, nearer=True)):
            with self.assertRaisesRegex(ValueError, "arm down"):
                f()
        run.scored(dict(p, planner=dict(nearer=dict(skip=["shelf"]))))

    def test_a_switch_of_seeing_or_force_that_holds_for_some_tasks_only(self):
        """The picture would go by the word and the planner would not: found by the separate reader of round 8, by reading."""
        p = dict(set="dev150", index=0, controller="camera", study=True)
        some = dict(skip=["shelf"])
        for planner in (dict(second=some), dict(lower=dict(tasks=["cup"])), dict(tops=some), dict(reread=some), dict(force=dict(box=20, skip=["cup"]))):
            with self.assertRaisesRegex(ValueError, f"for every task or for none: {next(iter(planner))}"):
                run.scored(dict(p, planner=planner))
        run.scored(dict(p, planner=dict(candidate7.PLANNER["camera"], edge=dict(tasks=["shelf"]), force=dict(box=20, near=22), nearer=some, pace=dict(tasks=["bin"], bin=dict(Land=1.2)))))
        import inspect
        self.assertEqual({*controllers.WHOLE} | {"nearer", "force"}, {k for k, x in inspect.signature(controllers.camera).parameters.items() if x.default is not x.empty})

    def test_a_share_of_lost_points_without_sight_or_out_of_range(self):
        p = dict(set="dev150", index=0, controller="camera", study=True, options=dict(sight=True))
        run.scored(dict(p, gloss=.7))
        for bad in (dict(p, gloss=1.), dict(p, gloss=-.1), dict(p, gloss=.7, options={})):
            with self.assertRaisesRegex(ValueError, "gloss"):
                run.scored(bad)

    def test_a_robot_with_sight_and_no_camera_for_it_or_the_other_way_round(self):
        prog = known(0)
        with self.assertRaisesRegex(ValueError, "further frame"):
            plant.robot(prog, dict(sight=True))
        with self.assertRaisesRegex(ValueError, "further frame"):
            plant.robot(prog, {}, own=dict(seed=1, shift=np.zeros(3)))
        with self.assertRaisesRegex(ValueError, "one look"):
            plant.robot(prog, dict(sight=True, look=True), own=dict(seed=1, shift=np.zeros(3)))


class Frame(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        case = sets.request("dev150", 0)
        cls.errors = conditions.Errors(conditions.CONDITIONS["firstbuild"], 11)
        world, cls.prog = cls.errors.world(case["room"]), known(0)
        cls.robot = plant.robot(cls.prog, dict(sight=True), seed=3, world=world, build=conditions.builder(cls.errors, case["room"], world), own=dict(seed=5, shift=cls.errors.shift))
        import mujoco as mj
        from fable.world import World
        where, goals = World(cls.prog.c).q, cls.prog.at(next(s.t0 for s in cls.prog.segments if s.name == "Enter"))[1]
        for k, q in zip("ab", goals):               # the hand stands before the article, in front of the camera
            cls.robot.v.qpos[where[k]] = q
        mj.mj_forward(cls.robot.m, cls.robot.v)

    def camera(self, **more):
        eye = frames.Own(5, self.errors.shift, **more)
        eye.begin(self.robot)
        return eye

    def on(self, eye, names):
        """Which pixels show one of these bodies, cast without any noise by the rays of the frame."""
        import mujoco as mj
        m, v = self.robot.m, self.robot.v
        rays, n = eye.vec + np.cross(eye.w, eye.vec), eye.cam.width * eye.cam.height
        far, geom = np.empty(n), np.empty(n, np.int32)
        mj.mj_multiRay(m, v, eye.origin + eye.shift, np.ascontiguousarray(rays / np.linalg.norm(rays, axis=1, keepdims=True)).ravel(), np.array([1, 1, 1, 1, 1, 0], np.uint8), 1, -1, geom, far, n, 3.2)
        return np.isin(geom, names), far

    def test_the_article_stands_where_the_first_frame_showed_it_under_both_cameras(self):
        """The point of the injected error: moved or turned, the camera sees the article in the place that the planner was told, and nearer things of a turned one somewhere else."""
        article = self.robot.v.xpos[self.robot.m.body("article").id] - self.errors.shift
        for turned in (False, True):
            eye = self.camera(turned=turned)
            seen = self.robot.v.xpos[self.robot.m.body("article").id] - (eye.origin + eye.shift)
            told = seen + np.cross(-eye.w, seen)
            self.assertLess(np.linalg.norm(eye.origin + told - article), 1e-3 if turned else 1e-12, turned)
            self.assertEqual(bool(eye.w.any()), turned)
        self.assertLess(np.linalg.norm(eye.w), .012)
        self.assertGreater(np.linalg.norm(eye.w), .001)

    def test_a_glossy_hand_loses_its_points_and_nothing_else_changes(self):
        a, b = (self.camera(lost=x).frame(self.robot).ravel() for x in (0., .7))
        eye = self.camera()
        self.assertGreater(len(eye.hands), 20)
        rest = b != a
        self.assertTrue((b[rest] == 0).all())
        import mujoco as mj
        hands = {mj.mj_id2name(self.robot.m, mj.mjtObj.mjOBJ_GEOM, i) for i in eye.hands}
        self.assertLessEqual({"apalm", "blpad", "brnose"}, hands)
        group = self.robot.m.geom_group.copy()
        self.robot.m.geom_group[eye.mount] = 5
        try:
            mine, _ = self.on(eye, eye.hands)
        finally:
            self.robot.m.geom_group[:] = group
        shown = mine & (a > 0)
        self.assertGreater(shown.sum(), 1000)
        self.assertAlmostEqual((b[shown] == 0).mean(), .7, delta=.05)
        self.assertFalse((rest & ~mine).any())

    def test_a_frame_comes_only_while_the_robot_stands_for_it_and_only_once(self):
        eye, r = self.camera(), api.Reading(t=0., age=0., fresh=True, q={}, load={}, jaw={}, jaw_load={}, wrist_N={})
        robot = mock.Mock(wraps=self.robot)
        with mock.patch.object(eye, "frame", return_value=np.ones((2, 2), np.uint16)) as taken, mock.patch.object(eye, "true", return_value={}):
            looks = [eye.after(robot, SimpleNamespace(phase=p), replace(r, t=i * .005)).look for i, p in enumerate(["Reach"] * 100 + ["+Sight"] * 200 + ["Reach"] * 10 + ["+Sight"] * 60)]
        self.assertEqual((taken.call_count, [i for i, x in enumerate(looks) if x is not None]), (2, [100 + round((frames.STILL + frames.DELAY) / .005) - 1]))
        x = looks[169]
        self.assertEqual((x.pose, x.sigma, x.valid, x.t), (None, None, True, (100 + 49) * .005))


class Turned(unittest.TestCase):
    def test_the_two_conditions(self):
        c = conditions.CONDITIONS
        for n in ("mid", "firstbuild"):
            new, old = c[f"{n}-turned"].record(), c[n].record()
            self.assertEqual({k: v for k, v in new.items() if k != "turned"}, dict(old, name=f"{n}-turned"))
            self.assertIs(new["turned"], True)
            self.assertNotIn(f"{n}-turned", conditions.MAIN)
            a, b = (conditions.Errors(c[x], 11) for x in (n, f"{n}-turned"))
            self.assertEqual((a.shift.tolist(), a.zero.tolist(), a.play), (b.shift.tolist(), b.zero.tolist(), b.play))
        for x in c.values():
            self.assertEqual("turned" in x.record(), x.name.endswith("-turned"))

    def test_without_a_further_frame_the_run_is_the_same_bit_for_bit(self):
        got = run.one(dict(set="dev150", index=0, controller="known", conditions=["firstbuild", "firstbuild-turned"], contacts="all", options=dict(feel=True)))["runs"]
        clock = {"plan_s", "sim_s"}, {"step_max_ms", "step_max_at", "steps_s", "make_s", "order"}
        a, b = ({**{k: v for k, v in r.items() if k not in clock[0] | {"metrics", "condition"}}, "metrics": {k: v for k, v in r["metrics"].items() if k not in clock[1]}} for r in got)
        self.assertEqual(a, b)
        self.assertEqual([r["condition"]["name"] for r in got], ["firstbuild", "firstbuild-turned"])
        self.assertGreater(len(a["hashes"]["final"]), 10)


class Time(unittest.TestCase):
    """A look is charged 2 s, and what it may work is capped, so that a slow core has done it by then."""

    def test_the_limit_fits_the_slowest_run(self):
        s = sight.Settings()
        slowest = (s.tries + 1) * (s.still + s.patience + s.think) + s.most / .08 + s.change / .08 + 2 * .005       # .08 m/s: control.core.Controller.glide
        self.assertEqual(s.think, 2.)
        self.assertLessEqual(slowest, s.limit)
        self.assertLessEqual(s.limit, attempts.LIMIT["sight"])
        self.assertLess(frames.STILL + frames.DELAY, s.still + 1e-9)            # the frame is there when the hand has stood still, so no patience is spent

    def test_no_look_works_more_than_the_cap(self):
        from tests.test_study17 import Hand
        with bodies.using("outboard155"):
            w, rng, seen = Hand().model(), np.random.default_rng(1), []
            cloud = np.concatenate([Hand().cloud(w, rng) for _ in range(20)]) + rng.normal(0., .001, (24000, 3))
            import scipy.optimize as so
            fit = so.least_squares
            with mock.patch.object(so, "least_squares", lambda f, x0, **k: seen.append((len(f(x0)) - 3, k["max_nfev"])) or fit(f, x0, **k)):
                f = sight.find(cloud, w, "a")
                sight.find(cloud[: sight.MOST + 1], w, "a")
            self.assertGreater(f["points"], 10 * sight.MOST)
            self.assertTrue(all(sight.MOST / 2 <= n <= sight.MOST and tries == sight.TRIES for n, tries in seen), seen)

    def test_the_sieve_leaves_out_nothing_near_the_hand(self):
        from tests.test_study17 import Hand
        with bodies.using("outboard155"):
            w = Hand().model()
            hand = sight.shapes(w.m, w.v, ["a" + n for n in sight.HAND])
        x = np.mean([z[1] for z in hand], axis=0) + np.random.default_rng(2).uniform(-.5, .5, (40000, 3))
        kept = sight.around(x, hand, sight.NEAR)
        near = lambda p: p[sight.least(p, hand) < sight.NEAR]
        np.testing.assert_array_equal(near(kept), near(x))
        self.assertLess(len(kept), .5 * len(x))


class Bulk(unittest.TestCase):
    def test_a_hand_that_is_drawn_too_large_is_found_beside_its_place(self):
        from tests.test_study17 import Hand
        with bodies.using("outboard155"):
            w = Hand().model()
            rng = np.random.default_rng(1)
            cloud = Hand().cloud(w, rng) + rng.normal(0., .001, (1200, 3))
            shapes = sight.shapes(w.m, w.v, ["apalm"])
            self.assertTrue(np.allclose(sight.grown(shapes, .002)[0][3], shapes[0][3] + .002))
            self.assertEqual(run.sha([x for z in sight.grown(shapes, 0.) for x in z]), run.sha([x for z in shapes for x in z]))
            fair, off = (sight.find(cloud, w, "a", bulk) for bulk in (0., .002))
        self.assertGreater(off["rest"], fair["rest"])
        self.assertEqual(sight.Settings().bulk, 0.)


def setUpModule():
    global SPEC
    case = sets.request("dev150", 0)
    robot = attempts.Robot(dict(known(0).c, mode="E"), known(0))
    SPEC = SimpleNamespace(spec=robot.spec, kin=robot.kin)


if __name__ == "__main__":
    unittest.main()
