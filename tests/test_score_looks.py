"""The check of the frames of the robot's own fixed camera: score/looks.py, planned and Fixed, against the leaks of score/planted.py. The robot stands still here and nothing is simulated but pictures; whole runs with every
leak are the list of python -m score.planted."""
import contextlib
import copy
from dataclasses import replace
import io
import json
import pickle
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

import bodies
import plant
from plant import frames
from rig import api
from robot import depth, home_view
from score import conditions, controllers, leaks, looks, planted, regress, run, sets, table, verdict

STOP = ["Reach"] * 3 + ["+Sight"] * 75 + ["Reach"] * 3


class Player:
    """What the closed process is for the robot: it keeps the bytes of every reading."""
    longest, spent, making, how, why, log = (0., None), 0., 0., None, "", {}

    def __init__(self, phases):
        self.readings, self.phases = [], iter(phases)

    def step(self, reading):
        self.readings.append(pickle.dumps(reading, 5))
        phase = next(self.phases, None)
        return None if phase is None else SimpleNamespace(phase=phase)

    def finish(self):
        return "ended"


class Run(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        case = sets.request("dev150", 0)
        cls.room, cls.errors = case["room"], conditions.Errors(conditions.CONDITIONS["firstbuild"], 11)
        cls.prog = controllers.known(controllers.brief(case, {}), cls.room).prog
        cls.robot = cls.bot(cls.errors)
        from fable.world import World
        where, goals = World(cls.prog.c).q, cls.prog.at(next(s.t0 for s in cls.prog.segments if s.name == "Enter"))[1]
        for k, q in zip("ab", goals):               # the hand stands before the article, in front of the camera
            cls.robot.v.qpos[where[k]] = q
        mj.mj_forward(cls.robot.m, cls.robot.v)
        cls.robot.sent = SimpleNamespace(q={k: np.add(q, .002) for k, q in zip("ab", goals)}, base=(0., 0.))
        cls.first = cls.robot.connect()

    @classmethod
    def bot(cls, errors):
        world = errors.world(cls.room)
        return plant.robot(cls.prog, dict(sight=True), seed=3, world=world, build=conditions.builder(errors, cls.room, world), own=dict(seed=5, shift=errors.shift))

    def drive(self, name=None, phases=STOP, condition="firstbuild", gloss=0., between=None, seed=5):
        """The program stands still with these phases, one a tick. -> the check, after the run"""
        errors = conditions.Errors(conditions.CONDITIONS[condition], 11)
        kw = dict(seed=5, shift=errors.shift, turned=errors.condition.turned, lost=gloss)
        own = frames.Own(**kw) if name is None else planted.Own(**kw)
        if name:
            own.plan = planted.LEAKS[name]
        was = self.robot.v.qpos.copy()
        own.begin(self.robot)
        self.robot.own = own
        f = looks.Fixed(Player(phases), self.robot, seed, errors, gloss, 2., dict(planned=1))
        try:
            reading, n = copy.deepcopy(self.first), 0
            while (command := f.step(reading)) is not None:
                n += 1
                reading = self.robot.own.after(self.robot, command, replace(copy.deepcopy(self.first), t=round(.005 * n, 7)))
                if between:
                    reading = between(n, reading)
        finally:
            self.robot.v.qpos[:] = was
            mj.mj_forward(self.robot.m, self.robot.v)
        self.assertEqual(f.finish(), "ended")
        return f

    def test_the_stated_frames_pass(self):
        for condition, gloss in (("none", 0.), ("firstbuild", 0.), ("firstbuild-high", 0.), ("firstbuild-turned", 0.), ("mid-turned", .7), ("firstbuild", .7)):
            with self.subTest(condition, gloss=gloss):
                f = self.drive(condition=condition, gloss=gloss, phases=STOP * 2)
                z = f.report()
                self.assertEqual(z["frames"], dict(planned=1, exposed=[round(.005 * n, 3) for n in (53, 134)], given=2, charged_s=2.))
                self.assertEqual(len(z["looks_s"]), 2)
                self.assertGreater(z["check_s"], 0.)
                seen = [k for k, x in enumerate(f.player.readings) if pickle.loads(x).look is not None]
                self.assertEqual(seen, [73, 154])

    def test_rays_that_look_at_every_shape(self):
        """mj_multiRay leaves out things that stand in the way. With its boxes opened it sees what single rays see."""
        own = frames.Own(5, self.errors.shift, )
        own.begin(self.robot)
        own.noise, own.drop, m, v = 0., 0., self.robot.m, self.robot.v
        kept = m.geom_aabb.copy(), m.bvh_aabb.copy()
        a, b = frames.Own.frame(own, self.robot), planted._within(frames.Own.frame)(own, self.robot)
        self.assertTrue((kept[0] == m.geom_aabb).all() and (kept[1] == m.bvh_aabb).all())
        self.assertGreater(((a > 0) & (b > 0) & (a > b.astype(int) + 20)).sum(), 1000)         # farther off than what is really there
        self.assertLess(((b > 0) & (b > a.astype(int) + 1) & (a > 0)).sum(), 20)
        way, group, one = own.vec, m.geom_group.copy(), np.empty(1, np.int32)
        m.geom_group[own.mount] = 5
        try:
            for i in np.random.default_rng(1).choice(np.flatnonzero(a.ravel() != b.ravel()), 300, replace=False):
                z = 1e3 * own.cos[i] * mj.mj_ray(m, v, own.origin + own.shift, way[i], np.array([1, 1, 1, 1, 1, 0], np.uint8), 1, -1, one)
                self.assertEqual(b.ravel()[i], round(z) if 280 < z < 3000 else 0)
        finally:
            m.geom_group[:] = group

    def test_a_stop_that_ends_before_its_frame_comes(self):
        for n, exposed in ((49, 0), (50, 1), (69, 1)):
            z = self.drive(phases=["+Sight"] * n + ["Reach"] * 90).report()["frames"]
            self.assertEqual((len(z["exposed"]), z["given"]), (exposed, 0), n)

    def test_every_planted_leak_is_found(self):
        apart = {"marker", "part", "note",          # not in a frame: below, and in leaks.same
                 "through", "through_plate"}        # nothing stands before the article here. In the runs of the list something does
        for name in planted.LEAKS.keys() - apart:
            x = planted.LEAKS[name]
            with self.subTest(name), self.assertRaisesRegex(leaks.Leak, "own camera would tell the controller"):
                self.drive(name, condition=x.condition, gloss=x.gloss, phases=["Reach"] * 102 + STOP)

    def test_a_check_with_another_draw_refuses_the_stated_frame(self):
        with self.assertRaisesRegex(leaks.Leak, "pixels differ"):
            self.drive(seed=6)

    def test_what_is_changed_behind_the_robot(self):
        """The robot is honest, and something else between it and the controller is not."""
        for n, change in ((5, lambda r: replace(r, base=(1., 0.))), (73, lambda r: replace(r, look=None)), (20, lambda r: replace(r, look=api.Look(t=0., valid=True))), (40, lambda r: replace(r, fresh=1))):
            with self.assertRaises(leaks.Leak):
                self.drive(between=lambda k, r: change(r) if k == n else r)
        with self.assertRaisesRegex(leaks.Leak, "before the first command"), patch.object(type(self), "first", replace(self.first, look=api.Look(t=0., valid=True))):
            self.drive()

    def test_a_place_that_is_not_that_of_the_joints(self):
        v = self.robot.v
        try:
            v.geom_xpos[self.robot.m.geom("apalm").id, 0] += .001
            with self.assertRaisesRegex(leaks.Leak, "joints put them"):
                self.drive()
        finally:
            mj.mj_forward(self.robot.m, v)

    def test_the_scene_of_another_world(self):
        """Furniture is moved by the offset and nothing else differs, whatever the errors are."""
        decoy = conditions.Errors(conditions.DECOY, 17)
        other = self.bot(decoy)
        for name in ("none", "firstbuild", "firstbuild-high", "rough"):
            errors = conditions.Errors(conditions.CONDITIONS[name], 11)
            bot = self.bot(errors)
            looks.scene(bot.m, bot.v, (other.m, other.v), errors, decoy)
        bot = self.bot(self.errors)
        for name, said in (("marker", "back_wall"), ("part", "box")):
            z = SimpleNamespace(m=copy.copy(bot.m), v=copy.copy(bot.v))
            planted.LEAKS[name].begin(SimpleNamespace(given=self.errors.shift), z)
            with self.assertRaisesRegex(leaks.Leak, said):
                looks.scene(z.m, z.v, (other.m, other.v), self.errors, decoy)
        z = copy.copy(bot.m)
        z.geom_rgba[z.geom("surface").id, 0] += .01
        with self.assertRaisesRegex(leaks.Leak, "surface"):
            looks.scene(z, bot.v, (other.m, other.v), self.errors, decoy)


class Before(unittest.TestCase):
    """The frames before the plan."""
    @classmethod
    def setUpClass(cls):
        cls.request = sets.request(*planted.FROM)

    def check(self, name, seed=7, **on):
        with bodies.using("outboard155"), planted.planted(name, []):
            case = dict(controllers.brief(self.request, bodies.settings("outboard155", "broad")), camera_mount=controllers.MOUNT)
            got = controllers.picture(case, self.request["room"], seed, **on)
            n = looks.planned(case, self.request["room"], 7, got, **on)
            if "nearer" in on:
                from control import nearer
                leaks.camera(got[-2], nearer.moved(got[0], nearer.way(case["task"], *got[:2])), got[-1])
        return n

    def test_the_stated_frames_pass(self):
        self.assertEqual(self.check("none"), 1)
        self.assertEqual(self.check("none", second=True), 2)
        self.assertEqual(self.check("none", lower=True), 1)
        self.assertEqual(self.check("rides", nearer=True), 2)
        self.assertEqual(self.check("none", nearer=True), 2)            # plant/frames.py as it is
        with self.assertRaisesRegex(leaks.Leak, "picture 1 of 1"):
            self.check("none", seed=8)

    def test_every_planted_leak_is_found(self):
        for name in planted.PLANNED:
            with self.subTest(name), self.assertRaises(leaks.Leak):
                self.check(name, nearer=True)

    def test_the_arms_tell_the_slip_if_they_do_not_ride(self):
        """Why the first form of farther() in plant/frames.py is refused. A resting arm, compared between the two frames, shows how far the base has slipped sideways; with the arms on the base it shows nothing."""
        from fable import hardware
        from fable.world import settings, stub_plan
        with bodies.using("outboard155"):
            case = dict(controllers.brief(self.request, bodies.settings("outboard155", "broad")), camera_mount=controllers.MOUNT)
            moved = {}
            for ride in (False, True):
                gap = []
                for seed in range(4):
                    _, m, v, _, _ = hardware.build(settings(case, self.request["room"]), stub_plan())
                    arm = m.geom("apalm").id
                    seen = v.geom_xpos[arm].copy()
                    sensor = {}

                    class Eye(depth.Synthetic):
                        def read(self, m, v):
                            sensor.update(at=self.origin.copy())
                            return super().read(m, v)
                    start = depth.Synthetic(home_view.calibration("right"), seed).origin
                    with patch.object(depth, "Synthetic", Eye):
                        planted.farther(m, v, home_view.calibration("right"), seed, .2, ride=ride)
                    gap.append(np.linalg.norm(v.geom_xpos[arm] - sensor["at"]) - np.linalg.norm(seen - start))
                moved[ride] = np.abs(gap).max()
        self.assertGreater(moved[False], 3e-4)
        self.assertLess(moved[True], 1e-9)


class Scored(unittest.TestCase):
    def test_a_run_that_fails_is_refused(self):
        """Through score.run:one: the job ends with a Leak, so score.table counts it as a failure in every condition."""
        with planted.planted("n_one_pixel", []), self.assertRaisesRegex(leaks.Leak, "picture 2 of 2"):
            run.one(planted.job("n_one_pixel"))
        job = dict(set="dev150", index=0, controller="known", conditions=["firstbuild"], study=True, options=dict(sight=True))
        with planted.planted("digits", []), self.assertRaisesRegex(leaks.Leak, "time that is not that of the exposure"):
            run.one(job)

    def test_frames_that_nobody_compared_are_no_score(self):
        r = dict(request={}, options={}, metrics=dict(sight=[]))
        self.assertTrue(verdict.study(r))
        self.assertFalse(verdict.study(dict(r, metrics=dict(sight=[], frames=dict(planned=1)))))
        self.assertFalse(verdict.study(dict(r, metrics={})))
        self.assertFalse(verdict.study(dict(set="dev150", index=0, options=dict(feel=True))))

    def test_what_a_look_took_stands_beside_what_was_charged(self):
        r = lambda took: dict(executed=True, controller="camera", options={}, body="outboard155", hand="broad", condition=dict(name="mid"), request=dict(task="cup", index=0),
                              metrics=dict(steps_s=6., end_s=30., step_max_ms=90., make_s=.5, **({"looks_s": took, "frames": dict(charged_s=2.)} if took else {})))
        self.assertIn("; 3 further looks of the fixed camera, 0.31 s at most (camera, mid, cup 0), for each of which the robot stands still 2.0 s", table.clocked(table.computing([r([.1, .31]), r([.2]), r(None)])))
        self.assertNotIn("further look", table.clocked(table.computing([r(None)])))
        for name in ("looks_s.0", "looks_s.5", "check_s", "plan_check_s"):
            self.assertIn(f"metrics.{name}", regress.CLOCK)

    def test_every_leak_is_in_the_list_of_jobs(self):
        jobs = planted.jobs()
        named = [n for p in jobs for n in p["leaks"]]
        self.assertEqual(sorted(n for n in named if n not in ("none", "rides")), sorted([*planted.LEAKS, *planted.PLANNED]))
        for p in jobs:
            q = [planted.job(n, **p.get("job", {})) for n in p["leaks"]]
            self.assertTrue(all((x["set"], x["index"], x["conditions"], x.get("gloss")) == (q[0]["set"], q[0]["index"], q[0]["conditions"], q[0].get("gloss")) for x in q))
            for x in q:
                run.scored(x)
        with contextlib.redirect_stdout(io.StringIO()) as out, patch("sys.argv", ["planted"]):
            planted.main()
        self.assertEqual([json.loads(x) for x in out.getvalue().splitlines()], json.loads(json.dumps(jobs)))


if __name__ == "__main__":
    unittest.main()
