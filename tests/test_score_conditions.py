"""The four conditions are the owner's, and an offset moves the whole scene. Compiles models, integrates nothing."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from fable import hardware
from fable.world import settings, stub_plan
from rig import g7 as sim, play, record
from score import conditions, controllers, error_injection as owner, run, sets, verdict

# Geoms that stretch or stand on the floor, and the axes on which they move less than the scene.
STRETCH = {"edge-1": "x", "edge1": "x", "case": "z", "panel-1": "z", "panel1": "z", "sill": "z"}


def places(room, errors=None, world=None):
    case = controllers.brief(dict(task=room["item"], options={}), {})
    if errors is None:
        _, m, v, _, _ = hardware.build(settings(case, room), stub_plan())
    else:
        _, m, v, _, _ = conditions.builder(errors, room, world)(settings(case, world), stub_plan())
    base = m.body("base").id
    return {m.geom(i).name: v.geom_xpos[i].copy() for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]] != base}


def moved(task, cell, article_only=False):
    room = next(c["room"] for c in sets.read(sets.DEV)["cases"] if (c["task"], c["cell"]) == (task, cell))
    e = conditions.Errors(conditions.CONDITIONS["firstbuild"], 7)
    world = e.world(room)
    before = places(room)
    after = places(world) if article_only else places(room, e, world)
    return e, {n: after[n] - before[n] for n in before}


class Numbers(unittest.TestCase):
    def test_owner_table(self):
        c = conditions.CONDITIONS
        got = {n: (c[n].pos_mm, c[n].low_mm, c[n].zero_mrad, c[n].play_mrad, c[n].mu_scale) for n in conditions.MAIN}
        self.assertEqual(got, dict(none=(0, 0, 0, 0, 1.), tuned=(3, 2, 2, 0, .85), mid=(5, 3, 5, 15, .7), firstbuild=(10, 6, 5, 15, .7)))
        self.assertEqual((c["mid_seen"].pos_mm, c["mid_seen"].low_mm, c["mid_seen"].play_mrad), (0, 0, 15))

    def test_the_high_ones_differ_in_the_height_alone(self):
        c = conditions.CONDITIONS
        self.assertEqual(conditions.MAIN, ("none", "tuned", "mid", "firstbuild"))                        # what every list and headline uses
        for name in ("mid", "firstbuild"):
            low, high = (dict(c[n].record(), name="") for n in (name, name + "-high"))
            self.assertEqual((low.pop("low_mm"), high.pop("low_mm")), (c[name].low_mm, -c[name].low_mm))
            self.assertEqual(low, high)

    def test_the_rougher_and_the_simpler_ones(self):
        """What each injects, against firstbuild. None of them is in a headline, and the directions stay those of firstbuild."""
        c, first = conditions.CONDITIONS, conditions.CONDITIONS["firstbuild"].record()
        differs = lambda n: {k: v for k, v in c[n].record().items() if v != first[k] and k != "name"}
        self.assertEqual({n: differs(n) for n in ("rough", "rough-high", "slippery")}, dict([("rough", dict(pos_mm=15., low_mm=9.)), ("rough-high", dict(pos_mm=15., low_mm=-9.)), ("slippery", dict(mu_scale=.5))]))
        alone = dict(name=0, pos_mm=0., low_mm=0., zero_mrad=0., play_mrad=0., mu_scale=1.)
        for n, only in (("side", dict(pos_mm=10.)), ("low", dict(low_mm=6.)), ("high", dict(low_mm=-6.))):
            self.assertEqual(dict(c[n].record(), name=0), dict(alone, **only))
            self.assertEqual(c[n].name, n)
            self.assertNotIn(n, conditions.MAIN)
        a, b = (conditions.Errors(c[n], 12) for n in ("firstbuild", "rough"))
        np.testing.assert_allclose(1.5 * a.shift, b.shift)
        np.testing.assert_array_equal(a.zero, b.zero)

    def test_friction_is_that_of_the_article_alone(self):
        """slippery: the fingers find half of what the controller believes, the table finds what it always had."""
        r = sets.request(sets.DEV, 1)
        plan = controllers.known(controllers.brief(r, {}), r["room"])
        seed = lambda stream: conditions.hidden("salt", r, stream)
        bots = [run.Built(plan, r["room"], conditions.Errors(conditions.CONDITIONS[n], seed("errors")), seed, {}).robot for n in ("none", "firstbuild", "slippery")]
        mu = [{b.m.geom(g).name: b.m.geom_friction[g, 0] for g in range(b.m.ngeom)} for b in bots]
        article = {b.m.geom(g).name for b in bots for g in b.task.object}
        for k, x in mu[0].items():
            self.assertAlmostEqual(mu[2][k], .5 * x if k in article else x, places=6, msg=k)
            self.assertAlmostEqual(mu[1][k], .7 * x if k in article else x, places=6, msg=k)
        b = bots[2]
        first = next(iter(b.task.object))
        self.assertTrue(all(b.m.geom_priority[g] < b.m.geom_priority[first] for g in b.mon.pad))            # so the article's number holds at the fingers
        self.assertTrue(all(b.m.geom_priority[g] > b.m.geom_priority[first] for g in b.task.support))       # and the table's under the article
        self.assertEqual(plan.prog.c["room"]["mu"], r["room"]["mu"])

    def test_same_streams_as_the_owner(self):
        room, p = sets.request(sets.DEV, 0)["room"], owner.CONDITIONS["firstbuild"]
        e = conditions.Errors(conditions.CONDITIONS["firstbuild"], 12420045)
        self.assertEqual(e.world(room), owner.world_of(room, p, 12420045)[0])
        u = np.random.default_rng([12420045, 4242]).uniform(-1., 1., 12)
        np.testing.assert_array_equal(e.zero, u * p["zero"] * 1e-3)
        self.assertAlmostEqual(np.hypot(*e.shift[:2]), .010)

    def test_hidden_seeds(self):
        a = dict(set="dev150", index=3, seed=1)
        s = conditions.hidden("salt", a, "errors")
        self.assertEqual(s, conditions.hidden("salt", dict(a, seed=2), "errors"))
        self.assertEqual(len({s, conditions.hidden("other", a, "errors"), conditions.hidden("salt", a, "robot"),
                              conditions.hidden("salt", dict(a, index=4), "errors")}), 4)


class WholeScene(unittest.TestCase):
    def test_high_is_high_in_the_plant(self):
        """The robot of a run, as score.run builds it: the table stands 6 mm lower instead of higher, all other draws are the same."""
        for i, name, mm in ((1, "firstbuild", 6.), (3, "mid", 3.)):
            r = sets.request(sets.DEV, i)
            plan = controllers.known(controllers.brief(r, {}), r["room"])
            seed = lambda stream: conditions.hidden("salt", r, stream)
            made = [run.Built(plan, r["room"], conditions.Errors(conditions.CONDITIONS[n], seed("errors")), seed, {}).robot for n in ("none", name, name + "-high")]
            plain, low, high = ({x: bot.v.geom(x).xpos.copy() for x in ("surface", "back_wall")} | {"article": bot.task.item.xpos.copy()} for bot in made)
            for x in plain:
                a, b = low[x] - plain[x], high[x] - plain[x]
                np.testing.assert_allclose(a[:2], b[:2], atol=1e-9, err_msg=x)                          # the same way sideways
                self.assertGreater(np.abs(a[:2]).max(), 1e-3)
                np.testing.assert_allclose((a[2], b[2]), (mm * 1e-3, -mm * 1e-3), atol=1e-6, err_msg=x)   # the scene comes up when the hands are too low
            _, low, high = made
            np.testing.assert_array_equal(low.servo.sensor.zero, high.servo.sensor.zero)
            np.testing.assert_array_equal(low.v.qpos[low.servo.q], high.v.qpos[high.servo.q])
            np.testing.assert_array_equal(low.servo.play, high.servo.play)
            np.testing.assert_array_equal(low.m.geom_friction, high.m.geom_friction)
            self.assertEqual(low.noise.bit_generator.state, high.noise.bit_generator.state)

    def test_which_geoms_move(self):
        for task, cell in (("plate", "both"), ("sink", "both"), ("rack", "room"), ("shelf", "room"), ("cupboard", "room"), ("mug", "same")):
            e, d = moved(task, cell)
            self.assertLess(np.abs(d.pop("floor")).max(), 1e-12)
            for name, step in d.items():
                for k, axis in enumerate("xyz"):
                    if axis in STRETCH.get(name, ""):
                        self.assertLess(abs(step[k]), abs(e.shift[k]) + 1e-9, (task, name, axis))
                    else:
                        self.assertAlmostEqual(step[k], e.shift[k], places=6, msg=f"{task} {name} {axis}")

    def test_what_the_description_alone_leaves(self):
        """The old error test moved these in x only. Kept behind the legacy switch."""
        e, d = moved("plate", "both", article_only=True)
        still = {n for n, s in d.items() if abs(s[1]) < 1e-9}
        self.assertGreaterEqual(still, {"surface", "back_wall", "partition-1", "partition1", "side_return", "opposite_return", "upper_unit"})
        self.assertAlmostEqual(d["neighbor0"][1], e.shift[1], places=6)

    def test_a_planning_copy_shows_the_believed_room(self):
        """While the runner builds its robot, a model that a controller builds is not shifted: no module is patched."""
        room = sets.request(sets.DEV, 1)["room"]
        case = controllers.brief(dict(task=room["item"], options={}), {})
        plain, build, copies = places(room), hardware.build, []

        def robot(prog, options, **kw):             # as plant.robot, which package 3 writes
            copies.append(places(room))
            bot = sim.G7Robot(prog.c, prog, **kw)
            copies.append(places(room))
            true.append(bot.v.geom("surface").xpos.copy())
            return bot
        true = []
        with patch.object(run, "plant", SimpleNamespace(robot=robot)), patch.object(play, "run", lambda *_: "done"), \
                patch.object(sim.G7Robot, "score", lambda self: dict(events=[], event_s={}, metrics={}, end_s=0.)), \
                patch.object(verdict, "judge", lambda r: r), patch.object(record, "check", lambda r: r):
            run.one(dict(set=sets.DEV, index=1, controller="known", conditions=["firstbuild"]))
        self.assertEqual(len(copies), 4)                # around the decoy and around the run
        for surface in true:
            self.assertGreater(np.abs(surface - plain["surface"]).max(), .005)     # the robot itself stands in the shifted scene
        for copy in copies:
            for name, x in plain.items():
                np.testing.assert_array_equal(copy[name], x, name)
        self.assertIs(hardware.build, build)
        self.assertIs(conditions.builder(conditions.Errors(conditions.CONDITIONS["none"], 7), room, room), build)


if __name__ == "__main__":
    unittest.main()
