"""The wrist that weighs something and the force sensor that errs: robot.package.UNITS, rig.g7.CELLS. Off they change nothing, on they do what they say, and nobody is told."""
import copy
from dataclasses import replace
import unittest

import mujoco as mj
import numpy as np

from rig import g7 as sim, kernel
from robot import instruments, package
from tests.test_rig import planned, through_rig


def still(prog, unit=None, cell=None, **kw):
    """A robot at the start of its program, before the first step."""
    prog = copy.deepcopy(prog)
    if unit:
        prog.c = dict(prog.c, wrist_unit=unit)
    return sim.G7Robot(prog.c, prog, **({"sensors": cell} if cell else {}), **kw)


class Unit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, cls.prog = planned("mug", "item")

    def test_off_changes_nothing(self):
        plain = still(self.prog)
        enc = plain.servo.sensor.position()[0]
        balance = instruments.gravity(plain.b.d, enc)
        with package.carried():
            same = still(self.prog)
            np.testing.assert_array_equal(instruments.gravity(same.b.d, enc), balance)
        self.assertEqual(plain.assets, same.assets)
        self.assertEqual(plain.spec.notes, same.spec.notes)
        self.assertNotIn("cell", plain.spec.notes["sensors"])
        self.assertIsNone(plain.b.d.unit)
        self.assertFalse(hasattr(instruments.gravity, "unit"))

    def test_mass_is_where_it_is_said_to_be(self):
        with package.carried():
            plain, heavy, light = still(self.prog), still(self.prog, "drawn"), still(self.prog, "light")
        for robot, unit in ((heavy, package.UNITS["drawn"]), (light, package.UNITS["light"])):
            m, more = robot.m, robot.m.body_subtreemass[0] - plain.m.body_subtreemass[0]
            self.assertAlmostEqual(more, 2. * unit.kg, delta=.02 * 2. * unit.kg)
            for tag in "ab":
                a, b = (x.m.body(tag + "pitching") for x in (plain, robot))
                want = a.mass[0] + unit.pitching[0]
                self.assertAlmostEqual(b.mass[0], want, delta=.02 * unit.pitching[0] + 1e-9)
                self.assertAlmostEqual(b.ipos[0], (a.mass[0] * a.ipos[0] + unit.pitching[0] * unit.pitching[1]) / want, delta=2e-4)
                a, b = (x.m.body(tag + "wrist") for x in (plain, robot))
                self.assertAlmostEqual(b.mass[0] - a.mass[0], unit.palm[0], delta=.02 * unit.palm[0] + 1e-9)
                a, b = (x.m.body(tag + "turret") for x in (plain, robot))
                self.assertAlmostEqual(b.mass[0] - a.mass[0], unit.yoke[0], delta=.02 * unit.yoke[0] + 1e-9)
                a, b = (x.m.body(tag + "wrist") for x in (plain, robot))
                self.assertLess(b.ipos[0], a.ipos[0])

    def test_drawn_is_the_wrist_of_the_manifest(self):
        """Mass, middle and size of the unit against the solids of hardware/hand, and the sensor against its calculation: whoever changes the drawing changes these too."""
        from hardware.hand import cell, mjcf, params as P
        w, unit = mjcf.manifest()["wrist"], package.UNITS["drawn"]
        kg, (x, _, z) = 1e-3 * w["pitching"]["g"], 1e-3 * np.array(w["pitching"]["mm"])
        self.assertAlmostEqual(unit.pitching[0] + .092, kg, places=4)
        self.assertAlmostEqual((unit.pitching[0] * unit.pitching[1] + .046 * .020) / kg, x, places=4)
        self.assertAlmostEqual(unit.pitching[0] * unit.pitching[2] / kg, z, places=4)
        own = 2. * P.PALM_G["pinion"] + 1e-3 * np.pi * 36. * P.WEB * 7.85        # g that the printed palm counts itself
        self.assertAlmostEqual(unit.palm[0], 1e-3 * (w["grams"]["palm"] - own), places=3)
        tube = (30.**2 - 26.**2) * 365. * 2.70e-6                                 # kg of the forearm itself, which the drawing leaves out
        self.assertAlmostEqual(unit.yoke[0], 1e-3 * w["grams"]["yoke"] - .203 + 1e-3 * w["grams"]["forearm"] + tube - .700, places=3)
        x0, x1, y0, y1, z0, z1 = 1e-3 * np.array(w["box_mm"])
        self.assertLess(abs(unit.tail[0][0] - x0) + abs(unit.tail[0][2] - z0) + abs(unit.case[1][2] - z1), 1e-4)
        # what stands out besides: read from the solids' own numbers, wristparams.py, to a tenth of a millimetre
        from hardware.hand import wristparams as W
        more = {name[:-1]: 1e3 * np.array([lo, hi]) for _, name, lo, hi in unit.more if name.endswith("l")}
        self.assertEqual({name[:-1] for _, name, _, _ in unit.more}, {"arm", "shoulder", "end", "block", "rear", "mid", "near", "cable"})
        for name, want in (("arm", (W.ARM[0], W.ARM[1])), ("end", (W.ARM[1], w["ends_mm"])), ("block", (0., W.BLOCK["wide"]))):
            np.testing.assert_allclose(more[name][:, 1], want, atol=.11, err_msg=name)
        self.assertAlmostEqual(more["arm"][0, 2], -18., places=6)
        self.assertAlmostEqual(more["shoulder"][1, 2], W.CROSS[1][1] + 3., delta=.1)
        np.testing.assert_allclose(more["block"][:, [0, 2]].T.ravel(), [W.BLOCK["x"], W.BLOCK["wide"], *W.BLOCK["z"]], atol=.11)
        back, side = W.PULLEY["x"], W.PULLEY["y"] + W.PULLEY["servo"] * 5. / 2. / np.pi + 1.2                     # the belt, half as wide as this where the servo pulleys stand
        front = W.PULLEY["yaw"] * 5. / 2. / np.pi + 1.2
        for name in ("rear", "mid", "near"):
            x = more[name][0, 0]
            self.assertTrue(0. < more[name][1, 1] - (front + (side - front) * x / back) < 2., (name, x))
            self.assertGreaterEqual(more[name][1, 2], W.PULLEY["belt"][1])
        real, told = sim.CELLS["honest"].cell, dict(zip(("bend", "side"), cell.crooked()))
        self.assertAlmostEqual(real.hangs, cell.hangs() - 1e-3 * w["grams"]["palm"], places=3)
        for name, value in told.items():
            self.assertTrue(1.3 * value < getattr(real, name) < 2. * value, (name, value))
        self.assertGreater(real.drift, 6. / 60. * .05 * .99)
        self.assertGreater(sim.CELLS["honest"].force_noise, max(cell.noise().values()))

    def test_the_case_can_hit_and_the_weight_cannot(self):
        with package.carried():
            m = still(self.prog, "drawn").m
        for tag in "ab":
            self.assertEqual(m.geom(tag + "unit").contype[0] | m.geom(tag + "unit").conaffinity[0], 0)
            self.assertEqual(m.geom(tag + "extra").contype[0] | m.geom(tag + "extra").conaffinity[0], 0)
            self.assertGreater(m.geom(tag + "case").contype[0], 0)
            self.assertGreater(m.geom(tag + "tail").contype[0], 0)
            for body, name, lo, hi in package.UNITS["drawn"].more:
                g = m.geom(tag + name)
                self.assertGreater(g.contype[0], 0)
                self.assertEqual(m.body(g.bodyid[0]).name, tag + body)
                np.testing.assert_allclose(2. * g.size, np.subtract(hi, lo), atol=1e-6)
                at = m.body(tag + "turret").pos[0] if body == "fore" else 0.                                       # the forearm counts from the elbow
                np.testing.assert_allclose(g.pos - [at, 0., 0.], .5 * np.add(lo, hi), atol=1e-6)

    def test_the_drives_know_the_design_mass(self):
        """The balance of the drives misses the true weight by no more than it does without the unit and 2 % of what was added."""
        miss = {}
        with package.carried():
            for name in (None, "drawn"):
                r = still(self.prog, name)
                enc = r.v.qpos[r.servo.q]
                true = r.v.qfrc_bias[r.servo.dof].copy()
                true[::6] -= r.b.d.counter_kg * 9.81
                miss[name] = np.abs(instruments.gravity(r.b.d, enc) - true)
        unit = package.UNITS["drawn"]
        self.assertTrue((miss["drawn"][::6] <= miss[None][::6] + .025 * 9.81 * unit.kg).all(), miss)
        self.assertTrue((miss["drawn"][4::6] <= miss[None][4::6] + .003).all(), miss)

    def test_the_planners_model_has_the_case_only_when_told(self):
        from fable import world
        more = {name for _, name, _, _ in package.UNITS["drawn"].more}
        names = lambda **c: {n for n in world.World(dict({k: v for k, v in self.prog.c.items() if k != "wrist_unit"}, **c)).names if n[1:] in {"case", "tail", "unit", "extra"} | more}
        self.assertEqual(names(), set())
        self.assertEqual(names(wrist_case="drawn"), {tag + n for tag in "ab" for n in {"case", "tail"} | more})
        self.assertEqual(names(wrist_case="blocks"), {"acase", "bcase"})
        bare = copy.deepcopy(self.prog)
        bare.c["wrist_case"] = "drawn"          # the case alone weighs nothing
        with package.carried():
            self.assertEqual(still(bare).m.body_subtreemass[0], still(self.prog).m.body_subtreemass[0])

    def test_a_scored_run_refuses_what_would_not_reach_the_planner(self):
        """Its planner works in a process of its own. A switch that is taken and does nothing gives rows with a wrong label: 52 of them, on 27 December 2026."""
        from score import run
        for w in (dict(mass="drawn", plan=True), dict(plan=True), dict(weight="drawn")):
            with self.assertRaises(ValueError):
                run._wrist(w)

    def test_nobody_makes_it_without_the_balance(self):
        with self.assertRaises(ValueError):
            still(self.prog, "drawn")

    def test_both_steppers_give_the_same_bits(self):
        final = []
        prog = copy.deepcopy(self.prog)
        prog.c = dict(prog.c, wrist_unit="drawn")
        with package.carried():
            for stepper in ("python", "c"):
                _, row, robot = through_rig(prog, stepper=sim.STEPPERS[stepper], sensors=sim.CELLS["honest"], seed=3)
                self.assertEqual(robot.stepper.name, stepper)
                final.append(row["metrics"]["final_sha256"])
        self.assertEqual(*final)


def settled(prog, **kw):
    """The same after .1 s of standing: in the very first instant the wheels don't carry yet, the robot falls, and nothing weighs anything."""
    robot = still(prog, **kw)
    for _ in range(400):
        mj.mj_step(robot.m, robot.v)
    return robot


class Cell(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, cls.prog = planned("mug", "item")

    def read(self, robot, **push):
        """The reading of one hand, when ``push`` {body: N along its x} acts, in its own frame."""
        v = robot.v
        v.xfrc_applied[:] = 0.
        for name, f in push.items():
            b = robot.m.body(name).id
            v.xfrc_applied[b, :3] = v.xmat[b].reshape(3, 3) @ np.asarray(f, float)
        mj.mj_forward(robot.m, v)
        return np.array(robot._raw()[3])

    def test_without_errors_it_reads_the_hand_alone(self):
        plain, bare = settled(self.prog), settled(self.prog, cell=sim.Sensors(cell=sim.Cell()))
        for robot in (plain, bare):
            rest, pushed = self.read(robot), self.read(robot, awrist=(-10., 0., 0.))
            # a push on the hand towards the arm. The arm gives way a little in the first instant, the same for both
            self.assertGreater(pushed[0] - rest[0], 1.)
        inside = float(self.read(plain, awrist=(-10., 0., 0.))[0] - self.read(plain)[0]), float(self.read(bare, awrist=(-10., 0., 0.))[0] - self.read(bare)[0])
        self.assertAlmostEqual(*inside, delta=2.5)

    def test_what_hangs_weighs(self):
        a, b = (settled(self.prog, cell=sim.Sensors(cell=sim.Cell(hangs=x))) for x in (0., .205))
        for n, tag in enumerate("ab"):
            up = b.v.xmat[b.m.body(tag + "pitching").id].reshape(3, 3)[2, 0]
            self.assertAlmostEqual(self.read(b)[n] - self.read(a)[n], .205 * 9.81 * up, delta=.12)

    def test_leaks_have_their_size(self):
        """Over many drawn directions the largest error for a side push is what the number says, bending at the seat included."""
        plain = settled(self.prog, cell=sim.Sensors(cell=sim.Cell()))
        base = [self.read(plain, awrist=f) for f in ((0., 0., 0.), (0., 40., 0.))]
        seen = []
        for seed in range(24):
            r = settled(self.prog, cell=sim.Sensors(cell=sim.Cell(side=.01)), seed=seed)
            got = [self.read(r, awrist=f) for f in ((0., 0., 0.), (0., 40., 0.))]
            seen.append(abs((got[1] - got[0] - base[1] + base[0])[0]))
        self.assertLess(max(seen), .42)
        self.assertGreater(max(seen), .15)

    def test_scale_and_drift_are_drawn_and_kept(self):
        r = settled(self.prog, cell=sim.Sensors(cell=sim.Cell(scale=.03, drift=.005)), seed=5)
        plain = settled(self.prog, cell=sim.Sensors(cell=sim.Cell()), seed=5)
        np.testing.assert_allclose(np.abs(self.read(r) / self.read(plain) - 1.), .03, atol=1e-9)
        self.assertGreater(abs(self.read(plain)).min(), 5.)          # both hands hang
        r.i = plain.i = round(40. / r.dt)
        np.testing.assert_allclose(np.abs(self.read(r) - self.read(plain) * (1. + .03 * r.cell.scale)), .2, atol=1e-9)

    def test_the_force_comes_later_and_nothing_else_does(self):
        w = sim.Wrong(sim.Cell(late_ticks=3), np.random.default_rng(0), settled(self.prog).m)
        self.assertEqual([w.hold(k) for k in range(6)], [0, 0, 0, 0, 1, 2])

    def test_the_controller_is_told_noise_and_step_alone(self):
        for name in sim.CELLS:
            r = settled(self.prog, cell=sim.CELLS[name])
            spec, _ = sim.handed(r)
            self.assertEqual(set(spec.notes["sensors"]), set(sim.Sensors().known()))
            self.assertEqual(spec.notes["sensors"], replace(sim.CELLS[name], cell=None).known())
        self.assertEqual(sim.handed(settled(self.prog, cell=sim.CELLS["honest"]))[0].notes, sim.handed(settled(self.prog))[0].notes)


if __name__ == "__main__":
    unittest.main()
