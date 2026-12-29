"""The wrist that weighs something and the force sensor that errs: robot.package.UNITS, rig.g7.CELLS. Off they change nothing, on they do what they say, and nobody is told."""
import copy
from dataclasses import replace
import unittest

import json
from unittest import mock

import mujoco as mj
import numpy as np

import bodies
from fable import world
from rig import g7 as sim, kernel, planner, planning
from robot import instruments, package
from tests import test_rig_planner
from tests.test_rig import planned, through_rig


def still(prog, unit=None, cell=None, **kw):
    """A robot at the start of its program, before the first step."""
    prog = copy.deepcopy(prog)
    if unit:
        prog.c = dict(prog.c, wrist_unit=unit)
    return sim.G7Robot(prog.c, prog, **({"sensors": cell} if cell else {}), **kw)


FACES = "x0", "y0", "z0", "x1", "y1", "z1"          # of a box: lower corner, then upper corner
# Faces for which the drawing gives no number. Where the lower part of an arm ends and its shoulder begins, both inside the box of the cheeks. Where the box over the cable ends at the back: from about 82 mm behind the
# spindle on the cable lies below it, by a straight line between the points of wristcad.top_cable(). The two sides of the tail: 21.2 mm come from an older drawing, the widest thing behind the bracket now is the converter, 18.2.
FREE = {"arm z1", "shoulder z0", "cable x0", "tail y0", "tail y1"}


def drawn(more):
    """Where the drawing has the faces of the boxes of UNITS["drawn"]: {box: {face: (mm, mm by which the box may stand out beyond that)}}, for a box of a pair as on the left side. From wristparams.py and
    manifest.json. Four sizes stand in neither: 3 mm of an arm over the upper cross plate, 16 for the half width of the servo plate at its back end and 7.5 for the bridge behind the shaft of a servo, all three
    in wristcad.py, and 10.11 from the shaft of a servo to the near end of its case, cad.servo(). Heads and nuts have their standard sizes, wristcad.HEADS.
    ``more``: the boxes themselves. Three of them follow the belt in steps, and where a step stands is nobody's number: there the next box has to begin."""
    from hardware.hand import mjcf, wristparams as W
    w = mjcf.manifest()["wrist"]
    size, rooms = {n: p["box_mm"] for n, p in w["parts"].items()}, w["rooms_mm"]
    yaw = next(b for b in package.cases(remote=True) if b.name == "yawcase")            # the shapes that every robot has: what lies between these two faces is in them
    behind, before = 1e3 * yaw.lo[0], 1e3 * yaw.hi[0]
    m5, m5_high, m3_high, m5_hexagon, m6_nut = 4.25, 5., 1.65, 4.62, 10. / 3.**.5
    top = W.CROSS[1][1] + 3.
    low = size["arm+1"][2] - top                                                        # an arm ends in half a circle round the pitch axis
    servo, servo_low = size["pitch_servo+1"], W.AXIS - 10.11
    strip, screw = W.SERVO_PLATE[0] - W.SHEET8, .5 * sum(W.SERVO_PLATE) + m5_hexagon    # the strip under the servo plate, and the long screws in the middle of the plate
    spool = size["spool"][1] / 2.

    def belt(x):
        """|y| of its outside: the line that touches the yaw pulley and a servo pulley."""
        (a, b), far, side = (W.PULLEY[k] * W.PULLEY["pitch"] / 2. / np.pi + 1.17 for k in ("yaw", "servo")), -W.PULLEY["x"], W.PULLEY["y"]
        tilt = np.arctan2(side, far) - np.arcsin((a - b) / np.hypot(far, side))
        return a / np.cos(tilt) - x * np.tan(tilt), .95
    loops = dict(y0=0., z0=(W.PULLEY["belt"][0], .25), z1=(W.PULLEY["belt"][1], .95))
    out = dict(
        arm=dict(x0=-low, x1=low, y0=W.ARM[0], y1=W.ARM[1], z0=-low),
        shoulder=dict(x0=-W.HEAD_WIDE, x1=W.HEAD_WIDE, y0=W.ARM[0], y1=W.ARM[1] + m5_high, z1=top),
        end=dict(x0=(-m6_nut, .3), x1=(m6_nut, .3), y0=W.ARM[1], y1=w["ends_mm"], z0=(-m6_nut, .3), z1=(m6_nut, .3)),
        cheek=dict(x0=-W.HEAD_WIDE, x1=W.HEAD_WIDE, y0=W.ARM[0], y1=W.CHEEK[1][1] + m3_high, z0=W.AXIS - W.HEAD_WIDE, z1=W.CHEEK_TOP),
        motor=dict(x0=-servo[0] / 2., x1=servo[0] / 2., y0=W.PITCH_HORN, y1=W.PITCH_HORN + servo[1], z0=servo_low, z1=servo_low + servo[2]),
        cage=dict(x0=W.CAGE["back"], x1=W.CAGE["wide"], y0=0., y1=W.CAGE["wide"], z0=W.CAGE["low"][0], z1=W.CAGE["top"][1]),
        bolts=dict(x0=min(W.CAGE["bolts"]) - m5, x1=max(W.CAGE["bolts"]) + m5, y0=W.CAGE["bolt_y"] - m5, y1=W.CAGE["bolt_y"] + m5, z0=W.CAGE["low"][0] - m5_high, z1=W.CAGE["low"][0]),
        jacks=dict(x0=W.JACK["front"], x1=W.CAGE["back"], y0=0., y1=W.JACK["y"] + m5_hexagon, z0=strip, z1=screw),
        plate=dict(x0=before, x1=W.JACK["front"], y0=0., y1=W.JACK["half"], z0=strip, z1=screw),
        heel=dict(x0=W.JACK["front"] - size["servo_plate"][0], x1=(behind, .6), y0=0., y1=16., z0=strip, z1=W.SERVO_PLATE[1]),
        back=dict(loops, x0=before, x1=more["mid"]["x0"], y1=belt(more["back"]["x0"])),
        mid=dict(loops, x0=more["back"]["x1"], x1=more["near"]["x0"], y1=belt(more["mid"]["x0"])),
        near=dict(x0=more["mid"]["x1"], x1=W.FLANGE, y0=0., y1=belt(more["near"]["x0"]), z0=W.YAW_Z[1] + W.YAW_BALL[1][2], z1=W.SPINDLE_TOP),
        bridge=dict(x0=W.PULLEY["x"] - 7.5, x1=W.PULLEY["x"] - 7.5 + size["bridge"][0], y0=0., y1=size["bridge"][1] / 2., z0=W.BRIDGE[0], z1=W.BRIDGE[1]),
        cable=dict(x1=rooms["room_bore"][1], y0=0., y1=rooms["room_bore"][3], z0=W.SPINDLE_TOP, z1=rooms["room_top"][5]),
        case=dict(x0=-W.TONGUE[1] - m5_high, x1=1e3 * package.BACK, y0=-spool, y1=spool, z0=-spool, z1=spool),
        tail=dict(x0=w["box_mm"][0], x1=-W.BRACKET[0], z0=w["box_mm"][4], z1=w["box_mm"][4] + W.CELL["long"]))
    return {box: {face: x if isinstance(x, tuple) else (x, .12) for face, x in faces.items()} for box, faces in out.items()}


def misplaced(unit):
    """Every face of the boxes of ``unit`` that is not where the drawing has it, as text. A box may lie inside what is drawn by .08 mm, because its numbers are rounded to a tenth."""
    from hardware.hand import mjcf, wristparams as W
    flat = lambda lo, hi: dict(zip(FACES, 1e3 * np.array([*lo, *hi])))
    sides = {"l": {}, "r": {}}
    for _, name, lo, hi in unit.more:                                                   # the right one of a pair, seen in the mirror
        sides[name[-1]][name[:-1]] = flat(lo, hi) if name[-1] == "l" else flat((lo[0], -hi[1], lo[2]), (hi[0], -lo[1], hi[2]))
    out = []
    for side, more in sides.items():
        boxes = dict(more, case=flat(*unit.case), tail=flat(*unit.tail))
        want = drawn(more)
        assert set(want) == set(boxes), set(want) ^ set(boxes)
        for box, faces in want.items():
            for face, (mm, spare) in faces.items():
                beyond = (boxes[box][face] - mm) * (1 if face[1] == "1" else -1)
                if not -.08 <= beyond <= spare:
                    out.append(f"{box} {face} {side}: {boxes[box][face]:.2f} mm, drawn {mm:.2f}")
        # what holds for the faces in FREE
        if not boxes["shoulder"]["z0"] <= min(W.CHEEK_TOP, boxes["arm"]["z1"]):
            out.append(f"shoulder {side}: a gap below it")
        if min(-boxes["tail"]["y0"], boxes["tail"]["y1"]) < mjcf.manifest()["wrist"]["rooms_mm"]["room_board"][3]:
            out.append("tail: the converter stands out of its side")
    return out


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
                self.assertAlmostEqual(b.subtreemass[0] - a.subtreemass[0], unit.palm[0], delta=.02 * unit.palm[0] + 1e-9)
                a, b = (x.m.body(tag + "turret") for x in (plain, robot))
                self.assertAlmostEqual(b.mass[0] - a.mass[0], unit.yoke[0], delta=.02 * unit.yoke[0] + 1e-9)
                axle = robot.m.body(tag + "axle")
                np.testing.assert_allclose(axle.ipos, [unit.palm[1], 0., unit.palm[2]], atol=1e-9)
                self.assertEqual((int(robot.m.body_weldid[axle.id]), plain.m.body(tag + "wrist").mass[0]), (robot.m.body(tag + "wrist").id, robot.m.body(tag + "wrist").mass[0]))

    def test_every_hand_carries_all_of_it(self):
        """The printed hands put their own inertia in the place of the usual one, after the unit is in. The axle and the pinions were lost by that, 52 g a hand."""
        unit = package.UNITS["drawn"]
        for hand in ("broad", "cad_broad", "cad_slim", "cad_pair"):
            with self.subTest(hand=hand), bodies.using("outboard155", hand), package.carried():
                prog = copy.deepcopy(self.prog)
                prog.c = dict(prog.c, **bodies.settings("outboard155", hand))
                plain, heavy = still(prog).m, still(prog, "drawn").m
                for tag in "ab":
                    got = [heavy.body(tag + part).subtreemass[0] - plain.body(tag + part).subtreemass[0] for part in ("wrist", "pitching", "turret")]
                    np.testing.assert_allclose(got, np.cumsum([unit.palm[0], unit.pitching[0], unit.yoke[0]]), rtol=.02)

    def test_drawn_is_the_wrist_of_the_manifest(self):
        """Mass, middle and size of the unit against the solids of hardware/hand, and the sensor against its calculation: whoever changes the drawing changes these too."""
        from hardware.hand import cell, mjcf, params as P, wristparams as W
        w, unit = mjcf.manifest()["wrist"], package.UNITS["drawn"]
        kg, (x, _, z) = 1e-3 * w["pitching"]["g"], 1e-3 * np.array(w["pitching"]["mm"])
        self.assertAlmostEqual(unit.pitching[0] + .092, kg, places=4)
        self.assertAlmostEqual((unit.pitching[0] * unit.pitching[1] + .046 * .020) / kg, x, places=4)
        self.assertAlmostEqual(unit.pitching[0] * unit.pitching[2] / kg, z, places=4)
        own = 2. * P.PALM_G["pinion"] + 1e-3 * np.pi * 36. * P.WEB * 7.85        # g that the printed palm counts itself
        self.assertAlmostEqual(unit.palm[0], 1e-3 * (w["grams"]["palm"] - own), places=3)
        tube = (30.**2 - 26.**2) * 365. * 2.70e-6                                 # kg of the forearm itself, which the drawing leaves out
        self.assertAlmostEqual(unit.yoke[0], 1e-3 * w["grams"]["yoke"] - .203 + 1e-3 * w["grams"]["forearm"] + tube - .700, places=3)
        self.assertEqual(misplaced(unit), [])
        self.assertEqual([name for _, name, _, _ in unit.more if name[0] in "lr"], [])              # the planners would take it for a finger
        self.assertEqual([body for body, *_ in unit.more if body not in ("turret", "fore")], [])
        # plug and wires of the converter lie in the tail, and nothing but the head of one M5 stands out of its front, less than 2 mm
        lo, hi = 1e3 * np.array(unit.tail)
        for name in ("room_board", "room_wire", "room_data"):
            box = np.array(w["rooms_mm"][name]).reshape(3, 2)
            self.assertTrue((box[:, 0] >= lo - .01).all() and (box[:, 1] <= hi + .01).all(), (name, box))
        self.assertTrue(0. < 5. - W.HEAD_SINK[1] < 2.)                                                                    # an M5 head is 5 mm high
        real, told = sim.CELLS["honest"].cell, dict(zip(("bend", "side"), cell.crooked()))
        self.assertAlmostEqual(real.hangs, cell.hangs() - 1e-3 * w["grams"]["palm"], places=3)
        for name, value in told.items():
            self.assertTrue(1.3 * value < getattr(real, name) < 2. * value, (name, value))
        self.assertGreater(real.drift, 6. / 60. * .05 * .99)
        self.assertGreater(sim.CELLS["honest"].force_noise, max(cell.noise().values()))

    def test_a_face_that_moves_by_a_millimetre_is_noticed(self):
        """Many faces could be moved inwards without a word: the boxes were compared with the drawing in some places only. Every face of every box, one after the other, in memory."""
        unit, noticed, not_noticed = package.UNITS["drawn"], 0, set()

        def moved(corners, face, way):
            """1 mm: inwards for ``way`` 1, outwards for -1."""
            corners = np.array(corners)
            corners[face // 3, face % 3] += 1e-3 * way * (1 if face < 3 else -1)
            return tuple(map(tuple, corners))
        for way in (1, -1):
            for face in range(6):
                rows = [(name[:-1], replace(unit, more=(*unit.more[:i], (body, name, *moved((lo, hi), face, way)), *unit.more[i + 1:]))) for i, (body, name, lo, hi) in enumerate(unit.more)]
                for box, other in (*rows, ("case", replace(unit, case=moved(unit.case, face, way))), ("tail", replace(unit, tail=moved(unit.tail, face, way)))):
                    if misplaced(other):
                        noticed += 1
                    else:
                        not_noticed.add((f"{box} {FACES[face]}", way))
        self.assertEqual(not_noticed, {(name, way) for name in FREE for way in (1, -1)})
        self.assertEqual(noticed, 2 * (6 * (len(unit.more) + 2) - 2 * 3 - 2))              # three of the five stand on both sides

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

    def test_the_play_that_is_left_out_is_compared_with_the_play_that_is_simulated(self):
        """The list once took the play of the condition none for that of a first build."""
        from hardware.hand import yoke
        from score import conditions
        said, own = bodies.LEFT_OUT[0], still(self.prog).servo
        turns = own.play > .0005                                                                                   # all but the lifts
        self.assertEqual((int(turns.sum()), conditions.CONDITIONS["none"].play_mrad), (10, 0.))                     # none adds nothing to what the joints have
        np.testing.assert_allclose(own.play[turns], .0035, rtol=.16)                                               # each its own, by up to 15 %
        self.assertIn(f"3.5 mrad in the condition none and {conditions.CONDITIONS['firstbuild'].play_mrad:g} in firstbuild", said)
        z = yoke.play()
        low, high = ({k: f"{v[i]:.0f}" for k, v in z.items()} for i in (0, 1))
        self.assertIn("pitch {} to {}, roll {} to {} and yaw {} to {}".format(*(x[k] for k in ("pitch", "roll", "yaw") for x in (low, high))), said)
        self.assertIn(f"{z['pitch'][2]:.0f}, {z['roll'][2]:.0f} and {z['yaw'][2]:.0f} if", said)

    def test_the_way_up_that_is_left_out_is_that_of_the_manifest(self):
        """The list kept the angles of the first drawing, 19 to 29 degrees, through two newer ones."""
        from hardware.hand import mjcf
        said, up = [x for x in bodies.LEFT_OUT if x.startswith("the end of the way up")], mjcf.manifest()["wrist"]["swing"]["hand_up_deg"].values()
        self.assertEqual(len(said), 1)
        self.assertIn(f"meets the yoke at {min(up):g} to {max(up):g} degrees", said[0])
        robot = still(self.prog)
        limit = np.degrees(robot.m.joint("apitch").range)
        self.assertIn(f"The simulated joint goes {-limit[0]:.0f},", said[0])

    def test_a_scored_run_refuses_what_would_not_reach_the_planner(self):
        """Its planner works in a process of its own. A switch that is taken and does nothing gives rows with a wrong label: 52 of them, on 27 December 2026."""
        from score import run
        for w in (dict(plan=True), dict(plan=True, cell="honest"), dict(mass="drawn", plan="drawn"), dict(weight="drawn")):
            with self.assertRaises(ValueError):
                run._wrist(w)
        with self.assertRaises(ValueError):
            bodies.settings("outboard155", "broad", "heavy")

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


class Told(unittest.TestCase):
    """The word plan of a scored run: the size of the wrist, by its name, and nothing else of it."""

    def reached(self, **wrist):
        """What the closed process planned with, and what a controller would be given, without a run."""
        from score import conditions, run

        class Enough(Exception):
            pass
        seen = {}

        def stop(r, plan, room, errors, hidden, salt, p, decoy, box, played):
            other = dict(p, wrist={})
            seen.update(plan=plan, record=r, given=[run.Built(plan, room, errors, hidden, x).sealed() for x in (p, other)])
            raise Enough
        with mock.patch.object(run, "_execute", stop), self.assertRaises(Enough):
            run.one(dict(set="dev150", index=19, controller="known", conditions=["firstbuild"], **({"wrist": wrist} if wrist else {})))
        return seen

    def test_the_closed_planner_plans_with_the_boxes(self):
        without, told = self.reached(), self.reached(mass="drawn", plan=True, cell="honest")
        silent = self.reached(mass="drawn", cell="honest")
        c, plain = told["plan"].prog.c, without["plan"].prog.c
        self.assertEqual({k: v for k, v in c.items() if k not in plain}, {"wrist_case": "drawn"})
        self.assertEqual({k: c[k] for k in plain}, plain)
        self.assertEqual(silent["plan"].prog.recipe(), without["plan"].prog.recipe())                             # not told, the program is that of a hand without its wrist
        self.assertNotEqual(told["plan"].prog.recipe(), without["plan"].prog.recipe())                            # spoon 19 is one of those that change
        self.assertEqual(told["record"]["metrics"]["fast"], "c")
        self.assertEqual(told["record"]["options"]["wrist"], dict(mass="drawn", plan=True, cell="honest"))
        self.assertNotIn("wrist", without["record"]["options"])

    def test_the_controller_gets_the_size_of_its_robot_and_nothing_else(self):
        """Weight and errors of the sensor change no bit of what is handed over: the same program for a robot that has neither gives the same."""
        seen = self.reached(mass="drawn", plan=True, cell="honest")
        self.assertEqual(*seen["given"])

    def test_the_camera_sees_the_wrist_that_is_there(self):
        from score import controllers, sets
        q, shown = sets.request("dev150", 19), []
        case = dict(controllers.brief(q, bodies.settings()), camera_mount=controllers.MOUNT)
        for more in ({}, dict(wrist_case="drawn")):
            shown.append(controllers.picture(dict(case, **more), q["room"], 1)[1])
        far = np.abs(shown[0].astype(int) - shown[1]) > 100                                                         # mm. The noise is drawn per pixel that sees something, so all later ones differ a little too
        self.assertGreater(int(far.sum()), 3000)
        self.assertLess(int(far.sum()), .06 * far.size)


class Compiled(test_rig_planner.Compiled):
    """All comparisons of the compiled queries with fable's own once more, for a hand with the drawn wrist."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        own = planning.request
        patch = mock.patch.object(planning, "request", lambda p: dict(own(p), **bodies.settings("outboard155", "broad", "drawn")))
        patch.start()
        cls.addClassCleanup(patch.stop)

    def test_the_boxes_come_close_and_both_say_so(self):
        """Hands thrown around the article. Pairs with a box of the wrist, their distances and the answers are the same in both."""
        a, b, how = test_rig_planner.pair_of_skills(30)
        self.assertEqual((how, a.w.names), ("c", b.w.names))
        boxes = {tag + n for tag in "ab" for n in ("case", "tail", *(name for _, name, _, _ in package.UNITS["drawn"].more))}
        self.assertEqual(boxes - set(a.w.names), set())
        self.assertEqual([p for p in a.w.builtin if {a.w.names[k] for k in p} & boxes], [])                        # no box is excused from the start
        rng, near, decides = np.random.default_rng(7), 0, 0
        for base, q in test_rig_planner.random_rows(a.w, rng, 300):
            ctx = test_rig_planner.random_context(a.w, rng, base, q)
            want = a.p.clearance(ctx, q)
            self.assertEqual(want, b.p.clearance(ctx, q))
            found = a.w.contacts()
            self.assertEqual(found, b.w.contacts())
            near += any({a.w.names[g], a.w.names[o]} & boxes for g, o, _ in found)
            decides += bool({*(a.w.own_pair or ()), *(a.w.clearance(ctx.held, ctx.touching, ctx.ignore_article, bool(ctx.attach), ctx.closed, ctx.graze)[3] or ())} & boxes)
        self.assertGreater(near, 60)
        self.assertGreater(decides, 20)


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
