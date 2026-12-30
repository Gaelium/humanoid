"""The two switches for the robot as drawn (int-study15): wipe (control/wipe.py) and lower (score/controllers.py). No physics."""
from types import SimpleNamespace
import unittest

import numpy as np

import bodies
import control
from control import core, wipe
from fable.skills_wipe import Regulator
from plant import attempts, returns
from robot import package
from score import conditions, controllers, sets

PITCH, REST = .45, -4.           # rad, N the cell reads in free air


class Hand:
    """One hand inclined by PITCH that goes along y or back, and points ``along`` of the way along it."""

    def __init__(self, along=.45):
        self.R = np.array([[np.sqrt(1. - along ** 2 - np.sin(PITCH) ** 2), 0., 0.], [along, 1., 0.], [-np.sin(PITCH), 0., 1.]])

    def fk(self, q):
        return np.array([.5, q[1], .9 + q[0]]), self.R


class TestWipe(unittest.TestCase):
    def feed(self, press, seconds=3., along=0., speed=0., on=True):
        """-> m by which the regulator moved a hand that is pressed up with ``press`` N and dragged with half of it"""
        hook, r = Regulator("a", 1), SimpleNamespace(q=dict(a=np.array([0., 0., 0., 0., PITCH, 0.])), wrist_N=dict(a=REST))
        hook.rng = SimpleNamespace(standard_normal=lambda: 0.)
        roles = [SimpleNamespace(role=n) for n in ("lift", "shoulder", "elbow", "yaw", "wrist_pitch", "wrist_roll")]
        ctl = SimpleNamespace(reading=r, kin=dict(a=Hand(along)), spec=SimpleNamespace(arms=dict(a=roles)), step_s=.005)
        fed, mon, y = wipe.Fed(hook, ctl, wipe.Settings(), {}) if on else hook, SimpleNamespace(forces=[np.zeros(3), np.zeros(3)]), 0.
        for n in range(round(seconds / .005)):
            t = n * .005
            phase = "Tare" if t < .5 else "Wipe"
            if phase == "Wipe":
                y += speed * .005
                r.wrist_N["a"] = REST + press * (np.sin(PITCH) + .5 * along * np.sign(speed))
            fed(t, phase, np.array([[0., y, 0., 0., PITCH, 0.], np.zeros(6)]), SimpleNamespace(delay=0), mon)
        return hook.z

    def test_the_regulator_sees_the_press_under_a_flat_hand(self):
        self.assertLess(self.feed(7., on=False), -.0025)                    # blind: it sinks all the time, whatever the worktop says
        self.assertAlmostEqual(self.feed(7.), 0., delta=.0003)
        self.assertLess(self.feed(2.), -.001)
        self.assertGreater(self.feed(14.), .001)

    def test_the_drag_is_reckoned_with_and_a_blind_way_back_sinks_slowly(self):
        self.assertAlmostEqual(self.feed(7., along=.45, speed=.02), 0., delta=.0003)
        self.assertAlmostEqual(self.feed(7., along=.45, speed=-.02), -wipe.Settings().feed * 2.5, delta=.0001)

    def test_it_leaves_a_steep_hand_and_other_tasks_alone(self):
        for index, why in ((6, "the hand points down enough"), (0, "no wipe")):
            q = sets.request("dev150", index)
            prog = controllers.known(controllers.brief(q, {}), q["room"]).prog
            robot = attempts.Robot(prog.c, prog)
            first = robot.connect()
            a, b = (control.make(prog, robot.spec, robot.kin, gentle=True, **k) for k in ({}, dict(wipe=True)))
            self.assertEqual((b.log["wipe"]["on"], b.log["wipe"]["why"]), (False, why))
            for _ in range(400):
                x, y = a.step(first), b.step(first)
                self.assertTrue(all((x.q[k] == y.q[k]).all() for k in x.q))


class TestGive(unittest.TestCase):
    def test_the_edge_is_felt_for_without_the_give_of_the_tips(self):
        q = sets.request("dev150", 1)
        with bodies.using("outboard155", "cad_pair"):
            prog = controllers.known(controllers.brief(q, bodies.settings("outboard155", "cad_pair")), q["room"], ample=True, edge=True).prog
            self.assertIn("edge", prog.notes)
            robot = attempts.Robot(prog.c, prog)
            ctl = control.make(prog, robot.spec, robot.kin, feel=dict(give=2.8, net=True))
        part = {type(x).__name__: x for x in ctl.parts}
        self.assertEqual((part["Edge"].press.give, part["Edge"].press.net, part["Feel"].s.give), (0., True, 2.8))


class TestLower(unittest.TestCase):
    def test_the_lowered_arm_shows_the_return_behind_it_and_the_time_is_paid(self):
        q, more = sets.request("dev150", 45), dict(tops=True, rears=True)
        with bodies.using("outboard155", "cad_pair"), package.carried():
            case = dict(controllers.brief(q, bodies.settings("outboard155", "cad_pair", "drawn"), 0), camera_mount=controllers.MOUNT)
            seen = {}
            for lower in (False, True):
                frame = controllers.picture(case, q["room"], conditions.hidden(sets.salt("dev150"), q, "camera"), lower=lower)
                asked = []
                keep, controllers._plan = controllers._plan, lambda case, room, options, think_s=0.: asked.append(think_s) or controllers.Plan(believed=room)
                try:
                    plan = controllers.camera(case, *frame, **more, lower=lower)
                finally:
                    controllers._plan = keep
                seen[lower] = {x["sign"] for x in plan.believed["observed_sides"] if not x.get("partition")}, asked[0]
        self.assertEqual({int(k) for k in returns.true(q["room"])}, {1, -1})
        self.assertEqual((seen[False][0], seen[True][0]), ({1}, {1, -1}))
        self.assertAlmostEqual(seen[True][1] - seen[False][1], controllers.LOWER_S)


if __name__ == "__main__":
    unittest.main()
