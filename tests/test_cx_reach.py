"""Synthetic reach-screen checks without CUDA, motion or scene generation."""
from types import SimpleNamespace as NS
from unittest import TestCase
from threading import Thread

import numpy as np

from cx import reach, reach_pipe as proto


def mock_device(spec, x):
    values = x[:, 1].reshape(-1, 2).min(axis=1)
    return np.tile(values, (4, 1)), .12


class Circuit(TestCase):
    def test_bounded_numeric_packets(self):
        a, b = proto.channel()
        results = []
        spec = np.zeros((2, 17))
        with a, b:
            t = Thread(target=lambda:results.append(proto.serve(a, mock_device)), daemon=True)
            t.start()
            for count in (1, 128, 4, 12):
                x = np.arange(count*14.).reshape((-1, 7))
                v, usage, ms = proto.ask(b, spec, x)
                np.testing.assert_array_equal(v, mock_device(spec, x)[0])
                self.assertGreaterEqual(usage, 0.)
                self.assertAlmostEqual(ms, .12)
            for n in (0, 1, 3, 258):
                with self.assertRaises(ValueError):
                    proto.ask(b, spec, np.ones((n, 7)))
            with self.assertRaises(ValueError):
                proto.ask(b, spec, np.full((2, 7), np.nan))
            proto.end(b)
            t.join(1.)
        self.assertEqual(results, [4])

    def test_malformed_packet(self):
        a, b = proto.channel()
        with a, b:
            b.sendall(proto.HEADER.pack(200))
            with self.assertRaises(ValueError):
                proto.serve(a, mock_device)
            b.sendall(proto.HEADER.pack(1))
            b.close()
            with self.assertRaises(EOFError):
                proto.serve(a, mock_device)

    def test_padding_discards_unqueried_values(self):
        class Sim:
            def __init__(self, arrays):
                pass

            def run(self, arrays, dense):
                result, ms = mock_device(arrays["geometry"], arrays["stations"])
                return {"minimum":result}, ms

        solve = proto.Padded(Sim)
        for n in (2, 256, 6):
            x = np.arange(n*7.).reshape((-1, 7))
            first = np.zeros((2, 17))
            v, ms = solve(first, x)
            np.testing.assert_array_equal(v, mock_device(first, x)[0])

    def test_zero_vs_rejection_boundary(self):
        a = np.array([0., -1., -reach.EPS, .2])
        b = a.copy()
        self.assertEqual(reach.checked(a, b)["changed"], 0)
        b[0] = -1.e-14
        b[2] = -reach.EPS-1.e-14
        r = reach.checked(b, a)
        self.assertEqual((r["skip_changed"], r["changed"], r["unsafe_skip"]), (1, 1, 0))

    def test_order_idle_arm_and_native_fallback(self):
        arm = lambda s:NS(side=s, link=.3, shoulder=.2, x0=0., offset=.1,
                          lower=np.full(6,-2.), upper=np.full(6,2.))
        world = NS(arms={"a":arm(1), "b":arm(-1)}, rest={}, stow={"a":1,"b":2})
        offers = [NS(tcp=np.array([0., x, 0., 0., 0., 0.]))
                  for x in [-1., -2., -1.e-12, 1.]+[-2.]*127]
        original = lambda *args:("direct", args[1])
        skill = NS(w=world, room={"drive":.1}, parked=lambda t:3, tried=0,
                   candidate=original, grasps=lambda o,g,t:offers, reject=lambda s:(None,s))
        def engine(spec, stations):
            values, ms = mock_device(spec, stations)
            return values, .001, ms
        gate = reach.Gate(skill, None, NS(moved_grasp=lambda tcp,*args:tcp), engine)
        origin, goal = object(), object()
        for i, g in enumerate(skill.grasps(origin, goal, .3)):
            for tag, branch in reach.GROUPS:
                skill.tried += 1
                value = skill.candidate(tag, branch, .1, g, origin, goal, .3)
                if i in (0, 2, 3):
                    self.assertEqual(value, ("direct", branch))
                else:
                    self.assertEqual(value, (None, "reach"))
                    self.assertEqual(world.rest[tag], world.stow[tag])
                    self.assertEqual(world.rest["b" if tag == "a" else "a"], 3)
        self.assertEqual(gate.stats["skipped"], 512)
        self.assertEqual(gate.stats["ambiguous"], 4)
        self.assertEqual(gate.stats["batches"], 2)
        self.assertIsNone(gate.active)
