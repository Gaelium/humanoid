"""Small algebra and instrumentation fixtures. No physics stepping or camera rendering."""
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import ablate, angles, loads, mug
from robot import home_layout


class CommandTests(unittest.TestCase):
    def program(self):
        return NS(c=dict(task="mug", mode="M", seed=0), effort=10.625, gap=.091,
                  reach=.994, q=np.arange(6.), path=NS(t=[0., .4, .9]))

    def test_native_is_inherited(self):
        p = self.program()
        self.assertEqual(mug.requested_effort(p, "native"), p.effort)
        self.assertEqual(mug.requested_effort(p, "test12"), 12.)
        candidate = loads.trial(p, 12., 3)
        self.assertEqual(candidate.c, dict(task="mug", mode="A", seed=3))
        self.assertEqual(p.c["seed"], 0)
        self.assertEqual(p.effort, 10.625)
        p.c["task"] = "plate"
        self.assertEqual(mug.requested_effort(p, "test12"), p.effort)

    def test_all_inputs_bound(self):
        p = self.program()
        h = loads.command(p, "original")
        self.assertEqual(h, loads.command(self.program(), "original"))
        self.assertNotEqual(h, loads.command(p, "different"))
        for attr in ("gap", "reach", "effort"):
            changed = self.program()
            setattr(changed, attr, getattr(p, attr)+.001)
            self.assertNotEqual(h, loads.command(changed, "original"))
        p.q[0] += .01
        self.assertNotEqual(h, loads.command(p, "original"))
        p.feedback = lambda *args: None
        with self.assertRaises(ValueError):
            loads.command(p, "original")

    def test_observation_only_sign(self):
        room = dict(home_layout.nominal("mug"), yaw=0., mu=.54)
        xyz = [room["x"]+room["drive"]-.079, room["y"], room["z"]+.053]
        data = np.tile(xyz, (16, 1))
        with patch.object(mug, "fit", return_value=(room, {}, None, data)):
            with patch.object(mug.policy, "supported", return_value=(24, True)):
                signed, note = mug.estimate("mug", None, "D")
        self.assertEqual(note["direction"], "signed_votes")
        self.assertTrue(note["flipped"])
        self.assertAlmostEqual(signed["yaw"], np.pi)
        self.assertEqual(dict(signed, yaw=room["yaw"]), room)

    def test_complete_design(self):
        self.assertEqual(len(ablate.jobs()), 40)
        self.assertEqual(len(angles.jobs()), 48)
        self.assertEqual(set(mug.FACTORS), {"S", "D", "F", "FD"})
        self.assertEqual(len(mug.CHOICES), 8)

    def test_indistinguishable_angles(self):
        a = dict(layout="dummy", offset=-22.5, frames={"R": "same", "R2": "repeat", "L": "left"})
        b = dict(a, offset=22.5, frames=dict(a["frames"], L="different"))
        out = angles.indistinguishable([a, b])
        self.assertEqual(len(out), 1)
        self.assertTrue(out[0]["repeat_identical"])
        self.assertFalse(out[0]["other_post_identical"])
        self.assertEqual(angles.indistinguishable([a, dict(b, offset=0)]), [])

    def test_one_extra_view_at_most(self):
        room = home_layout.nominal("mug")
        x, y, z = room["x"]+room["drive"], room["y"], room["z"]
        stem = np.array([[x-.080, y, z+h] for h in np.linspace(.025, .071, 24)])
        empty = NS(camera=NS(cloud=lambda _: np.empty((0, 3))), image=None)
        sight = NS(camera=NS(cloud=lambda _: stem), image=None)
        for first, second, requested, ok in ((empty, empty, True, False), (empty, sight, True, True),
                                              (sight, sight, False, True)):
            calls = []
            def acquire():
                calls.append(1)
                return second
            with patch.object(mug.policy, "estimate", return_value=(room, {})):
                result, info = mug.reobserve(first, acquire)
            self.assertEqual(len(calls), int(requested))
            self.assertEqual(info["second"], requested)
            self.assertEqual(result is not None, ok)

    def test_per_pad_force(self):
        t = NS(v=NS(contact=NS(geom=[(42, 80), (80, 41), (51, 80), (51, 66)])),
               mon=NS(pad={41, 51}, pad_alias={42: 41}, moments=[np.array([0., 3., 4.])]),
               object={80}, d={"dims": [0., 0., 0., .1]}, m=None)
        def wrench(m, v, i, buf):
            buf[0] = (6.2, 6.1, 11., 99.)[i]
        trace = loads.Loads()
        with patch.object(trace.tape, "record"), patch.object(loads.mj, "mj_contactForce", wrench):
            trace.record(t, 0., {"load_N": 1.981}, "Grip")
        self.assertAlmostEqual(trace.peak, 12.3)
        self.assertAlmostEqual(trace.support, 1.)
        self.assertEqual(trace.torque, 5.)
        self.assertEqual(trace.over, {"9": 1, "12": 1, "18": 0, "22": 0})
        self.assertEqual(trace.at["phase"], "Grip")

    def test_native_drive_observer(self):
        axes = {f"axis{j}": dict(limit_Nm=2., applied_Nm=.5*j, requested_Nm=.6*j,
                                  clipped_ms=5., peak_s=.3, peak_phase="Grip") for j in range(6)}
        result = loads.wrist_axes(dict(metrics=dict(wrist_audit=dict(axes=axes, dt_us=250., steps=800))))
        self.assertEqual(result["requested_Nm"], 3.)
        self.assertEqual(result["applied_Nm"], 2.5)


if __name__ == "__main__":
    unittest.main()
