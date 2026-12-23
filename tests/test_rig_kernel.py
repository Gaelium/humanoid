"""The compiled stepper gives the bits of the Python one, says when it does not apply, and the check can see a difference."""
import copy
import ctypes as ct
import math
from pathlib import Path
import sys
import unittest
from unittest import mock

import mujoco as mj
import numpy as np

from fable import g7
from rig import api, check, g7 as sim, kernel
from robot import bridge, bus_time, monitor, package, pendulum, series, wrist_drive

CASE = dict(task="mug", cell="item", block="homesone", index=5, condition="firstbuild")
PLAN = []


def robot(stepper, **kw):
    if not PLAN:
        PLAN.append(check.prepare(CASE))
    prog, setup = PLAN[0]
    prog = copy.deepcopy(prog)
    return sim.G7Robot(prog.c, prog, stepper=stepper, **{**setup, **kw})


class Noise:
    """Stands in for mj_step: seeded states that visit ties, limits, deep contacts, guide stops and overloads."""
    def __init__(self, r, seed):
        self.r, self.rng, self.q0, self.rest = r, np.random.default_rng(seed), r.v.qpos.copy(), True
        m = r.m
        self.free = np.array([m.joint(j).qposadr[0] for j in range(m.njnt) if m.jnt_type[j] != mj.mjtJoint.mjJNT_FREE])
        self.guide = m.joint("bcenter")
        self.odd = [m.geom(n).id for n in ("floor", "lefttire", "righttire", "caster", "alpad", "brpad")]

    def __call__(self, *_):
        r, g, m, v = self.r, self.rng, self.r.m, self.r.v
        v.time += r.dt
        if g.random() < .1:                         # the same state again: a peak keeps its first time
            return
        size = g.choice([0., 1e-6, 1e-3, .02])
        v.qpos[self.free] = self.q0[self.free] + size * g.normal(size=len(self.free))
        if g.random() < .3:                         # exact halves of the 0.1 mm slide counts
            v.qpos[self.free] = np.rint(v.qpos[self.free] * 1e4) * 1e-4 + .5e-4
        v.qpos[self.guide.qposadr[0]] = g.choice([0., -0., .001, .0036, -.0041]) + size * g.normal()
        v.qvel[:] = g.choice([0., .01, 3.]) * g.normal(size=m.nv) * (not self.rest)
        self.rest = False
        for x in (v.actuator_force, v.actuator_length, v.actuator_velocity):
            x[:] = g.choice([0., .1, 40.]) * g.normal(size=m.nu)
        v.sensordata[:] = g.choice([1., 50.]) * g.normal(size=m.nsensordata)
        for c in range(v.ncon):
            v.contact[c].dist = g.choice([1e-4, -1e-3, -.006]) * g.random()
            v.contact[c].geom[:] = g.choice(self.odd, 2, replace=False) if g.random() < .5 else g.integers(0, m.ngeom, 2)
            v.contact[c].frame[5] = g.choice([0., .1])
            v.contact[c].efc_address = 3 * c        # so that the contact carries a force
        v.efc_type[:] = g.choice([int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT), int(mj.mjtConstraint.mjCNSTR_CONTACT_ELLIPTIC)], v.nefc)
        v.efc_id[:] = g.choice([self.guide.id, 0], v.nefc)
        v.efc_force[:] = 20 * g.normal(size=v.nefc)
        mj.mj_kinematics(m, v)
        mj.mj_comPos(m, v)


def inside(r):
    """Everything the two steppers are allowed to touch, as plain values."""
    s, w, g = r.servo, r.wrist, r.guides
    skip = {"s", "v", "m", "d", "sensor", "link", "queue", "drive", "regulator", "next"}
    servo = {k: x for k, x in vars(s).items() if k not in skip and isinstance(x, (int, float, np.generic, np.ndarray))}
    mon = {k: getattr(r.mon, k) for k in ("loads", "slip", "margin", "static", "max_moment", "max_force", "events", "consecutive")}
    jaws = [dict(tick=x.tick, previous=x.previous, sq=x.sq, v=x.v, force=x.force, goal=x.loop.goal, demand=x.loop.demand,
                 command=x.loop.command, pending=x.poll.pending) for x in g.audit.readers]
    d = w.drive
    wrist = dict(n=w.n, used=d.used, total=d.poll.total, skew=d.poll.skew, q=d.poll.q, v=d.poll.v, goal=d.goal, raw=d.raw,
                 audit=w.data[:, :w.n], drive=d.data[:, :w.n])
    return g7.plain(dict(servo=servo, mon=mon, first=getattr(r.mon, "first_pair", None), metrics=r.metrics, jaws=jaws,
                         wrist=wrist, ctrl=r.v.ctrl, loss=r.m.dof_frictionloss, previous=g.previous, state=check.state(r.v, r.m)))


@unittest.skipIf(kernel.library()[2], kernel.library()[2])
class SameBits(unittest.TestCase):
    def drive(self, r, ticks, seed):
        g = np.random.default_rng([seed, 1])
        lo, hi = r.servo.qmin, r.servo.qmax
        r.connect()
        r.enable()
        for _ in range(ticks):
            q = r.servo.last + g.choice([0., 1e-3, .1]) * g.normal(size=12) * (hi - lo)
            jaw = {t: api.Grip(g.choice([.02, .1]), g.choice([None, 1.07, .5, 20., 40.])) for t in "ab"}
            r.step(api.Command(t=0., q=dict(a=q[:6], b=q[6:]), jaw=jaw, base=(g.normal() * .1, 0.), phase="x"))

    def test_random_states(self):
        for seed in range(3):
            a, b = robot(sim.PythonStepper), robot(kernel.CStepper)
            self.assertEqual(b.stepper.name, "c")
            for r in (a, b):
                r.task.sample = lambda *_: None     # the scorer does not know these states
            with mock.patch.object(mj, "mj_step", Noise(a, seed)):
                self.drive(a, 120, seed)
            fake = ct.CFUNCTYPE(None, ct.c_void_p, ct.c_void_p)(Noise(b, seed))
            b.stepper.k.step = ct.cast(fake, ct.c_void_p).value
            self.drive(b, 120, seed)
            x, y = inside(a), inside(b)
            self.assertEqual(check.differences(x, y)[:10], [])
            # the random states did reach the rare branches
            guide, jaw = x["metrics"]["guides"]["b"], x["metrics"]["jaw_drive"]["a"]
            self.assertTrue({"deep_contact", "guide_limit", "collision"} <= x["mon"]["events"].keys() and any(x["mon"]["loads"]))
            self.assertTrue(guide["stop_ms"] > 0 and guide["impulse_Ns"] > 0 and guide["helper_ms"] > 0)
            self.assertTrue(jaw["over_ms"] > 0 and jaw["probe_samples"] > 0 and jaw["limited_ms"] > 0 and jaw["curve"] > 1)

    def test_allowed_pairs_are_read_at_every_tick(self):
        """One pair takes the place of another in the same set, so that neither the object nor its size changes."""
        for r in (robot(sim.PythonStepper), robot(kernel.CStepper)):
            r.stepper.block(0, 1)
            pad, floor = r.m.geom("alpad").id, r.mon.floor
            r.v.contact[0].geom[:] = pad, floor
            allowed, run = {(floor, pad), (1, 2)}, []
            for out, into in (((), ()), ((floor, pad), (3, 4)), ((3, 4), (pad, floor)), ((pad, floor), (5, 6))):
                allowed.discard(out)
                if into:
                    allowed.add(into)
                self.assertEqual(len(allowed), 2)
                self.assertIn((pad, floor), r.mon.sample(.5, .02, allowed))
                run.append(r.mon.consecutive["collision"])
            self.assertEqual(run, [0, .02, 0, .02])
            self.assertEqual(r.mon.first_pair, ("alpad", "floor"))

    def test_square_is_python_power(self):
        x = np.random.default_rng(5).normal(size=50000)
        self.assertEqual(sum(kernel.library()[0].square(float(z)) != z**2 for z in x), 0)

    def test_real_steps(self):
        states = []
        for make in (sim.PythonStepper, kernel.CStepper):
            trace = check.Trace()
            r = robot(make, observers=(trace,))
            r.limit = 60 * r.count                  # 0.3 s of the program
            from rig import legacy, play
            p = legacy.LegacyPlayer(PLAN[0][0], r.spec, r.kin)
            p.robot = r
            self.assertEqual(play.run(r, p), "done")
            states.append((trace.rows, inside(r)))
        self.assertEqual(len(states[0][0]), 60)
        self.assertEqual(states[0][0], states[1][0])
        self.assertEqual(check.differences(states[0][1], states[1][1]), [])


class Selection(unittest.TestCase):
    def test_patched_reference_selects_python(self):
        with mock.patch.object(series.Regulator, "duty", lambda *_: 0.):
            r = robot(kernel.CStepper)
        self.assertTrue(r.stepper.name.startswith("python: "), r.stepper.name)
        self.assertNotIn("sample", vars(r.mon))
        r.stepper.block(0, 1)
        self.assertEqual(r.wrist.n, 1)

    def test_every_replaced_function_is_watched(self):
        """Patches of the ones that were once missing, then a trace of all that the Python stepper calls."""
        for owner, name in ((wrist_drive, "levels"), (pendulum.Motor, "dry"), (mj, "mj_step"), (mj, "mj_contactForce"), (bridge.Sweep, "observe"),
                            (monitor, "chassis_metrics"), (package, "pitch_moment"), (sim.PythonStepper, "block")):
            with mock.patch.object(owner, name, lambda *_: 0.):
                self.assertRegex(kernel.reference().why(), rf"\b{name} is patched")
        with mock.patch.object(bus_time, "STALL", 1.):
            self.assertEqual(kernel.unsupported(robot(sim.PythonStepper)), "two stall torques")
        r, called = robot(sim.PythonStepper), {}

        def note(frame, event, arg):
            if event == "call" and Path(frame.f_code.co_filename).parent.name in ("robot", "fable", "rig"):
                called[frame.f_code] = frame.f_code.co_name
            elif event == "c_call" and (getattr(arg, "__module__", None) or "").startswith("mujoco"):
                called[arg] = arg.__name__

        def traced(owner, name):
            f = getattr(owner, name)

            def run(*a, **k):
                sys.setprofile(note)
                try:
                    return f(*a, **k)
                finally:
                    sys.setprofile(None)
            setattr(owner, name, run)
        traced(r.stepper, "block"), traced(r.mon, "sample"), traced(r.servo, "drive")
        r.limit = 60 * r.count
        from rig import legacy, play
        p = legacy.LegacyPlayer(PLAN[0][0], r.spec, r.kin)
        p.robot = r
        self.assertEqual(play.run(r, p), "done")
        known = {getattr(f, "__code__", f) for _, f, _, _ in kernel.reference().rows()}
        self.assertGreater(len(called), 30)
        self.assertEqual([n for f, n in called.items() if f not in known and not n.startswith("<")], [])

    @unittest.skipIf(kernel.library()[2], kernel.library()[2])
    def test_python_servo_shows_in_the_name(self):
        prog, _ = check.prepare(CASE)
        prog.c = dict(prog.c, mode="M")             # the mechanical reference has a servo without sensors
        r = sim.G7Robot(prog.c, prog, stepper=kernel.CStepper)
        self.assertNotIn("drive", vars(r.servo))
        self.assertEqual(r.stepper.name, "c, with servo.drive in python")

    def test_missing_library_selects_python(self):
        with mock.patch.object(kernel, "library", lambda: (None, None, "kernel not built, run native/build.sh")):
            self.assertEqual(robot(kernel.CStepper).stepper.name, "python: kernel not built, run native/build.sh")

    def test_check_sees_small_differences(self):
        a = dict(x=[1., 0., math.nan], y=dict(k=1))
        self.assertEqual(check.differences(a, copy.deepcopy(a)), [])
        for b in (dict(x=[1. + 2**-52, 0., math.nan], y=dict(k=1)), dict(x=[1., -0., math.nan], y=dict(k=1)),
                  dict(x=[1., 0., math.nan], y=dict(k=1.)), dict(x=[1., 0.], y=dict(k=1)), dict(y=dict(k=1), x=[1., 0., math.nan])):
            self.assertEqual(len(check.differences(a, b)), 1)


if __name__ == "__main__":
    unittest.main()
