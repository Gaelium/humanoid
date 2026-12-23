"""The compiled stepper gives the bits of the Python one, says when it does not apply, and the check can see a difference."""
import copy
import ctypes as ct
import dataclasses
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import mujoco as mj
import numpy as np

from fable import g7
from rig import api, check, g7 as sim, kernel
from robot import bridge, bus_time, instruments, monitor, package, pendulum, series, wrist_drive
from simq import parts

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


def readers(r):
    return r.guides.audit.readers


def put(owner, name, value):
    setattr(owner, name, value)


def swap(owner, name, value, kept={}):
    """The value of a fault for a while, and with None the array that was there before."""
    if value is not None:
        kept[owner, name] = getattr(owner, name)
    setattr(owner, name, kept.pop((owner, name)) if value is None else value)


# What a study may do to a robot in the middle of a run, one after the other. The kernel goes on and must follow.
CHANGES = dict(
    zero_for_a_while=lambda r: swap(r.servo.sensor, "zero", r.servo.sensor.zero - .003),
    limits_for_a_while=lambda r: swap(r.servo, "qmax", r.servo.qmax - .2),
    zero_back=lambda r: swap(r.servo.sensor, "zero", None),
    limits_back=lambda r: swap(r.servo, "qmax", None),
    zero_replaced=lambda r: put(r.servo.sensor, "zero", r.servo.sensor.zero + .002),
    zero_edited=lambda r: r.servo.sensor.zero.__setitem__(2, .004),
    play_edited=lambda r: r.servo.play.__setitem__(slice(1, 4), .01),
    play_one_number=lambda r: put(r.servo, "play", .003),
    limits_replaced=lambda r: put(r.servo, "qmax", r.servo.qmax - np.linspace(0., .3, 12)),
    limits_edited=lambda r: r.servo.qmin.__setitem__(4, r.servo.last[4] + .01),
    command_edited=lambda r: r.servo.cmd.__setitem__(1, r.servo.cmd[1] + .02),
    command_replaced=lambda r: put(r.servo, "cmd", r.servo.cmd - .001),
    held_target=lambda r: put(r.servo, "wrist_target", r.servo.wrist_target + .01),
    weak_joint=lambda r: put(r.servo, "kp", r.servo.kp * .7),
    slow_joint=lambda r: r.servo.max_speed.__imul__(.5),
    other_gravity=lambda r: mock.patch.object(instruments, "gravity", lambda d, enc: np.linspace(-9., 9., 12) + enc).start(),
    effort_limit=lambda r: put(r.servo, "limit", r.servo.limit * .01),
    peaks_cleared=lambda r: (r.servo.peak.fill(0.), put(r.servo, "samples", 0), put(r.servo, "actual_limit", -1.)),
    wrist_gain=lambda r: r.wrist.drive.kp.__imul__(.5),
    wrist_zero=lambda r: put(r.wrist.drive, "offset", r.wrist.drive.offset - .003),
    wrist_reading=lambda r: r.wrist.drive.poll.q.__iadd__(.001),
    jaw_duty=lambda r: put(readers(r)[0].loop, "command", .4),
    jaw_goal=lambda r: put(readers(r)[1].loop, "demand", readers(r)[1].loop.demand + .1),
    jaw_spring=lambda r: put(readers(r)[1].loop, "law", series.SPRINGS["firm"]),
    jaw_motor=lambda r: put(readers(r)[0], "plant", dataclasses.replace(readers(r)[0].plant, friction=.4)),
    jaw_peaks=lambda r: readers(r)[0].out.update(peak_N=0., force_at_s=None, samples=3),
    guide_spring=lambda r: r.guides.parts[0][3].update(spring=9000.),
    guide_peaks=lambda r: (r.guides.parts[0][4].update(peak_mm=0., stop_s=None), r.guides.depth.update(mm=0.)),
    events_cleared=lambda r: (r.mon.events.clear(), r.mon.consecutive.clear()),
    wrench_cleared=lambda r: (put(r.mon, "max_moment", 0.), put(r.mon, "max_force", 0.), put(r.mon, "static", 1.), put(r.mon, "slip", 0.)),
    wheel_loads=lambda r: r.mon.loads.__imul__(.2),
    geom_groups=lambda r: (r.mon.ground.discard(r.m.geom("caster").id), r.mon.robot.discard(r.m.geom("apalm").id)),
    chassis=lambda r: put(r.servo, "d", dataclasses.replace(r.servo.d, track=.5, wheel_radius=.09)),
    odometry=lambda r: (put(r.servo.sensor, "base_home", .01), r.servo.sensor.scale.__imul__(1.01)),
    link=lambda r: (put(r.servo, "loss", .5), put(r.servo, "delay", 1)))


def wrapped(owner, name, before):
    f = getattr(owner, name)

    def g(*a, **k):
        before(*a, **k)
        return f(*a, **k)
    return g


def push(v):
    v.qfrc_applied[0] = 30.


# Changes of the code itself: the Python stepper has to take over at once.
PATCHES = dict(
    live_drive=lambda r: put(r.wrist.drive, "update", wrapped(r.wrist.drive, "update", lambda i: r.servo.wrist_target.__iadd__(1e-5))),
    live_servo=lambda r: put(r.servo, "sense", wrapped(r.servo, "sense", lambda: r.servo.rms.__iadd__(1.))),
    live_sensor=lambda r: put(r.servo.sensor, "gap", lambda: np.full(4, .01)),
    the_class=lambda r: mock.patch.object(series.Regulator, "duty", lambda self, theta: .3).start(),
    the_module=lambda r: mock.patch.object(wrist_drive, "levels", lambda x, step: x).start(),
    the_physics=lambda r: mock.patch.object(mj, "mj_step", wrapped(mj, "mj_step", lambda m, v: push(v))).start(),
    another_state=lambda r: put(r, "v", copy.copy(r.v)),
    another_motor=lambda r: put(readers(r)[0], "plant", pendulum.M6),
    another_shape=lambda r: put(r.servo, "play", np.zeros((2, 12))))


@unittest.skipIf(kernel.library()[2], kernel.library()[2])
class ChangeDuringRun(unittest.TestCase):
    """The same change at the same moment on both steppers, between two ticks or by an observer in the middle of one."""

    def run_with(self, make, changes, middle, ticks=0):
        trace, r = check.Trace(), robot(make)
        todo = {10 + 4 * k: change for k, change in enumerate(changes)}
        kept = []                                   # arrays that an observer keeps without a copy
        r.observers = (trace, lambda robot, *_: kept.append([getattr(o, n) for o, names in (
            (robot.servo, "raw cmd last peak speed rms max_err err_sq wrist_target limit qmax"), (robot.wrist.drive, "goal raw kp"),
            (robot.wrist.drive.poll, "skew frame q"), (robot.servo.sensor, "zero")) for n in names.split()])) + ((lambda robot, t, *_: todo.get(robot.i // robot.count, lambda r: None)(robot),) if middle else ())
        r.connect()
        r.enable()
        rng, q0 = np.random.default_rng(3), r.servo.last.copy()
        try:
            for k in range(ticks or 4 * len(changes) + 16):
                if not middle and k in todo:
                    todo[k](r)
                q = q0 + .02 * np.sin(.2 * k) + .002 * rng.normal(size=12)
                r.step(api.Command(t=0., q=dict(a=q[:6], b=q[6:]), jaw={t: api.Grip(.05, 12. if k > 30 else None) for t in "ab"}, base=(.05, .1), phase="x"))
            return trace.rows, inside(r), r.stepper.name, kept
        finally:
            mock.patch.stopall()

    def test_the_kernel_follows(self):
        for middle in (False, True):
            a, b = (self.run_with(make, list(CHANGES.values()), middle) for make in (sim.PythonStepper, kernel.CStepper))
            first = next((k for k, (x, y) in enumerate(zip(a[0], b[0])) if x != y), None)
            self.assertIsNone(first, f"differs from tick {first}, changes at 10 + 4 k: {list(CHANGES)}")
            self.assertEqual(check.differences(a[1], b[1])[:10], [])
            self.assertEqual(b[2], "c")
            self.assertTrue(all(np.array_equal(x, y) for m, n in zip(a[3], b[3]) for x, y in zip(m, n)))

    def test_python_takes_over(self):
        for name, change in PATCHES.items():
            for middle in (False, True) if name in ("live_drive", "the_class") else (False,):
                with self.subTest(name, middle=middle):
                    if name == "another_shape":     # neither stepper can go on, and the kernel must not hide it
                        errors = []
                        for make in (sim.PythonStepper, kernel.CStepper):
                            with self.assertRaises((IndexError, ValueError)) as caught:
                                self.run_with(make, [change], middle)
                            errors.append((type(caught.exception), str(caught.exception)))
                        self.assertEqual(*errors)
                        continue
                    a, b = (self.run_with(make, [change], middle) for make in (sim.PythonStepper, kernel.CStepper))
                    self.assertEqual(a[0], b[0])
                    self.assertEqual(check.differences(a[1], b[1])[:10], [])
                    self.assertRegex(b[2], "^python from step 201: " if middle else "^python from step 200: ")

    def test_fatal_error_of_mujoco_comes_with_its_message(self):
        """MuJoCo ends the process on such an error unless the caller takes it."""
        texts, still = [], api.Command(t=0., q=dict(a=np.zeros(6), b=np.zeros(6)), jaw={t: api.Grip(.05, None) for t in "ab"}, base=(0., 0.), phase="x")
        for make in (sim.PythonStepper, kernel.CStepper):
            r = robot(make)
            r.connect()
            r.enable()
            r.step(still)
            good, flags, r.m.opt.integrator = r.m.opt.integrator, r.m.opt.disableflags, 99
            with self.assertRaises(mj.FatalError) as caught:
                r.step(still)
            texts.append(str(caught.exception))
            self.assertEqual((r.m.opt.disableflags, r.v.pstack), (flags, 0))
            r.m.opt.integrator = good               # the process lives on, and so do the model and the next robot
            mj.mj_step(r.m, r.v)
        self.assertEqual(texts, ["mj_step: invalid integrator"] * 2)

    def test_an_edit_that_nobody_would_see_raises(self):
        r = robot(kernel.CStepper)
        for x in (r.servo.ids, r.servo.q, r.wrist.drive.angle, r.servo.kp):
            with self.assertRaises(ValueError):
                x[0] = 1
        r.stepper.leave("for the test")
        r.servo.kp[0] = 1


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
        known = {getattr(f, "__code__", f) for _, f, _, _ in kernel.reference().rows() + kernel.gravity().rows()}
        self.assertGreater(len(called), 30)
        self.assertEqual([n for f, n in called.items() if f not in known and not n.startswith("<")], [])

    @unittest.skipIf(kernel.library()[2], kernel.library()[2])
    def test_python_servo_shows_in_the_name(self):
        prog, _ = check.prepare(CASE)
        prog.c = dict(prog.c, mode="M")             # the mechanical reference has a servo without sensors
        r = sim.G7Robot(prog.c, prog, stepper=kernel.CStepper)
        self.assertNotIn("drive", vars(r.servo))
        self.assertEqual(r.stepper.name, "python: no servo with sensors")

    def test_missing_library_selects_python(self):
        with mock.patch.object(kernel, "library", lambda: (None, None, "kernel not built, run native/build.sh")):
            self.assertEqual(robot(kernel.CStepper).stepper.name, "python: kernel not built, run native/build.sh")

    def test_check_sees_small_differences(self):
        a = dict(x=[1., 0., math.nan], y=dict(k=1))
        self.assertEqual(check.differences(a, copy.deepcopy(a)), [])
        for b in (dict(x=[1. + 2**-52, 0., math.nan], y=dict(k=1)), dict(x=[1., -0., math.nan], y=dict(k=1)),
                  dict(x=[1., 0., math.nan], y=dict(k=1.)), dict(x=[1., 0.], y=dict(k=1)), dict(y=dict(k=1), x=[1., 0., math.nan])):
            self.assertEqual(len(check.differences(a, b)), 1)


class PackedPairs(unittest.TestCase):
    def test_one_bad_pair_and_a_dead_job(self):
        job = dict(pairs=[dict(task="mug", condition="base", index=k) for k in (0, 1, 2)])

        def both(p):
            if p["index"] == 1:
                raise mj.FatalError("no room")
            return dict(p, same=True, stepper="c")
        with tempfile.TemporaryDirectory() as tmp, mock.patch.dict(os.environ, SIMQ_OUT=tmp), mock.patch.object(check, "both", both):
            pairs = check.pack(job)["pairs"]
            self.assertEqual(parts.kept(tmp), pairs)
        self.assertEqual([r["same"] for r in pairs], [True, False, True])
        self.assertIn("no room", pairs[1]["error"])
        line = dict(status="error", params=job, record=None, error="died: signal SIGSEGV")
        self.assertEqual([x["status"] for x in check.single([dict(status="done", params=job, record=dict(pairs=pairs)), dict(line, parts=pairs[:2]), line])],
                         ["done", "error", "done", "done", "error", "error", "error"])


if __name__ == "__main__":
    unittest.main()
