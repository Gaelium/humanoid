"""Where the time of one run goes: per 0.25 ms step, per 5 ms tick, and outside the loop.

    python -m simq smoke --entry rig.timing:one --params '{"task":"mug","cell":"item","block":"homesone","index":..,"condition":"base"}'

Timers wrap the live objects of one robot, so the physics and the result are those of an ordinary run.
Names with a dot are part of the entry before them. Give "stepper": "c" to time the compiled one.
"""
import time

import mujoco as mj

from . import check, g7

now = time.perf_counter_ns


class Clock:
    def __init__(self):
        self.cells = {}

    def wrap(self, owner, name, label):
        if owner is None or not hasattr(owner, name):
            return
        f, cell = getattr(owner, name), self.cells.setdefault(label, [0, 0])

        def timed(*a, **k):
            t = now()
            try:
                return f(*a, **k)
            finally:
                cell[0] += now() - t
                cell[1] += 1
        setattr(owner, name, timed)


class TimedStepper(g7.PythonStepper):
    """PythonStepper.block with a timer round each of its five calls."""
    def __init__(self, robot):
        super().__init__(robot)
        self.ns = [0] * 5
        self.steps = self.ncon = self.nefc = 0

    def block(self, i, n):
        r, ns = self.r, self.ns
        for j in range(i, i + n):
            a = now(); r.guides.before()
            b = now(); r.wrist.drive.update(j)
            c = now(); mj.mj_step(r.m, r.v)
            d = now(); r.wrist.sample()
            e = now(); r.guides.observe(j * r.dt)
            f = now()
            for k, x in enumerate((b - a, c - b, d - c, e - d, f - e)):
                ns[k] += x
        self.steps += n
        self.ncon += n * r.v.ncon
        self.nefc += n * r.v.nefc


def one(p):
    stepper = TimedStepper
    if p.get("stepper") == "c":
        from .kernel import CStepper as stepper
    t = time.perf_counter()
    prog, setup = check.prepare(p)
    plan_s = time.perf_counter() - t
    if prog is None:
        return dict(p, refused=True, plan_s=round(plan_s, 3))
    clock = Clock()

    def touch(robot, player):
        mon = robot.mon
        clock.wrap(player, "step", "player.step")
        clock.wrap(robot, "step", "robot.step")
        clock.wrap(robot.stepper, "block", "block")
        clock.wrap(robot.servo, "drive", "servo.drive")
        clock.wrap(mon, "sample", "monitor")
        if stepper is TimedStepper:                 # the kernel does these itself, and would hand over to Python
            clock.wrap(mon.servo, "sense", "monitor.sense")
            clock.wrap(mon.clearance, "observe", "monitor.clearance")
            clock.wrap(mon, "support_loads", "monitor.support_loads")
        clock.wrap(robot.task, "sample", "task")
        clock.wrap(robot, "_read", "readings")

    t = time.perf_counter()
    robot, row, loop = check.execute(prog, setup, stepper, touch=touch)
    whole = time.perf_counter() - t
    ticks, steps = robot.i // robot.count, robot.i
    out = dict(p, stepper=robot.stepper.name, steps=steps, sim_time_s=steps * robot.dt, plan_s=round(plan_s, 3), loop_s=round(loop, 3),
               build_and_score_s=round(whole - loop, 3), passed=int(row["outcome"] == "pass"),
               tick_us={k: round(v[0] / 1000 / ticks, 2) for k, v in clock.cells.items() if v[1]})
    s = robot.stepper
    if isinstance(s, TimedStepper):
        names = ("guides.before", "wrist.update", "mj_step", "wrist.sample", "guides.observe")
        out.update(step_us={k: round(x / 1000 / steps, 3) for k, x in zip(names, s.ns)}, mean_contacts=round(s.ncon / steps, 2),
                   mean_rows=round(s.nefc / steps, 2), mj_step_share=round(s.ns[2] / 1e9 / loop, 4))
    return out
