"""Run a planned whole-body program in the unchanged benchmark dynamics and scorer.

This mirrors ``robot.home.solve``. The physical model, monitors, gates, jaw
drive, wrist drive audit, delay and sensor models are the inherited objects.
Only the reference (joint goals instead of fixed-branch hand poses) differs.
"""
import mujoco as mj
import numpy as np

from robot import home_room, instruments
from robot.home import Task, state_hash
from robot.ledger import digest
from robot.monitor import Monitor
from robot.wrist_load import on_path

from . import hardware, servo as joint_servo


class Wrist:
    """Everything a run-time feedback hook may read: the two wrist force sensors (live views of
    the simulator's sensor data, to which the hook applies its own noise, quantisation, filter
    and delay) and the link delay of the servo in control ticks. The monitor, the servo and the
    simulation state are deliberately not reachable from here."""
    __slots__ = ("forces", "delay")

    def __init__(self, mon, servo):
        self.forces = mon.forces
        self.delay = getattr(servo, "delay", 0)


def run(c, plan, row, capture=None, film=None, world=None):
    """Execute ``plan`` for settings ``c`` (mode M or E). Fills ``row`` like the inherited solver.

    ``world`` (mode A only, used by ``fable.sight``) is the true room when the program was
    planned in an estimated room ``c["room"]``: dynamics and scorer use ``world``, and parking
    is scored at the requested stop, exactly as ``robot.home.solve(..., world=world)`` does.
    Without ``world`` nothing changes."""
    if c["mode"] not in ("M", "E") and not (c["mode"] == "A" and world is not None):
        raise ValueError("Known-scene execution only")
    b, m, v, xml, _ = hardware.build(c if world is None else dict(c, room=world), plan)
    row["assets_sha256"] = digest(xml.encode())
    if not plan.check["feasible"]:
        row.update(outcome="fail", metrics={"program": plan.check}, events=["reference"],
                   event_s={"reference": 0.}, cause="reference")
        return None
    servo = joint_servo.loop(b, m, v, c)
    servo.reach = min(1., plan.reach)
    mon = Monitor(b, m, v, servo)
    task = Task(mon, c["room"] if world is None else world, plan)
    if world is not None:
        # Score placement in the physical world; track docking at the requested stop.
        task.offset = c["room"]["drive"]
    metrics = {"program": plan.check, "initial_sha256": state_hash(v)}
    guides = mon.center_recorder(metrics)
    dt = b.dt
    sample = round(.005 / dt)
    steps = round(plan.duration / dt)
    wrist = on_path(servo, c, steps, plan.phase)
    opened = plan.gap * .5
    frames = 0
    phase, closed = plan.segments[0].name, ""
    wrists = Wrist(mon, servo)
    for i in range(steps):
        t = i * dt
        if t + 1e-7 >= servo.next:
            phase, goals, x, vel, closed = plan.at(round(t, 7))
            if getattr(plan, "feedback", None) is not None:
                # Optional sensor-based trim of the joint goals (absent on ordinary programs).
                # The hook receives the wrist sensors only, in both of its sensor arguments.
                goals = plan.feedback(t, phase, goals, wrists, wrists)
            forces = tuple(-plan.effort if s in closed else None for s in "aabb")
            servo.drive(goals, x, vel, close=instruments.Jaws(opened, force=forces))
        guides.before()
        wrist.drive.update(i)
        mj.mj_step(m, v)
        wrist.sample()
        guides.observe(t)
        if i % sample:
            continue
        if v.time < t or not np.isfinite(v.qpos).all():
            row.update(outcome="fail", metrics={"instability_s": t}, events=["solver"],
                       event_s={"solver": t}, cause="simulation")
            return None
        pairs = mon.sample(t, sample * dt, task.allowed)
        values = task.sample(t, sample * dt, phase, closed, pairs)
        if capture and t + 1e-7 >= frames / capture.fps:
            film(capture, task, t, values, phase)
            frames += 1
    metrics.update(task.result(), final_sha256=state_hash(v))
    if task.audit is not None:
        metrics["support_audit"] = task.audit
    mon.events.update(task.failures)
    if getattr(servo, "stale", False):
        mon.flag("timeout", True)
    wrist.finish(metrics, mon)
    mon.finish(row, metrics)
    return task
