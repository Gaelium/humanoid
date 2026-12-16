"""Measure a prefix of the unedited Fable executor. Frozen source and aliases via cx.frozen.

Observe forces after mj_step as in reactions.Trace. Record the inputs immediately
before mj_step, AFTER the inherited intermittent wrist write. Replay never sees
the estimator, planner, controller, contact monitor or success gate.
"""
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from robot.home import state_hash
from robot.ledger import canonical

from . import closure, reactions, study
from .step_clock import GRIDS_NS, END_MS, T0_MS
from .step_metrics import observations
from .tape import Tape

MASK = mj.mjtState.mjSTATE_INTEGRATION


class Complete(Exception):
    """Only raised after the final solver step, strictly before lift."""


def state(m, v):
    a = np.empty(mj.mj_stateSize(m, MASK))
    mj.mj_getState(m, v, a, MASK)
    if not np.isfinite(a).all():
        raise ValueError("Invalid integration state")
    return a


def checksum(values):
    return study.digest(np.asarray(values, dtype="<f8").tobytes())


def normalize(xml, grid):
    setting = f'timestep="{grid.dt}"'
    if xml.count(setting) != 1:
        raise ValueError("Unexpected timestep attribute")
    return xml.replace(setting, 'timestep="0.00025"')


def channel(task):
    pads = {task.m.geom(name+"pad").id: n for n, name in enumerate(reactions.PAD, 1)}
    mon = task.mon
    if set(pads) != mon.pad or not task.object or set(task.object) & set(task.support):
        raise ValueError("Unexpected force selection")
    return set(task.object), {**dict.fromkeys(task.support, 0), **pads}, dict(mon.pad_alias or {})


def load(m, v, channels, out, wrench):
    article, columns, alias = channels
    for i, (a, b) in enumerate(v.contact.geom):
        if a not in article:
            if b not in article:
                continue
            b = a
        col = columns.get(alias.get(b, b))
        if col is not None:
            mj.mj_contactForce(m, v, i, wrench)
            out[col] += max(0., wrench[0])


def clock_check(m, v, grid):
    if abs(v.time-END_MS*.001) > 1.e-7 or m.opt.timestep != grid.dt:
        raise ValueError("Missed solver deadline")
    return v.warning.number.tolist()


class Prefix:
    fps = 200

    def __init__(self, grid, mode, diameter):
        self.grid, self.mode, self.diameter = grid, mode, diameter
        self.step = self.samples = 0
        self.forces = np.zeros((grid.end, 5))
        self.command = np.zeros((grid.end//grid.stride, 4))
        self.wrench = np.empty(6)
        self.loss = []
        self.tape = Tape()
        self.driver = None

    def attach(self, task):
        self.task = task
        self.channels = channel(task)
        self.mass = task.d["dims"][3]
        self.initial = state_hash(task.v)
        g = self.grid
        m = task.m
        if (task.mon.b.dt != g.dt or task.mon.b.d.rate != self.fps or m.opt.timestep != g.dt
                or task.grip != T0_MS*.001 or task.take != END_MS/1000.
                or m.nmocap or m.nplugin or m.nuserdata):
            raise ValueError("Mismatched grip prefix")
        if g.factor == 1:
            self.inputs = np.empty((g.end-g.grip, m.nu+m.nv))
        create = task.mon.center_recorder

        def watch(metrics):
            self.guide = create(metrics)
            self.readers = {tag: self.guide.audit.tags[tag] for tag in "ab"}
            if any(r.cartridge is not None for r in self.readers.values()):
                raise ValueError("Unrecorded varying stiffness")
            self.schedule = closure.Scheduled(self.mode, self.diameter, list(self.readers.values()))
            return self
        task.mon.center_recorder = watch
        return task

    def before(self):
        if self.step % self.grid.stride == 0:
            servo = self.task.mon.servo
            if servo.total != self.samples+1 or servo.delay != 4:
                raise ValueError("Unexpected outer clock or channel")
            self.loss.append(servo.dropped)
            s = servo.sensor
            self.schedule.tick(self.samples, servo.regulator.force, s.gap(),
                               (s.contacts("a"), s.contacts("b")))
            self.command[self.samples, :2] = self.schedule.command
            self.command[self.samples, 2:] = [r.loop.s.speed for r in self.readers.values()]
        self.guide.before()

    def advance(self, m, v):
        # No external forces, active cartridge, mocap, plugins or user writes.
        # The recorded integration state includes warm starts and actuation state.
        k = self.step - self.grid.grip
        if self.grid.factor == 1 and k >= 0:
            if k == 0:
                self.start = state(m, v)
            if (v.qfrc_applied.any() or v.xfrc_applied.any()
                    or not np.array_equal(v.eq_active, m.eq_active0)):
                raise ValueError("Additional varying replay inputs")
            self.inputs[k, :m.nu] = v.ctrl
            self.inputs[k, m.nu:] = m.dof_frictionloss
        mj.mj_step(m, v)

    def observe(self, t):
        self.guide.observe(t)
        if abs(t-self.step*self.grid.dt) > 1.e-9:
            raise ValueError("Noncontiguous solver clock")
        load(self.task.m, self.task.v, self.channels, self.forces[self.step], self.wrench)
        self.step += 1
        if self.step == self.grid.end:
            raise Complete

    def record(self, task, t, values, phase):
        i = self.samples*self.grid.stride
        if self.step != i+1 or abs(values["load_N"]-self.forces[i, 0]) > 1.e-9:
            raise ValueError("Native support monitor differs")
        if self.samples % 10 == 0:
            self.tape.record(task, t, values, phase)
        self.samples += 1

    def run(self, runner, old):
        ex = runner.execute
        trial = deepcopy(runner.plans["R"][1])
        if (trial.feedback.prog is not trial or trial.feedback.last or
                trial.effort != 6. or trial.gap != .030):
            raise ValueError("Contaminated program")
        # Keep the planned recipe on its native clock. Only physics uses the new grid.
        trial.c = dict(trial.c, mode="A", seed=runner.inputs["seed"])
        settings = dict(trial.c, dt=self.grid.dt)
        task_factory, build, driver = ex.Task, ex.hardware.build, ex.on_path

        def watch_build(*args, **kwargs):
            result = build(*args, **kwargs)
            self.xml = result[3]
            return result

        def path(*args, **kwargs):
            obs = driver(*args, **kwargs)
            self.driver = obs.drive
            return obs

        with (patch.object(ex, "Task", lambda *args: self.attach(task_factory(*args))),
              patch.object(ex.hardware, "build", watch_build), patch.object(ex, "on_path", path),
              patch.object(ex, "mj", SimpleNamespace(mj_step=self.advance))):
            try:
                ex.run(settings, trial, {}, capture=self, film=Prefix.record, world=runner.world)
            except Complete:
                pass
            else:
                raise ValueError("Prefix did not finish")
        program = study.digest(canonical(runner.sight.g7.plain(trial.recipe())).encode())
        norm = study.digest(normalize(self.xml, self.grid).encode())
        if (program != old["path_sha256"] or norm != old["assets_sha256"]
                or self.initial != old["metrics"]["initial_sha256"]):
            raise ValueError("Changed plan, model or start state")
        return self.finish()

    def finish(self):
        g, t = self.grid, self.task
        if self.step != g.end or self.samples*g.stride != g.end:
            raise ValueError("Prefix ended early")
        g.buses(self.driver.poll.note(g.end), self.readers)
        active = self.command[:, :2] > 0.
        if (not np.array_equal(active, np.broadcast_to((np.arange(self.samples) >= 2704)[:, None], active.shape))
                or not np.all(self.command[active[:, 0], :2] == 6.)
                or not np.all(self.command[active[:, 0], 2:] == closure.RATES[self.mode])
                or not np.all(self.command[~active[:, 0], 2:] == closure.NATIVE)):
            raise ValueError("Unexpected jaw assignment or onset")
        full = observations(self.forces, self.mass, g, 0)
        if abs(full["inherited_N"]-t.audit["peak_N"]) > 1.e-9:
            raise ValueError("Inherited monitor mismatch")
        full["phase"] = t.plan.phase(round(full["peak_s"], 7))
        return dict(method="feedback", profile=self.mode, ns=g.ns, prefix=full,
                    grip=observations(self.forces[g.grip:], self.mass, g), acquired_ms=t.acquire*1000.,
                    outer=self.samples, loss_sha256=checksum(self.loss), lost=int(self.loss[-1]),
                    command_sha256=checksum(self.command), final_sha256=checksum(state(t.m, t.v)),
                    warnings=clock_check(t.m, t.v, g), assets_sha256=study.digest(self.xml.encode()),
                    events=sorted(t.mon.events))


def forced(native, grid):
    if native.grid.ns != GRIDS_NS[0]:
        raise ValueError("Replay inputs must use the archived grid")
    m = mj.MjModel.from_xml_string(native.xml)
    m.opt.timestep = grid.dt
    v = mj.MjData(m)
    mj.mj_setState(m, v, native.start, MASK)
    if checksum(state(m, v)) != checksum(native.start):
        raise ValueError("Failed to restore integration state")
    readings = np.zeros((grid.end-grid.grip, 5))
    wrench = np.empty(6)
    for k, values in enumerate(native.inputs):
        v.ctrl[:] = values[:m.nu]
        m.dof_frictionloss[:] = values[m.nu:]
        for j in range(grid.factor):
            mj.mj_step(m, v)
            load(m, v, native.channels, readings[grid.factor*k+j], wrench)
    final = checksum(state(m, v))
    exact = None
    if grid.factor == 1:
        exact = (final == checksum(state(native.task.m, native.task.v)) and
                 np.array_equal(readings, native.forces[native.grid.grip:]))
        if not exact:
            raise ValueError("Native held-input replay diverged")
    return dict(method="forced", ns=grid.ns, profile=native.mode, reference_exact=exact,
                final_sha256=final, warnings=clock_check(m, v, grid),
                grip=observations(readings, native.mass, grid)), readings
