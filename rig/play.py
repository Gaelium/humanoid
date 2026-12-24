"""Plays a planned Fable program through the shared interface, and runs any controller on any robot."""
import copy

import numpy as np

from . import api


class Player:
    """Open-loop playback of ``prog``. Subclasses change the command in ``adjust``; that is where
    feeling for the surface, wrist-camera correction and retries go."""

    def __init__(self, prog, spec, kin=None):
        self.prog, self.spec, self.kin = copy.deepcopy(prog), spec, kin
        self.k = 0
        self.ticks = round(prog.duration / spec.period_s)
        self.step_s = spec.period_s

    def step(self, reading):
        if self.k >= self.ticks:
            return None
        t = round(self.k * self.step_s, 7)
        phase, goals, x, speed, closed = self.prog.at(t)
        c = api.Command(t=t, q={k: np.array(g) for k, g in zip(self.spec.arms, goals)}, base=(x, speed), phase=phase,
                        jaw={k: api.Grip(self.prog.gap, self.prog.effort if k in closed else None) for k in self.spec.arms})
        self.k += 1
        return self.adjust(c, reading)

    def adjust(self, command, reading):
        return command


class HookPlayer(Player):
    """Existing ``plan.feedback`` hooks (dish landing, scrub pressure) fed from readings.

    The hooks were written for raw simulator forces and add their own noise and delay. Here noise and
    delay are already in the reading, so theirs are switched off. They also move a lift. An arm without
    one gets the same change of height from its other joints.
    """

    def __init__(self, prog, spec, kin=None):
        super().__init__(prog, spec, kin)
        self.hook = getattr(self.prog, "feedback", None)
        if self.hook is not None:
            self.hook.prog = self.prog              # the copy, so that grip easing reaches this player
            self.hook.rng = _Silent()
            self.hook.reset = _reset(self.hook)
        self.forces = [np.zeros(3) for _ in spec.arms]
        self.delay = 0

    def adjust(self, c, reading):
        if self.hook is None:
            return c
        roles = {k: [j.role for j in joints] for k, joints in self.spec.arms.items()}
        for n, k in enumerate(roles):
            q = reading.q[k]                        # with level links the hand pitch is one joint
            down = np.sin(q[roles[k].index("wrist_pitch")]) if roles[k][0] == "lift" else -self.kin[k].fk(q)[1][2, 0]
            if down > .5:                           # a hand pointing down: axial cell to vertical force
                self.forces[n][2] = -reading.wrist_N[k] / down
        goals = self.hook(c.t, c.phase, np.stack([c.q[k] for k in roles]), self, self)
        for n, k in enumerate(roles):
            if roles[k][0] != "lift":
                rise, goals[n][0] = goals[n][0] - c.q[k][0], c.q[k][0]
                if rise:
                    goals[n] = self.kin[k].nudge(goals[n], (0., 0., rise))[0]
        c.q = dict(zip(roles, goals))
        c.jaw = {k: api.Grip(g.open_m, None if g.force_N is None else self.prog.effort) for k, g in c.jaw.items()}
        return c


class _Silent:
    def normal(self, *_, **__):
        return 0.

    standard_normal = normal


def _reset(hook):
    original = hook.reset

    def reset():
        original()
        hook.rng = _Silent()
    return reset


def run(robot, controller, stream=None):
    """The one loop. Returns the stop reason; never raises for a stop. Whatever else goes wrong, a mistake in the controller, a full
    disk or Ctrl-C, stops the robot first and is raised again after that."""
    phase = reading = None
    try:
        reading = robot.connect()
        robot.enable()
        while (command := controller.step(reading)) is not None:
            if stream:
                if command.phase != phase:
                    phase = command.phase
                    stream.mark(command.t, phase)
                stream.command(command)
            reading = robot.step(command)
            if stream:
                stream.reading(reading)
        robot.stop("done")
        return "done"
    except api.Stopped as stop:
        robot.stop(stop.reason, stop.detail)
        if stream:
            stream.event(reading.t if reading else 0., "stop", reason=stop.reason, detail=stop.detail, torque_cut=stop.torque_cut)
        return stop.reason
    except BaseException as e:
        robot.stop("owner_key" if isinstance(e, KeyboardInterrupt) else "internal", f"the program broke off: {type(e).__name__}: {e}")
        raise
