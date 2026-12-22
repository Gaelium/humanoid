"""Reproduces results recorded before the shared interface existed. Not a controller to score.

The old feedback hooks (dish landing, scrub pressure) read raw simulator forces and the true link
delay. This player hands them exactly that, so old rows come back bit for bit.
"""
import numpy as np

from fable import execute

from . import api, play


class LegacyPlayer(play.Player):
    robot = None                                    # set by the caller, against every rule of rig.api

    def adjust(self, c, reading):
        hook = getattr(self.prog, "feedback", None)
        if hook is None:
            return c
        if hasattr(hook, "prog"):
            hook.prog = self.prog
        wrist = execute.Wrist(self.robot.mon, self.robot.servo)
        goals = hook(self.robot.i * self.robot.dt, c.phase, np.stack([c.q["a"], c.q["b"]]), wrist, wrist)
        c.q = {"a": goals[0], "b": goals[1]}
        c.jaw = {k: api.Grip(g.open_m, None if g.force_N is None else self.prog.effort) for k, g in c.jaw.items()}
        return c
