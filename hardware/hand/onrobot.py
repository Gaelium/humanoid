"""The hands of this folder on every simulated robot made inside installed(): variants by name, jaw drive, closing and toe friction.

A file of its own because it changes the simulator (rig/g7.py). sprung.py, which a controller may load, must not import it.
"""
import contextlib
from dataclasses import replace

import numpy as np

from fable import hardware
from rig import g7
from robot import home_room, series

from . import mjcf, params as P


@contextlib.contextmanager
def installed():
    """Variants by name in fable.hardware, their jaw drive, and the friction of the toes on every simulated robot that is made
    inside. A robot without one of these hands is not changed. Everything is put back at the end."""
    kept, mobile, step, start = dict(hardware.VARIANTS), home_room.mobile, g7.G7Robot.step, g7.G7Robot.__init__
    ours = mjcf.variants()

    def drive(c, plan):
        if c.get("variant") in ours:
            c = dict(c, series=dict(c["series"], **dict(mjcf.DRIVE, force=min(mjcf.FORCE, c["series"].get("force", mjcf.FORCE)))))
        return mobile(c, plan)

    def make(self, c, *args, **options):
        # Stays until the next robot is made: both steppers read it while they run.
        series.EFFICIENCY = P.EFFICIENCY / (P.drive_loss() if c.get("variant") in ours else 1.)
        start(self, c, *args, **options)
        self.toe_lock, self.closing, self.opening = mjcf.Lock(self.m), {t: mjcf.Closing() for t in "ab"}, mjcf.Opening()
        joints = [[self.m.joint(t + k).qposadr[0] for k in "lr"] for t in "ab"]
        self.s_gap = lambda: np.rint(self.v.qpos[joints].sum(1) * 2e4) * 5e-5

    def tick(self, command):
        if self.c.get("variant") in ours:
            jaw, gap = dict(command.jaw), .5 * self.s_gap()
            for n, tag in enumerate("ab"):
                force = jaw[tag].force_N
                if force is None or force <= 0.:
                    self.closing[tag] = mjcf.Closing()
                else:
                    jaw[tag] = replace(jaw[tag], force_N=self.closing[tag](gap[n], force))
            asked = jaw["a"].open_m             # the simulator takes the opening of both hands from here
            wide = 2. * self.opening(.5 * asked, [gap[n] for n, tag in enumerate("ab") if jaw[tag].force_N is None])
            command = replace(command, jaw={t: replace(g, open_m=g.open_m + wide - asked) for t, g in jaw.items()})
        out = step(self, command)
        self.toe_lock(self.m, self.v)
        return out

    mjcf.Lock.active += 1
    try:
        hardware.VARIANTS.update(ours)
        home_room.mobile, g7.G7Robot.step, g7.G7Robot.__init__ = drive, tick, make
        with mjcf.losses(False):
            yield
    finally:
        mjcf.Lock.active -= 1
        home_room.mobile, g7.G7Robot.step, g7.G7Robot.__init__ = mobile, step, start
        hardware.VARIANTS.clear()
        hardware.VARIANTS.update(kept)
