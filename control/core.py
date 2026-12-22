"""The closed-loop player: a planned program and parts that watch the readings.

Program time and robot time are two clocks. A part may let the program wait (phases that start with "+") or
take it back to the start of the grip. ``control.sim.Robot`` scores by the same two rules.
"""
from dataclasses import replace

import numpy as np

from rig import api, play


class Part:
    """One behaviour that can be switched on alone."""

    def __init__(self, ctl):
        self.ctl = ctl

    def before(self, name):
        """Generator of extra commands, run when the program is about to enter segment ``name``."""
        return
        yield

    def during(self, name, u):
        """Called at each program tick, ``u`` from 0 to 1 within the segment. May change the trims."""


class Controller(play.HookPlayer):
    """Trims are kept until a part changes them, so a correction found before the grasp holds to the end.

    trim[tag]   x, y, z (m) and heading (rad) added to the planned TCP, in the start frame of the base
    shift[tag]  offset of the TCP in the frame of the hand, m: another grasp of the same article
    """

    def __init__(self, prog, spec, kin):
        super().__init__(prog, spec, kin)
        self.parts = []
        self.trim = {k: np.zeros(4) for k in spec.arms}
        self.shift = {k: np.zeros(3) for k in spec.arms}
        self.good = {k: (np.zeros(4), np.zeros(3)) for k in spec.arms}
        self.log = {}
        self.n = 0
        self.reading = self.plain = None
        self.arms = next(s.grip for s in self.prog.segments if s.name == "Grip")
        self.loop = self._run()

    def step(self, reading):
        self.reading = reading
        return next(self.loop, None)

    def segment(self):
        return self.prog.segments[self.prog.index(round(self.k * self.step_s, 7))]

    def back_to(self, name):
        self.k = round(next(s.t0 for s in self.prog.segments if s.name == name) / self.step_s)

    def _run(self):
        entered = None
        while self.k < self.ticks:
            seg = self.segment()
            if seg is not entered:
                entered = seg
                for part in self.parts:
                    yield from part.before(seg.name)
                    if self.segment() is not seg:
                        break
                if self.segment() is not seg:       # a part took the program back
                    entered = None
                    continue
            u = (self.k * self.step_s - seg.t0) / (seg.t1 - seg.t0)
            self.plain = play.HookPlayer.step(self, self.reading)
            for part in self.parts:
                part.during(seg.name, u)
            yield self.send(self.plain)

    def wait(self, label, closed=False):
        """The last planned command again, with the trims of now. The program clock stands still."""
        c = self.plain
        jaw = c.jaw if closed else {k: api.Grip(g.open_m) for k, g in c.jaw.items()}
        return self.send(replace(c, phase="+" + label, jaw=jaw, base=c.base and (c.base[0], 0.)))

    def send(self, c):
        q = {}
        for k in c.q:
            q[k], ok = self.moved(k, c.q[k], self.trim[k], self.shift[k])
            if ok:
                self.good[k] = self.trim[k].copy(), self.shift[k].copy()
            else:                                   # out of reach: stay with the last trim that was not
                q[k], _ = self.moved(k, c.q[k], *self.good[k])
        t = round(self.n * self.step_s, 7)
        self.n += 1
        return replace(c, t=t, q=q)

    def moved(self, tag, q, d, s):
        if not (d.any() or s.any()):
            return q, True
        if not (d[3] or s.any()):
            return self.kin[tag].nudge(q, d[:3])
        p, R = self.kin[tag].fk(q)
        a, b = np.cos(d[3]), np.sin(d[3])
        goal, ok, _ = self.kin[tag].ik(p + d[:3] + R @ s, np.array([[a, -b, 0.], [b, a, 0.], [0., 0., 1.]]) @ R, q)
        return (goal, True) if ok else (q, False)

    def height(self, tag, q):
        return float(self.kin[tag].fk(q)[0][2])
