"""The closed-loop player: a planned program and parts that watch the readings.

Program time and robot time are two clocks. A part may let the program wait (phases that start with "+") or
take it back to the start of the grip. ``plant.attempts.Robot`` scores by the same two rules.
"""
from dataclasses import replace

import numpy as np

from rig import api, play


SETUP, CHECK = 1., .001         # s of robot time that a search takes during the run: once, and per collision check
                                # (90,000 checks of a full plan take 75 s on this laptop)
SILENT = .1                     # s without a number from a load cell that the program needs
LONGEST = 150.                  # s, the most that a robot may stand still to think before it starts. The scorer has the same bound (plant/attempts.py, LIMIT)
COMPILED, PAIR = .00025, .002   # s per check with rig/planner.c (0.07 to 0.22 ms on this laptop), and for two hands on a dish or bin (1.7 ms)
TWO, BUILD = .0004, 1.          # s per check for two hands with rig.planner.pair, and per question, for each builds its room and fits the hands anew (measured in all: 5 to 9 s of CPU
                                # where 11 to 22 s are booked, study of 27 December 2026)


def search_s(checks, how, item, asked=1):
    """Seconds of robot time that a search before the start takes. ``how``: what rig.planner.accelerate or pair said. ``asked``: number of questions, which cost only two hands something."""
    if how == "c: two hands":
        return round(SETUP + BUILD * asked + checks * TWO, 2)
    return round(SETUP + checks * (PAIR if item in ("bowl", "plate", "bin") else COMPILED if how == "c" else CHECK), 2)


def together_s(calls, how, item, cores):
    """The same for questions that a computer with so many free cores answers side by side: ``calls`` are the checks of each, in the order in which they are asked. The answer is still that of the first
    question that has one, so the robot waits for all before it, and the plan is the same."""
    free, last = [0.] * cores, 0.
    for n in calls:
        k = free.index(min(free))
        free[k] += search_s(n, how, item) - SETUP
        last = max(last, free[k])
    return round(SETUP + last, 2)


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


class Cells:
    """The feedback inside some programs (a dish that lands, a brush that is pressed) reads the load cell at every tick, and rig/play.py can't go on without a number. A cell that
    gives none for SILENT seconds ends the run with its reason; until then the last number stands. Programs without such a feedback don't ask it here."""

    def __init__(self, prog):
        self.hands = "".join(sorted({k for s in prog.segments for k in s.grip})) if getattr(prog, "feedback", None) else ""
        self.last, self.since = {}, None

    def __call__(self, reading):
        if not self.hands:
            return reading
        good = {k: f is not None and np.isfinite(f) for k, f in reading.wrist_N.items()}
        self.last.update({k: reading.wrist_N[k] for k in good if good[k]})
        if all(good.values()):
            self.since = None
            return reading
        lost = "".join(k for k in good if not good[k] and k in self.hands)
        self.since = None if not lost else reading.t if self.since is None else self.since
        if lost and reading.t - self.since >= SILENT - 1e-9:
            said = f"the load cell of hand {lost} gives" if len(lost) == 1 else "the load cells of both hands give"
            raise api.Stopped("internal", f"{said} no value, and this program sets down or presses by it")
        return replace(reading, wrist_N={k: f if good[k] else self.last.get(k, 0.) for k, f in reading.wrist_N.items()})


class Playback(play.HookPlayer):
    """What every option off means for a program with such a feedback: rig.play.HookPlayer, and an honest stop when the cell says nothing."""

    def __init__(self, prog, spec, kin):
        super().__init__(prog, spec, kin)
        self.cells = Cells(self.prog)

    def step(self, reading):
        return super().step(self.cells(reading))


class Think(Part):
    """Stand still at the start for as long as the planner says it needed: ``prog.notes["think_s"]``. The usual planner says nothing."""

    def __init__(self, ctl):
        super().__init__(ctl)
        self.s = ctl.prog.notes["think_s"]
        ctl.log["think"] = dict(on=True)

    def before(self, name):
        if self.s:
            self.ctl.plain = play.HookPlayer.step(self.ctl, self.ctl.reading)
            self.ctl.k = 0
            n, self.s = round(self.s / self.ctl.step_s), 0.
            for _ in range(n):
                yield self.ctl.wait("Think")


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
        self.left = 0.                              # s to the end of the segment that is running
        self.attempt = 1
        self.redo = False                           # repeating the way in: the scorer's clock waits
        self.arms = next(s.grip for s in self.prog.segments if s.name == "Grip")
        self.cells = Cells(self.prog)
        self.loop = self._run()

    def step(self, reading):
        self.reading = self.cells(reading)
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
                    n = self.n
                    yield from part.before(seg.name)
                    self.spent(type(part).__name__.lower(), self.n - n)
                    if self.segment() is not seg:
                        break
                if self.segment() is not seg:       # a part took the program back
                    entered = None
                    continue
            u = (self.k * self.step_s - seg.t0) / (seg.t1 - seg.t0)
            self.plain = play.HookPlayer.step(self, self.reading)
            self.left = seg.t1 - self.k * self.step_s
            for part in self.parts:
                part.during(seg.name, u)
            self.redo &= seg.name != "Grip"
            self.spent("retry", self.redo)
            yield self.send(replace(self.plain, phase="+" + seg.name) if self.redo else self.plain)

    def spent(self, part, ticks):
        """Seconds beyond the program, by the part that asked for them. The simulated robot counts on its own (plant/attempts.py)."""
        if ticks:
            self.log[part]["extra_s"] = round(self.log[part].get("extra_s", 0.) + ticks * self.step_s, 3)

    def wait(self, label, closed=False):
        """The last planned command again, with the trims of now. The program clock stands still."""
        c = self.plain
        jaw = c.jaw if closed else {k: api.Grip(g.open_m) for k, g in c.jaw.items()}
        return self.send(replace(c, phase="+" + label, jaw=jaw, base=c.base and (c.base[0], 0.)))

    def think(self, label, checks):
        """Generator: stand still for as long as a search of so many collision checks takes. Returns the seconds."""
        seconds = SETUP + CHECK * checks
        for _ in range(round(seconds / self.step_s)):
            yield self.wait(label)
        return seconds

    def glide(self, label, goals, speed=.08):
        """Generator: move the trims to ``goals`` {tag: (x, y, z, heading)} from rest to rest."""
        start = {k: self.trim[k].copy() for k in goals}
        far = max(np.linalg.norm(goals[k][:3] - start[k][:3]) + .1 * abs(goals[k][3] - start[k][3]) for k in goals)
        n = max(20, round(far / speed / self.step_s))
        for i in range(1, n + 1):
            u = i / n
            for k in goals:
                self.trim[k][:] = start[k] + (goals[k] - start[k]) * u ** 3 * (10 - 15 * u + 6 * u * u)
            yield self.wait(label)

    def swing(self, label, tag, goal, use=.40):
        """Generator: move one arm to joint goals at a fraction of its joint speeds, while the program waits."""
        start, goal = self.plain.q[tag], np.asarray(goal, dtype=float)
        speed = np.array([j.max_speed for j in self.spec.arms[tag]])
        n = max(20, round(1.875 * float(np.max(np.abs(goal - start) / speed)) / use / self.step_s))
        for i in range(1, n + 1):
            u = i / n
            q = start + (goal - start) * u ** 3 * (10 - 15 * u + 6 * u * u)
            self.plain = replace(self.plain, q={**self.plain.q, tag: q})
            yield self.wait(label)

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
