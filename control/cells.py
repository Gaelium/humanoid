"""A load cell that breaks during a run: notice it, and stop before a hand presses without knowing how hard.

The hand feels for the table by its load cell, gives way by it while the jaws close, and sets down by it. When the cell breaks, those parts either took the last jump for the table or
pressed as if nothing were there (what is left of the check of 26 December 2026, plant/candidate.py). This part stands around the controller, looks at every reading before the
controller does and changes no command as long as it finds nothing. So a run with sound cells is the same to the last bit with it and without it. It finds

  silent   no number for ``silent`` s
  dead     one and the same number for ``same`` s, 0 N or any other. A live cell never repeats itself for longer than 0.02 s
  noisy    jumps from value to value that no arm makes, over ``window`` s. While the hand feels, ``quiet`` is the limit, otherwise ``rough``
  poor     the part that grips or sets down (control/gentle.py) says itself that it can't use its tare. Before, it went on without
  touch    a touch that was none. The hand hears of the table 50 ms late, so on a real one the force goes on rising after it was told to stop, and it is gone when the hand has risen
  lag      whatever the cell says: the lift of a hand that grips or sets down stays so far behind its goal that the hand must be pressing

A cell counts only as long as something in this program still uses it: up to the end of the search for the table, of the grip or of the set-down, for each hand by itself. After that a
broken cell changes nothing and is only written down. A hand that is level when it sets down does not go by its cell but by the loads of its motors.

What the arm does then depends on where it is. A hand that feels goes straight up to where that descent began. On the way in and in the grip the jaws open and the arms go back the way
they came, command by command: straight out along the hand, as the first version did, drove the arm into a wall cabinet with 145 to 150 N in 8 of 8 runs (known block 20, p3i-break1).
While something is set down, the arms go back a little in the same way and keep it. Everywhere else, for example with the article in the air, they stand still. Then the run ends with
the reason. It is lost, and the article may still be in the hand.

All limits are seconds and newtons, never numbers of readings. The most that sound cells showed in 131 delivered runs (p3g-honest01 and p3i-kept, simulated) stands beside each. The
same readings at 20 and 40 ms per cycle stopped 0 and 1 of the 131 (python -m plant.cells play).
"""
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from rig import api

UP = ("Place", "Land")          # phases in which a held article may stand on something
FEELING = "the hand feels for the table by it"
FEELS = ("+feel", "+Back", "+Probe", "+Edge")       # first words of the phases in which a hand looks for the table


@dataclass(frozen=True)
class Settings:
    silent: float = .1          # s without a number
    same: float = .06           # s with the same number
    window: float = .2          # s over which the jumps are judged. It takes the middle one of them, so half of all values have to be wild: one blow is none
    least: int = 16             # values that they are judged from at least. A slower robot needs longer for them: with 8, at 40 ms per cycle, the grip of a dish looked like noise
    rough: float = 1.8          # N, the middle one of the jumps: |a - 2b + c| of three values in a row. White noise of 1 N gives 1.65. The most in good runs was 1.1. Here and below, good runs:
                                # 340 delivered ones of dev150 (91 of p3g-honest01, 40 of p3i-kept, 209 of p3i-sound1), their readings played again with these rules at 5 ms per cycle
    quiet: float = .6           # N, the same while the hand goes down to feel. A false touch needs less noise than a wrong set-down. The most in good runs was 0.23. On the way up
                                # and between two descents ``rough`` holds: a quick arm shows 0.6 N there at 20 ms per cycle (known 46)
    grew: float = 2.            # N that a real touch shows at least within ``after`` s. The weakest of 282 in good runs showed 3.0
    after: float = .1           # s
    apart: float = .15          # s after the begin of a descent, and after its touch, from which on the jumps are judged from new values alone
    gone: float = 1.            # N that may be left of it, the middle one of the values within ``clear``. The most in good runs was 0.4
    clear: tuple = (.25, .65)   # s after the touch in which the hand is in the air again. With the mean of (.25, .35) 5 of 214 good runs were stopped for nothing (p3i-sound1): after a touch
                                # beside the article the hand is raised by 14 mm in 0.13 s, and for 0.1 s its own mass pulled with 2 N more or less than its weight
    lag: float = .002           # m that the lift may stay above all its goals of the last ``late`` s, while the hand grips or sets down. 23 N/mm. The most in good runs was 0.7 mm
    late: float = .1            # s
    long: float = .1            # s that it has to last
    back: tuple = (.02, .04)    # m and m/s, out of the grip, as far and as fast as control/gentle.py leaves
    rise: tuple = (.003, .02)   # m, at least, and m/s, up from the table while feeling
    near: float = .5            # s after a descent for which the hand may still be close to the table
    lift: tuple = (.003, .01)   # m and m/s, back with the article
    open: float = .15           # s for which the jaws open before the hands go back
    rest: float = .3            # s of standing still before the run ends


class Cell:
    """What one load cell said lately."""

    def __init__(self, s):
        self.s = s
        self.heard = self.last = self.since = None      # s of the last number, the number, and since when it is the same
        self.values = deque()                           # (s, N), only those that differ from the one before
        self.most = dict(quiet=0., rough=0.)            # N, the largest jump by each limit, for the record
        self.begin = None                               # s from which on the jumps are judged afresh: a touch is a real jump, at 40 ms per cycle several of them

    def __call__(self, t, f, feels):
        """-> None, or what is wrong with it in plain words"""
        s = self.s
        if self.begin is not None and t >= self.begin:
            self.values.clear()
            self.begin = None
        feels = feels and self.begin is None
        self.heard = t if self.heard is None else self.heard
        if f is None or not np.isfinite(f):
            return "gives no value" if t - self.heard >= s.silent - 1e-9 else None
        self.heard = t
        if f != self.last:
            self.last, self.since = f, t
            self.values.append((t, f))
            while len(self.values) > s.least and self.values[0][0] < t - s.window:
                self.values.popleft()
        elif t - self.since >= s.same - 1e-9:
            return "is dead, it says 0 N all the time" if f == 0. else f"is stuck, it has said {f:.2f} N and nothing else for {t - self.since:.2f} s"
        if len(self.values) >= s.least and t - self.values[0][0] >= .8 * s.window:
            x = np.array([v for _, v in self.values])
            jump = float(np.median(np.abs(x[2:] - 2. * x[1:-1] + x[:-2])))
            by = "quiet" if feels else "rough"
            self.most[by] = max(self.most[by], jump)
            if jump > getattr(s, by):
                return f"is too noisy, it jumps by {jump:.1f} N from one value to the next"


class Touch:
    """One descent that looks for the table: was what ended it a touch?"""

    def __init__(self, s, t):
        self.s, self.begin, self.end = s, t, None
        self.tare, self.last, self.most, self.left = [], None, -np.inf, []
        self.found = None                               # (N that it rose to, N that were left of it), for the record

    def __call__(self, t, f, feels):
        """``feels``: does the hand still go down? -> None, or what is wrong"""
        s = self.s
        if f is None or not np.isfinite(f):
            return None
        if feels:
            if .1 <= t - self.begin < .32:              # control.feel.Settings.tare
                self.tare.append(f)
            self.last = f
            return None
        if self.end is None:
            self.end = t
            if len(self.tare) < 3 or self.last - np.mean(self.tare) < .5:
                self.tare = []                          # it met nothing, or gave up before
        if not self.tare:
            return None
        zero, late = float(np.mean(self.tare)), t - self.end
        if late <= s.after:
            self.most = max(self.most, self.last - zero, f - zero)
        elif self.most < s.grew:
            return f"showed a touch that was none, the force never rose above {self.most:.1f} N"
        if s.clear[0] <= late <= s.clear[1]:
            self.left.append(f - zero)
        elif late > s.clear[1]:
            return self.rest()

    def rest(self):
        """What was left of the touch: when the hand has risen, or when its next descent begins before that. -> None, or what is wrong"""
        if self.end is None or not self.tare:
            return None
        left, self.tare = float(np.median(self.left)) if len(self.left) >= 5 else None, []       # with fewer, at 40 ms per cycle, the next swing of the arm looked like a rest of 1.8 N
        self.found = round(float(self.most), 2), None if left is None else round(left, 2)
        if left is not None and abs(left) > self.s.gone:
            return f"showed a touch that was none, {left:+.1f} N are left although the hand has risen"


def uses(ctl):
    """{hand: [(number of the last segment of the program in which something goes by its load cell, what goes by it), ...]}, the earliest first"""
    segs, out = ctl.prog.segments, {}
    names = [x.name for x in segs]

    def until(tags, name, text):
        if name in names:
            for k in tags:
                out.setdefault(k, []).append((len(names) - 1 - names[::-1].index(name), text))
    before = names[names.index("Release") - 1] if "Release" in names[1:] else names[-1]
    for part in getattr(ctl, "parts", ()):
        kind = type(part).__name__
        if kind == "Edge":
            until({x["tag"] for x in part.places}, part.at.name, FEELING)
        elif kind == "Feel" and part.active:
            until([part.probe["tag"] if part.probe else part.tag], "Enter" if part.probe else part.at, FEELING)
        elif kind == "Gentle":
            if part.s.stop:
                until(ctl.arms, "Enter", "it tells when the hand runs into something")
            if part.grips:
                until(ctl.arms, "Grip", "the hand gives way by it while the jaws close")
            down = [k for k in part.placing if ctl.spec.wrist_force and points_down(ctl, k)]
            until(down, before, "the hand sets down by it")
    if getattr(ctl.prog, "feedback", None):
        until({k for x in segs for k in x.grip}, before, "the hand sets down or presses by it")
    return {k: sorted(x) for k, x in out.items()}


def points_down(ctl, k):
    """Does this hand set down by its cell? As control/gentle.py decides it, at the end of "Place"."""
    from .gentle import DOWN
    q = next(x.q1 for x in ctl.prog.segments if x.name == "Place")["ab".index(k)]
    return -ctl.kin[k].fk(q)[1][2, 0] >= DOWN


class Checked:
    """A controller with this part around it."""

    def __init__(self, ctl, spec, kin, settings=Settings()):
        self.ctl, self.spec, self.kin, self.s = ctl, spec, kin, settings
        self.on = bool(spec.wrist_force)
        self.uses = uses(ctl) if self.on else {}
        self.until = {k: x[-1][0] for k, x in self.uses.items()}
        self.cells = {k: Cell(settings) for k in self.until}
        self.touches, self.goals, self.behind = {}, deque(), {}
        self.sets = {k for x in getattr(ctl, "parts", ()) if type(x).__name__ == "Gentle" and (x.grips or x.lands) for k in {*ctl.arms, *x.placing}}      # hands whose lift is watched
        self.last, self.leaving, self.felt = None, None, []
        names = [x.name for x in ctl.prog.segments]
        self.into = names[names.index("Grip") - 1] if "Grip" in names[1:] else None       # the way in
        self.came, self.fell = [], None             # the commands of the way in or of the set-down so far; the last descent: (s of its last command, {hand: (highest, lowest)})
        self.note = dict(on=bool(self.until), why=None if self.until else "nothing in this program goes by a load cell" if self.on else "this robot has no load cells",
                         until={k: ctl.prog.segments[n].name for k, n in self.until.items()})

    @property
    def log(self):
        """In the note: the largest jumps by hand, and per touch what it rose to and what was left, so that a list says how far from the limits sound cells stay."""
        return {**(getattr(self.ctl, "log", None) or {}), "cells": dict(self.note, touches=self.felt, jumps_N={k: {n: round(x, 2) for n, x in c.most.items()} for k, c in self.cells.items()})}

    def step(self, reading):
        if self.leaving is None and self.last is not None:
            found = self.look(reading)
            if found:
                self.note.update(stopped=found[1], t=round(reading.t, 4), phase=self.last.phase)
                self.leaving = self.leave(found[1])
        if self.leaving is not None:
            return next(self.leaving)
        c = self.ctl.step(reading)
        if c is not None:
            self.remember(reading.t, c)
            self.last = c
            self.goals.append((reading.t, {k: self.lift(c.q[k], k) for k in self.sets}))
        return c

    def lift(self, q, k):
        return float(q[0]) if self.spec.arms[k][0].role == "lift" else 0.

    def height(self, q, k):
        return float(self.kin[k].fk(q)[0][2])

    def remember(self, t, c):
        """What a retreat needs: the way that the arms came, and how deep a feeling hand went."""
        if c.phase in (self.into, "Place"):
            if self.came and self.came[-1].phase != c.phase:
                self.came = []
            self.came.append(replace(c, q=dict(c.q)))
        elif c.phase.startswith("+feel"):
            z = {k: self.height(q, k) for k, q in c.q.items()}
            old = self.fell[1] if self.fell and self.last.phase == c.phase else {k: (x, x) for k, x in z.items()}
            self.fell = t, {k: (max(old[k][0], x), min(old[k][1], x)) for k, x in z.items()}

    def look(self, r):
        """-> None or (hand, reason)"""
        phase, first = self.last.phase, self.last.phase.split(" ")[0]
        segs = self.ctl.prog.segments
        here = self.ctl.prog.index(round(max(0, min(self.ctl.k, self.ctl.ticks) - 1) * self.ctl.step_s, 7))
        if not r.fresh:
            for k, cell in self.cells.items():
                if cell.heard is not None and here <= self.until[k] and r.t - cell.heard >= self.s.silent - 1e-9:
                    return k, f"the load cell of hand {k} gives no new value, and {self.what(k, here, first)}"
            return None
        for k, cell in self.cells.items():
            f, going = r.wrist_N[k], first == "+feel"
            touch, said = self.touches.get(k), None
            if going and (touch is None or touch.end is not None):
                old, touch = touch, Touch(self.s, r.t)
                said = old and old.rest()
                self.felt += [old.found] if old and old.found else []
                self.touches[k], cell.begin = touch, r.t + self.s.apart
            wrong = cell(r.t, f, going)
            said = (touch(r.t, f, going) if touch else None) or said
            if touch and touch.end == r.t:
                cell.begin = r.t + self.s.apart
            if touch and touch.found:
                self.felt.append(touch.found)
                touch.found = None
            if here > self.until[k]:
                if wrong:
                    self.note.setdefault("unused", {}).setdefault(k, f"{wrong}, from {r.t:.2f} s on")
                continue
            if wrong:
                return k, f"the load cell of hand {k} {wrong}, and {self.what(k, here, first)}"
            if said:
                return k, f"the load cell of hand {k} {said}"
        bad = ((getattr(self.ctl, "log", None) or {}).get("gentle") or {}).get("bad") or {}
        for k, text in bad.items():
            if text.startswith("load cell") and here <= self.until.get(k, -1):
                return k, f"hand {k} can't {'set down' if segs[here].name in UP else 'grip'} by its {text}"
        return self.presses(r, segs[here].name)

    def what(self, k, here, first):
        """What goes by this cell now or next, in words."""
        still = [text for n, text in self.uses[k] if n >= here]
        return FEELING if first in FEELS and FEELING in still else next((x for x in still if x != FEELING), FEELING)

    def presses(self, r, name):
        """The lift of a hand that grips or sets down, against all goals that it had in the last ``late`` s."""
        while len(self.goals) > 1 and self.goals[1][0] <= r.t - r.age - self.s.late:
            self.goals.popleft()
        if name not in ("Grip", *UP) or self.last.phase[:1] == "+":
            self.behind = {}
            return None
        for k in self.sets:
            above = self.lift(r.q[k], k) - max(g[k] for _, g in self.goals)
            self.note["behind_mm"] = round(max(self.note.get("behind_mm", 0.), 1e3 * above), 2)
            if above <= self.s.lag:
                self.behind.pop(k, None)
            elif r.t - self.behind.setdefault(k, r.t) >= self.s.long - 1e-9:
                f = r.wrist_N[k]
                return k, f"hand {k} presses: its lift stays {1e3 * above:.1f} mm above its goal, whatever the load cell says"

    def path(self):
        """[(m that the fastest hand has gone, joint goals, place of the base)] from the last command back along the way that the arms came."""
        out, at = [], {k: self.kin[k].fk(q)[0] for k, q in self.last.q.items()}
        far = 0.
        for c in [self.last, *reversed(self.came)]:
            here = {k: self.kin[k].fk(q)[0] for k, q in c.q.items()}
            far += max(float(np.linalg.norm(here[k] - at[k])) for k in at)
            at = here
            if not out or far > out[-1][0]:
                out.append((far, c.q, c.base and c.base[0]))
        return out

    def leave(self, why):
        """Generator: the commands that take the hands off, and then the end of the run."""
        ctl, s, last, t0 = self.ctl, self.s, self.last, self.goals[-1][0]
        dt, waits, feels = ctl.step_s, last.phase[:1] == "+", last.phase.split(" ")[0] in FEELS
        label, way, up, jaw, late, far, speed = last.phase, None, {}, last.jaw, 0., 0., 1.
        if feels:
            label = "+Edge" if last.phase in ("+Edge", "+feel edge") else "+Back off"
            if self.fell and t0 - self.fell[0] < s.near:
                goal = {k: max(top, low + s.rise[0]) - self.height(last.q[k], k) for k, (top, low) in self.fell[1].items() if top - low > 1e-5}
                up, speed = {k: x for k, x in goal.items() if x > 0.}, s.rise[1]
                far = max(up.values(), default=0.)
        elif last.phase in (self.into, "Grip"):
            holds = any(g.force_N is not None for g in last.jaw.values())
            way, (far, speed), late = self.path(), s.back, s.open * holds
            jaw = {k: g if g.force_N is None else api.Grip(ctl.prog.gap) for k, g in last.jaw.items()}
        elif last.phase in UP:
            way, (far, speed) = self.path(), s.lift
        if way:
            far = min(far, way[-1][0])
        for n in range(1, round((late + far / speed + s.rest) / dt) + 1):
            if not waits:                               # the program's clock goes on for the names of its phases alone, so that the record stays in step
                if ctl.k >= ctl.ticks:
                    break
                label = ctl.prog.at(round(ctl.k * dt, 7))[0]
                ctl.k += 1
            gone, q, x = min(far, max(0., n * dt - late) * speed), dict(last.q), last.base and last.base[0]
            for k, most in up.items():
                new, ok = ctl.kin[k].nudge(last.q[k], (0., 0., min(gone, most)))
                q[k] = new if ok else last.q[k]
            if way and gone > 0.:
                i = next(i for i, w in enumerate(way) if w[0] >= gone - 1e-12)
                (a, qa, xa), (b, qb, xb) = way[i - 1], way[i]
                u = (gone - a) / (b - a)
                q = {k: qa[k] + u * (qb[k] - qa[k]) for k in q}
                x = xa and xa + u * (xb - xa)
            yield replace(last, t=round(last.t + n * dt, 7), phase=label, q=q, jaw=jaw, base=last.base and (x, 0.))
        raise api.Stopped("internal", why)
