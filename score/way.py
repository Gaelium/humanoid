"""How the article came to the place where it ends: carried there, or pushed. One look per tick (5 ms), a record per run (metrics.way), and score/verdict.py judges it.

The judge of the end place alone can be cheated: a cup set down 35 mm beside its goal and pushed there afterwards ends right. A controller chooses the names of its phases and
when it opens the jaws, so none of that is asked here. What counts is where the article was, what it lay on and what touched it.

    pushed_mm   how far the article went sideways after it had been set down: the largest horizontal distance from its place at ``from_s`` until the end of the run. It does not
                matter who moves it, a finger, closed jaws, a hand that still holds it, or another object that was pushed against it. ``push`` says what touched it
    turned_deg  the same for its heading, of cup, mug, bowl and plate. Theirs is the only heading that a gate of robot/home.py asks for
    from_s      when it was set down
                loose articles      the last moment at which it was in the air: more than LOW (3 mm) above the height at which it ends and on nothing but the robot, or LIFTED (10 mm)
                                    above it. One that never was in the air was pushed all the way. So a hand that drags what it has set down, or carries it so low that it
                                    grazes the table, pushes too. 10 mm alone would be wrong: over a shelf with little room above it honest plans carry the article 9 mm high
                scrubber, palmbrush, drawer, cupboard      the task itself moves them along a surface or a rail. For them it is the end of the last hold. A hold of a brush: both
                                    pads of one hand on the handle, the hand sent to close, and its jaws not shut on nothing. Of a drawer or door: a hand that is sent to close
                                    and has one pad on the bar, because hooked fingers may pull. What was never held was pushed all the way
    dragged_mm  loose articles: the way they made low, between the first moment at which they were LIFTED above their first place and from_s. Low is less than LOW from the height of
                their first place, or on something at the height of their last. An article that is lifted for a gate, put down again and pulled over the table makes its way here
    slid_mm     the same from the start of the run, before the first lift too, so with every push that the grip gave it. An article that is pushed
                nearly to its goal and lifted there for a moment made its way here

A run that lacks metrics.way was made before 24 December 2026, 19:00 UTC. Nobody knows then whether the article was pushed (verdict.knows_way).
"""
import base64
from math import atan2, hypot
import zlib

import numpy as np

from . import verdict
from .press import LIFTED, WIPED

OTHER, REST = 16, 32                        # bits of a tick, after two for the pads of hand a on the handle and two for those of b: another part of the robot on the article,
SENT, SHUT = dict(a=64, b=128), (256, 512)  # the article on anything that is no robot; hand a or b sent to close; its jaws shut on nothing
FIST = .005                                 # m between the pads below which jaws hold nothing: no handle is so thin
LOW = .003                                  # m above its support below which an article is not carried but dragged
STEP = 1.                                   # mm: shorter moves are no way, or the trembling of a resting article would add up to one
NOTHING = dict(pushed_mm=0., turned_deg=0., dragged_mm=0., slid_mm=0., from_s=0., push=None)     # a run in which nothing moved
HEADED = ("cup", "mug", "bowl", "plate")


class Way:
    def __init__(self):
        self.robot, self.rows, self.phases = None, [], []

    def _start(self, robot):
        self.robot, task = robot, robot.task
        self.pads = {g: 1 << 2 * n + i for n, pads in enumerate(task.pad) for i, g in enumerate(sorted(pads))}
        self.place = robot.v.geom_xpos[next(iter(task.handle))] if task.furniture else task.item.xpos      # views: they follow the simulation
        self.turn, self.gap = task.item.xmat, np.asarray(robot.servo.gap_q)

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self._start(robot)
        seen, part, mine, own, handle = 0, -1, robot.task.object, robot.mon.robot, robot.task.handle
        for a, b in pairs:
            if a in mine:
                a, b = b, a
            if b in mine and a not in mine:
                if a in own:
                    seen, part = seen | (self.pads.get(a, OTHER) if b in handle else OTHER), a
                else:
                    seen |= REST
        for k in closed:
            seen |= SENT[k]
        w = robot.v.qpos[self.gap].tolist()
        seen |= SHUT[0] * (w[0] + w[1] < FIST) | SHUT[1] * (w[2] + w[3] < FIST)
        if not self.phases or self.phases[-1][1] != phase:
            self.phases.append((len(self.rows), phase))
        r = self.turn
        self.rows.append((t, *self.place.tolist(), atan2(r[3], r[0]), float(r[8]), seen, part))

    def report(self):
        """For metrics.way."""
        if not self.rows:
            return dict(NOTHING)
        task = self.robot.task
        return judge(np.array(self.rows), "rail" if task.furniture else "wiped" if task.k in WIPED else "loose", task.k in HEADED,
                     lambda i: next(p for n, p in reversed(self.phases) if n <= i), lambda g: self.robot.m.geom(int(g)).name)

    def track(self):
        """Every tick, for studies: base64 of zlib of float32 rows (t, x, y, z, heading, cosine of the tilt, bits, robot part on it)."""
        return base64.b64encode(zlib.compress(np.array(self.rows, dtype="<f4").tobytes(), 6)).decode()


def held(bits, kind):
    """Per tick: does a hand hold it, in the sense above?"""
    out = np.zeros(len(bits), bool)
    for n, k in enumerate("ab"):
        pads = bits >> 2 * n & 3
        out |= (bits & SENT[k] > 0) & ((pads > 0) if kind == "rail" else (pads == 3) & (bits & SHUT[n] == 0))
    return out


def after(mask):
    """Index of the tick after the last True, 0 without one."""
    at = np.flatnonzero(mask)
    return min(int(at[-1]) + 1, len(mask) - 1) if len(at) else 0


def path(xy, on):
    """mm along a line of places, over the ticks with ``on``."""
    far, at = 0., None
    for (x, y), here in zip((1e3 * xy).tolist(), on.tolist()):
        if not here:
            at = None
        elif at is None:
            at = x, y
        elif (d := hypot(x - at[0], y - at[1])) >= STEP:
            far, at = far + d, (x, y)
    return far


def judge(rows, kind, headed, phase=lambda i: "", name=str):
    """The record from the ticks. ``rows``: as in ``track``. ``kind``: loose, wiped or rail."""
    t, xy, z, bits = rows[:, 0], rows[:, 1:3], rows[:, 3], rows[:, 6].astype(int)
    hold = held(bits, kind)
    i = after((z >= z[-1] + LIFTED) | (z >= z[-1] + LOW) & (bits & REST == 0)) if kind == "loose" else after(hold)
    d = 1e3 * np.hypot(*(xy[i:] - xy[i]).T)
    turned = np.abs(np.degrees(np.unwrap(rows[i:, 4]) - rows[i, 4])) if headed else np.zeros(len(d))
    out = dict(pushed_mm=round(float(d.max()), 2), turned_deg=round(float(turned.max()), 1), dragged_mm=0., slid_mm=0., from_s=round(float(t[i]), 3), push=None)
    if kind == "loose":
        near = (np.abs(z - z[0]) < LOW) | (bits & REST > 0) & (np.abs(z - z[-1]) < LOW)      # one that is carried 1 mm above the table hasn't been lifted either
        up = np.flatnonzero(z >= z[0] + LIFTED)
        up = min(int(up[0]), i) if len(up) else i
        out.update(dragged_mm=round(path(xy[up:i], near[up:i]), 1), slid_mm=round(path(xy, near), 1))
    over = np.flatnonzero((d > verdict.PUSH_MM) | (turned > verdict.TURN_DEG))
    if len(over):                               # what was on it when it went too far, or last before that
        n = i + int(over[0])
        by = np.flatnonzero(rows[i:n + 1, 7] >= 0)
        out["push"] = dict(t=round(float(t[n]), 3), phase=phase(n), part=name(rows[i + by[-1], 7]) if len(by) else None, held=bool(hold[n]))
    return out
