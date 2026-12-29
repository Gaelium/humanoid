"""Set things down without pressing: off the rim of a dish at the grasp, slowly onto the support at the end, and giving way upward to a push.

Where presses above 10 N came from in the runs of p3d-steps (study_gentle/, batch gentle-diag01 and traces of single runs)
  rim     the hands on a dish lean 25 degrees, so a finger that closes also sinks. With the hand 7 to 10 mm too far out the inner tip comes down on top of the rim instead
          of behind it and is wedged there while ``centre`` pulls the hand in. The arm is stiff, about 22 N/mm: 25 to 50 N for a second
  place   the article hangs a millimetre lower in the hand than planned, or arrives at 5 mm/s: the arm drives it into the support until the jaws open
  open    it hangs a millimetre higher, falls when the jaws open and is hit by a finger that still touches it
  slip    it slipped down in the hand on the way and meets the support centimetres early, at 70 mm/s
  enter   the hand is beside its plan and comes down on the article itself: 166 to 327 N on a mug

What this part does
  aside   a hand on a dish that is pushed up by ``rim`` while its jaws close opens them a little, moves towards the other hand by what the opening says is missing, and
          closes again. Within the phase "Grip", no extra time
  close   two hands close with a share ``soft`` of the squeeze until their fingers stand still: a bin was knocked on the table with 14 N
  grip    every hand gives way upward while the jaws close, by at most ``rise``
  place   the article arrives ``hover`` above the planned place, sinks at ``creep`` until the support carries ``touch`` of it, waits there, and gives way upward
          if the force grows, also while the jaws open. It needs the segment "Land" that the planner switch ``land`` puts before "Release" (score/controllers.py)
  clear   hands that let go of a dish rise a little once the jaws are off its wall: a finger that opens at 25 degrees also sinks, and reached the table
  guard   a hand that runs into something on the way in stops, backs off along its own axis and ends the run

The upward force comes from the load cell where the hand points down. Where it is level the cell looks along the table: there the lag of the lift behind its command
tells while the article sinks, and the loads of the wrist joints during the grip. All are tared just before, so weight and drift don't count.
Height corrections stay to the end of the run, as those of feel do: the article hangs as much lower in the hand as the hand has risen.
"""
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from fable.program import Segment
from rig import api

from . import feel
from .core import Part

DOWN = .5                       # share of the approach axis that points down from which on the cell is used
STILL = 12                      # equal readings in a row that no live cell gives
OWN = ("bowl", "plate")         # these programs land by a feedback of their own (fable.skills_bimanual.Landing)
SKIP = ("drawer", "cupboard", "scrubber", "palmbrush")      # nothing is set down, or the program presses on purpose and regulates that itself


@dataclass(frozen=True)
class Settings:
    grip: bool = True
    place: bool = True
    gain: float = .0006         # m/s per N of push above ``free``. The arm has 22 N/mm and the readings are 50 ms late: twice this begins to swing
    free: float = 1.            # N that a hand may push without giving way
    blind: float = 3.           # the same where only the wrist motors tell: their friction hides so much
    fast: float = .012          # m/s, fastest way up
    rise: float = .002          # m, most that a hand gives way while the jaws close. The dish then hangs as much lower in the hand: at 4.5 mm two of four slipped out
    rim: float = 2.2            # N of push from a dish at which a hand counts as standing on its rim. One finger on the inside of the wall gives 1 with the weak squeeze
    quick: float = .020         # m/s, sideways off the rim
    open: float = .002          # m that the jaws open for it
    over: float = .003          # m that it goes further than the fingers were from their planned opening
    reach: tuple = (.004, .014) # m, least and most of one step aside
    wall: float = .016          # m, jaw opening on the wall of a dish, about
    soft: float = .3            # share of the squeeze with which two hands close until their fingers stand still, then it grows in 0.2 s. 0: all of it from the start
    ease: float = 2.            # N, squeeze to which a dish is eased once its support is felt, instead of the 4.5 of its program: it knocked on the table when let go
    noisy: float = .6           # N, scatter of the tare above which a reading is not used. A good cell has 0.15
    hover: float = .0015        # m above the planned place at the end of "Place"
    depth: float = .0012        # m below it where the search for the support ends
    creep: float = .0015        # m/s. A mug that lands flat gives 13 N at 7 mm/s and 10 N at 2.5
    sink: float = .006          # m/s, the same for a dish that came down on one side
    touch: float = 1.           # N of push on the support, beyond the weight in the hand, at which it counts as found
    late: float = .05           # s from a touch to the answer, about. The hand goes back by what it sank in that time, at ``jerk``
    jerk: float = .04           # m/s
    back: float = .003          # m, most that a hand gives way upward from where the support was found
    stiff: float = 23e3         # N/m of the lift, whose lag behind its command is the quicker sign where the hand is level. A figure of this robot
    hit: float = 3.             # the same further up, where the hand still moves fast: a mug that slipped down in the hand meets the table 3 cm early
    margin: float = 2.          # N that this sign must be stronger where the cell works too
    near: float = .010          # m above the planned place from which on a push is the support
    air: float = .003           # m above it down to which the lag of the lift in free air is learned
    tare: float = .20           # s
    slow: float = .13           # s, ``late`` where only the lag tells
    far: float = .008           # m, ``hover`` of a hand that was handed the article: what one hand feels at the grasp says nothing of the other, and they were 8 mm apart
    deep: float = .003          # m, ``depth`` of such a hand. It takes the same time, so it sinks faster
    clear: float = .002         # m that the hands rise after letting go of a dish, at 8 mm/s
    off: float = .006           # m that the jaws must have opened before that
    stop: float = 15.           # N against a hand on its way in at which it stops. The next reading must say so too. 0: no guard
    leave: tuple = (.02, .04)   # m and m/s, how it backs off
    trace: bool = False         # keep what the part saw and did in the log, every fourth tick of the set-down


def land(prog, seconds):
    """Put a pause named "Land" of so many seconds before the release of a planned program. The scorer's windows come from the program and move with it.
    -> was it put in?"""
    names = [s.name for s in prog.segments]
    if prog.c["room"]["item"] in (*OWN, *SKIP) or "Land" in names or "Release" not in names or names[names.index("Release") - 1] != "Place":
        return False
    i = names.index("Release")
    last = prog.segments[i - 1]
    seg = Segment("Land", last.grip, last.q1.copy(), last.q1.copy(), {}, last.base1, last.base1)
    seg.t0, seg.t1 = last.t1, round(last.t1 + seconds, 2)
    late = seg.t1 - seg.t0
    for s in prog.segments[i:]:
        s.t0, s.t1 = round(s.t0 + late, 5), round(s.t1 + late, 5)
    prog.segments.insert(i, seg)
    prog.path.t[:] = [prog.path.t[0], *(s.t1 for s in prog.segments)]
    prog.finish()
    return True


class Up:
    """Upward force on one hand since the tare, N."""

    def __init__(self, ctl, tag, q):
        self.ctl, self.tag = ctl, tag
        self.source = "axial" if ctl.spec.wrist_force and -ctl.kin[tag].fk(q)[1][2, 0] >= DOWN else "load" if any(j.reports_load for j in ctl.spec.arms[tag]) else None
        self.force = feel.Force(self.source, ctl.spec, ctl.kin, tag) if self.source else None
        if self.source == "load":
            self.force.aim(np.array(q, dtype=float))
        self.tare, self.zero, self.now, self.why = [], None, 0., None
        self.raw, self.same = None, 0               # readings of the cell that repeated the one before, in a row

    def read(self):
        """The newest force, or None: a lost reading, or a cell that says nothing."""
        r = self.ctl.reading
        if not (self.force and r.fresh) or self.source == "axial" and r.wrist_N[self.tag] is None:
            return None
        f = self.force(r)
        return f if np.isfinite(f) else None

    def rest(self):
        self.tare.append(self.read())

    def start(self, noisy=np.inf):
        """The tare, or None with the reason in ``why``. Called for the first time when the tare is over."""
        if self.zero is None and self.why is None:
            good = [f for f in self.tare if f is not None]
            self.why = "nothing to read" if len(good) < 5 else "it does not move" if self.source == "axial" and np.ptp(good) < 1e-3 else \
                f"noise, {np.std(good):.1f} N" if np.std(good) > noisy else None
            if self.why is None:
                self.zero = float(np.mean(good))
        return self.zero

    def __call__(self):
        """The newest force since the tare, or the last one again. 0 without a tare that can be used, and once the cell has stopped moving."""
        f = self.read()
        if self.zero is not None and f is not None:
            self.now = f - self.zero
            if self.source == "axial":
                raw = self.ctl.reading.wrist_N[self.tag]
                self.raw, self.same = raw, self.same + 1 if raw == self.raw else 0
                if self.same >= STILL:
                    self.zero, self.now, self.why = None, 0., "it does not move"
        return self.now

    @property
    def old(self):
        """This value was there before. A live cell gives each twice (100 Hz), one that has just died gives the last one for ever: nothing new is concluded from it."""
        return self.source == "axial" and self.zero is not None and self.same > 0


class Lag:
    """How far the lift stays above what it was sent, times its stiffness, N. The wrist motors of a level hand hide 5 N in their friction; the friction of the
    lift is as large but has one sign while the hand sinks without a stop. What the lag is in free air at each speed is learned on the way down."""

    LATE = .018                 # s from a command to the motor, about. What is wrong with it goes into the slope
    SLOW = .004                 # m/s, slowest speed that is learned from

    def __init__(self, ctl, tag, stiff, turns=False):
        """``turns``: the hand turns while it goes down (control/upward.py), so the lag of its pitch would pass for one of the lift. Then only the lift's own joint is looked at, and only while
        the hand sinks at one speed after that: what the lag is in the first moments there counts as free air."""
        self.ctl, self.tag, self.stiff, self.turns = ctl, tag, stiff, turns
        self.sent, self.free, self.line, self.now = deque(maxlen=16), [], None, 0.

    def __call__(self, level, air):
        """``level``: the height commanded in this tick. ``air``: nothing can be touched yet, so this reading is one to learn from. None: it says nothing."""
        r = self.ctl.reading
        height = (lambda q: q[0]) if self.turns else lambda q: self.ctl.height(self.tag, q)
        if self.turns:
            plan = self.ctl.plain.q[self.tag]
            level += plan[0] - self.ctl.height(self.tag, plan)
        if r.fresh and len(self.sent) > 1:
            at = r.t - r.age - self.LATE
            late = [x for x in self.sent if x[0] <= at + 1e-6][-2:]
            if len(late) == 2:
                here, speed = height(r.q[self.tag]) - late[1][1], (late[0][1] - late[1][1]) / (late[1][0] - late[0][0])
                if self.turns:
                    if air:
                        self.free.append(here)
                    elif air is not None and len(self.free) >= 10:
                        self.now = self.stiff * (here - float(np.mean(self.free)))
                elif air and speed > self.SLOW:
                    self.free.append((here, speed))
                elif not air and len(self.free) >= 10:
                    if self.line is None:
                        self.line = np.polyfit(*np.array(self.free)[:, ::-1].T, 1)
                    self.now = self.stiff * (here - float(np.polyval(self.line, speed)))
        self.sent.append((r.t, level))
        return self.now


class Gentle(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s, prog = settings, ctl.prog
        segs, item = prog.segments, prog.c["room"]["item"]
        names = [s.name for s in segs]
        placing = next((s.grip for s in segs if s.name == "Place"), "")
        self.dish = item in OWN and len(ctl.arms) == 2
        self.lands = settings.place and item not in SKIP and bool(placing) and (self.dish or item not in OWN)
        self.grips = settings.grip and item not in SKIP
        self.placing = placing if self.lands else ""
        self.free = {k: next(a.name for a, b in zip(segs, segs[1:]) if k in b.grip) for k in self.placing}      # the last segment in which this hand is empty
        self.carry = segs[names.index("Place") - 1] if self.lands else None
        end = next((s.q1 for s in segs if s.name == "Place"), None)
        self.put = {k: ctl.height(k, end["ab".index(k)]) for k in self.placing}
        self.turns = "down_deg" in prog.notes and any(s.name == "Place" and abs(s.q1["ab".index(k)][4] - s.q0["ab".index(k)][4]) > .002 for s in segs for k in self.placing)
        if self.turns:                          # only programs of control/upward.py. The height of a hand differs by 2 mm or so between two places, so it looks for the support that much deeper
            low = bool((prog.notes.get("edge") or {}).get("places"))    # but only if it has felt for the height: what is under the wrist has a few millimetres, and an unfelt error can eat them
            self.s = settings = replace(settings, hover=.001, depth=.0024, creep=.0022) if low else replace(settings, depth=0.)
        self.hand, self.lag, self.risen, self.weight, self.gaps, self.squeeze = {}, {}, {}, {}, {}, {}
        self.extra, self.found, self.level, self.top, self.home, self.past = {k: 0. for k in self.placing}, 0, {}, {}, {}, {}
        self.way, self.on_rim, self.apart, self.caught = {}, {}, {}, not self.dish
        self.opened, self.raised, self.ahead, self.struck, self.back = {}, {}, {k: [] for k in ctl.arms}, {}, None
        self.still = 0
        self.pause = next((s.t1 - s.t0 for s in segs if s.name == "Land"), 0.)
        self.depth, self.creep = settings.depth, settings.creep
        if settings.place and settings.ease and hasattr(ctl.hook, "SOFT"):
            ctl.hook.SOFT = settings.ease
        self.hover = settings.hover if self.lands and not self.dish and "Land" in names else 0.
        why = None if self.grips or self.lands else "nothing is set down here" if item in SKIP else "switched off"
        self.log = ctl.log["gentle"] = dict(on=why is None, why=why, land=self.hover > 0., source={}, bad={}, risen_mm={}, aside_mm={}, push_N={}, weight_N={}, felt_mm={}, place_mm={},
                                            place_N={}, **(dict(seen=[]) if settings.trace else {}))

    def sensor(self, k, name, ready=False):
        """The force on hand ``k`` since the rest named ``name``. ``ready``: that rest is over."""
        if (k, name) not in self.hand:
            self.hand[k, name] = Up(self.ctl, k, self.ctl.plain.q[k])
            self.log["source"][k] = self.hand[k, name].source
        up = self.hand[k, name]
        if ready and up.start(self.s.noisy if up.source == "axial" else np.inf) is None and up.source:
            self.log["bad"][k] = f"{'load cell' if up.source == 'axial' else 'motor loads'}: {up.why}"
        return up

    def during(self, name, u):
        ctl, s = self.ctl, self.s
        ending = ctl.left <= s.tare
        if s.stop and name == "Enter" and self.guard():
            return
        if self.dish and self.lands and s.clear and name in ("Release", "Withdraw"):
            self.rise(name, u)
        if self.grips and name in ("Enter", "Grip"):
            for k in ctl.arms:
                if name == "Grip":
                    self.give(k)
                elif ending:
                    self.sensor(k, "grip").rest()
        if s.soft and len(ctl.arms) == 2 and name == "Grip":
            self.close(u)
        for k in self.placing:
            if name == self.free[k] and ending:
                self.sensor(k, "empty").rest()
            elif ctl.segment() is self.carry and ending:
                self.sensor(k, "place").rest()
        if self.placing and name in ("Place", "Land", "Release"):
            self.lower(name, u)

    def guard(self):
        """The cell looks along the hand, so this works for level hands too. The program stands still from the first reading above ``stop``. -> does it stand still now?"""
        ctl, s = self.ctl, self.s
        if self.back is None:
            for k in ctl.arms:
                f, tare = ctl.reading.wrist_N[k], self.ahead[k]
                if not ctl.reading.fresh or f is None or not np.isfinite(f):
                    continue
                if len(tare) < round(.15 / ctl.step_s):
                    tare.append(f)
                else:
                    n, last = self.struck.get(k, (0, None))
                    f -= float(np.mean(tare))
                    self.struck[k] = (n + (f != last) if f > s.stop else 0, f)
            hit = max(self.struck, key=lambda k: self.struck[k], default=None)
            if hit is None or not self.struck[hit][0]:
                self.still = 0
                return False
            self.still += 1
            if self.struck[hit][0] >= 2 or self.still * ctl.step_s > .1:        # or the cell broke in the collision
                self.back = [hit, self.struck[hit][1], s.leave[0]]
        else:
            k, f, left = self.back
            step = min(left, s.leave[1] * ctl.step_s)
            ctl.trim[k][:3] -= step * ctl.kin[k].fk(ctl.plain.q[k])[1][:, 0]
            self.back[2] -= step
            if left <= 1e-6:
                self.log["struck_N"] = round(f, 1)
                raise api.Stopped("internal", f"hand {k} ran into something on the way in, {f:.0f} N")
        ctl.k -= 1
        ctl.plain = replace(ctl.plain, phase="+Halt", base=ctl.plain.base and (ctl.plain.base[0], 0.))
        return True

    def rise(self, name, u):
        """Off the table with a finger that sinks while it opens. Back to the planned way during the retreat."""
        for k in self.placing:
            gap, old = self.ctl.reading.jaw[k], self.raised.get(k, 0.)
            wide = self.opened.setdefault(k, gap) + self.s.off
            goal = self.s.clear * (1. - u) if name == "Withdraw" else self.s.clear if gap > wide else old
            self.raised[k] = min(goal, old + .008 * self.ctl.step_s)
            self.ctl.trim[k][2] += self.raised[k] - old

    def count(self, n, yes, ups):
        """How many new readings in a row said yes, after n of them."""
        return n if not self.ctl.reading.fresh or any(x.old for x in ups) else n + 1 if yes else 0

    def up(self, f, over):
        """m that a hand rises in this tick while it is pushed with f."""
        return min(self.s.fast, self.s.gain * (f - over)) * self.ctl.step_s if f > over else 0.

    def close(self, u):
        """Two hands squeeze a dish or bin weakly until the fingers stand still, then as planned. No later than at 60% of the phase."""
        ctl, s = self.ctl, self.s
        for k in ctl.arms:
            gaps = self.gaps.setdefault(k, deque(maxlen=16))
            if ctl.reading.fresh:
                gaps.append(ctl.reading.jaw[k])
            still = len(gaps) == 16 and abs(gaps[0] - gaps[-1]) < 3e-4 and gaps[-1] < ctl.prog.gap - .004
            full = self.squeeze.get(k, s.soft)
            self.squeeze[k] = min(1., full + 5. * ctl.step_s) if still or u > .6 or full > s.soft else full
        jaw = {k: api.Grip(g.open_m, None if g.force_N is None else g.force_N * self.squeeze.get(k, 1.)) for k, g in ctl.plain.jaw.items()}
        for k in ctl.arms:
            if self.grips and self.dish and self.aside(k, u):
                jaw[k] = api.Grip(self.apart[k])
        ctl.plain = replace(ctl.plain, jaw=jaw)

    def give(self, k):
        """Rise while the jaws close and the hand is pushed up."""
        log, s, old, up = self.log, self.s, self.risen.get(k, 0.), self.sensor(k, "grip", True)
        f = up()
        over = f - (s.free if up.source == "axial" else s.blind)
        self.risen[k] = min(s.rise, old + self.up(f, f - over))
        self.ctl.trim[k][2] += self.risen[k] - old
        log["push_N"][k], log["risen_mm"][k] = round(max(log["push_N"].get(k, 0.), f), 2), round(1e3 * self.risen[k], 2)

    def aside(self, k, u):
        """Off the rim of a dish. The hands lean 25 degrees, so a finger that closes also sinks: with the hand 10 mm too far out the inner tip comes down on the
        rim instead of behind it, and is wedged there while ``centre`` pulls the hand in. Here the jaws open a little, the hand goes in by what the opening says
        is missing, and closes again. Returns whether the jaws of this hand are held open now."""
        ctl, s, up = self.ctl, self.s, self.sensor(k, "grip", True)
        if k not in self.way:
            n = self.on_rim[k] = self.count(self.on_rim.get(k, 0), up.source == "axial" and up.now >= s.rim and ctl.left > .8, [up]) if up.now else 0
            gap, R = ctl.reading.jaw[k], ctl.kin[k].fk(ctl.plain.q[k])[1]
            if n < 2:
                self.apart[k] = gap + s.open          # the first reading stops the finger, the second one says that it was no accident
                return n == 1
            flat = float(np.hypot(*R[:2, 1]))
            step = float(np.clip(.5 * (gap - s.wall) * flat + s.over, *s.reach))
            other = next(x for x in ctl.arms if x != k)
            to = ctl.kin[other].fk(ctl.plain.q[other])[0] - ctl.kin[k].fk(ctl.plain.q[k])[0]
            level = R[:, 1] * (1., 1., 0.) / flat
            self.way[k] = [step, level * np.sign(level @ to)]
            self.log["aside_mm"].setdefault(k, []).append(round(1e3 * step, 1))
        left, level = self.way[k]
        step = min(left, s.quick * ctl.step_s)
        ctl.trim[k][:3] += step * level
        self.way[k][0] -= step
        if self.way[k][0] <= 1e-6:
            del self.way[k]
            self.on_rim[k] = 0
            return False
        return True

    def load(self, k, name, plan, level, felt):
        """N by which the support pushes one placing hand up, and what that hand carries. The weight comes from the cell since the hand was empty. For a dish it
        is believed: its hands lean and pull at each other, which the cells see too. The lag of the lift is read beside the cell, with a margin for its noise, in case the cell is broken."""
        up = self.sensor(k, "place", True)
        cell = up.source == "axial" and up.zero is not None
        if k not in self.weight:
            a, believed = self.sensor(k, "empty", True).zero, 9.81 * self.ctl.prog.c["room"]["dims"][3] / len(self.placing)
            self.weight[k] = believed if a is None or not cell or self.dish else float(np.clip(a - up.zero, 0., 15.))
            self.log["weight_N"][k] = round(self.weight[k], 2)
            self.lag[k] = Lag(self.ctl, k, self.s.stiff, self.turns)
        air = plan - self.put[k] > self.s.air
        if self.turns:
            t = self.ctl.k * self.ctl.step_s - self.ctl.segment().t0
            air = None if name != "Land" or t < .10 else t < .40
        lag = self.lag[k](level, air) if name != "Release" and not felt else 0.
        return max(up(), lag - self.s.margin) if cell else lag

    def early(self, name, plan):
        """A dish lands by the feedback of its own program, but that looks only during the last half second of "Place" and gives way by 2.5 mm. One that hangs askew
        meets the support 8 mm early. From then on this part lowers it. Says whether that is so."""
        hook, up = self.ctl.hook, [self.sensor(k, "place", True) for k in self.placing]
        if any(x.zero is None for x in up):
            hook.down = 0.                          # these cells will never see the support: no deeper than planned
            return False
        if name != "Place" or self.ctl.plain.t >= hook.land - .5 or any(x.source != "axial" for x in up):
            return False                            # by then the program's own feedback is at work
        f = {k: self.load(k, name, plan[k], plan[k], True) for k in self.placing}
        self.found = self.count(self.found, sum(f.values()) >= self.s.hit, up)
        self.caught = self.found >= 2
        if self.caught:
            hook.GAIN = 0.                          # its correction stays as it is, and it still eases the squeeze
        return self.caught

    def lower(self, name, u):
        """``level`` is the height sent to a hand, without the corrections of others. Two hands stop together, by the sum: when the first corner of a bin that
        hangs askew is down, the other hand still carries its share."""
        ctl, s, log, dt = self.ctl, self.s, self.log, self.ctl.step_s
        plan = {k: ctl.height(k, ctl.plain.q[k]) for k in self.placing}
        for k in self.placing:
            self.past.setdefault(k, deque(maxlen=round(max(s.late, s.slow) / dt))).append(self.level.get(k, plan[k]))
        if not self.caught and not self.early(name, plan):
            return
        if name == "Place" and self.hover == s.hover and s.far and self.placing != ctl.arms[:len(self.placing)]:
            self.hover, self.depth, self.creep = s.far, s.deep, max(s.creep, (s.far + s.deep) / max(.1, self.pause - .05))
            log["handed"] = True
        felt = bool(log["felt_mm"])
        f = {k: self.load(k, name, plan[k], self.level.get(k, plan[k]), felt) for k in self.placing}
        cell = all(self.sensor(k, "place").zero is not None and self.sensor(k, "place").source == "axial" for k in f)
        near = all(plan[k] - self.put[k] < (s.near if cell else s.air) for k in f)
        enough = s.hit if self.dish else sum(self.weight.values()) + (s.touch if near else s.hit)
        self.found = self.count(self.found, (near or cell) and sum(f.values()) >= enough, [self.sensor(k, "place") for k in f])
        for k in self.placing:
            level = self.level.get(k, plan[k])
            down = max(self.put[k] - (.003 if self.dish else self.depth), level - (s.sink if self.dish else self.creep) * dt)
            if self.found >= 2 and not felt:        # first back to where the hand was when it touched
                log["felt_mm"][k], self.top[k], self.home[k] = round(1e3 * (level - self.put[k]), 2), level + s.back, self.past[k][-min(len(self.past[k]), round((s.late if cell else s.slow) / dt))]
            if level < self.home.get(k, -1.):
                level = min(self.home[k], self.top[k], level + s.jerk * dt)
                self.home[k] = self.home[k] if level < min(self.home[k], self.top[k]) else -1.
            elif self.found >= 2 or name == "Release":
                level = max(level, min(self.top.get(k, self.put[k] + s.back), level + self.up(f[k], self.weight[k] + s.free)))
            elif name == "Place":
                goal = plan[k] + self.hover * u ** 3 * (10 - 15 * u + 6 * u * u)
                if felt:
                    level = max(goal, down) if cell else level      # the lag says nothing once the hand has stopped
                elif self.found == 0:               # the first reading that says so stops the hand, the second one is believed
                    level = max(min(goal, down) if self.hover and near else goal, level - .15 * dt)     # never slower than ``creep``, for the friction
            elif not felt or self.dish:             # found once is enough: whoever goes on looks for the noise. A dish that hangs askew has to come down flat
                level = down
            self.level[k] = level
            ctl.trim[k][2] += level - plan[k] - self.extra[k]
            self.extra[k] = level - plan[k]
            log["place_N"][k] = round(max(log["place_N"].get(k, 0.), f[k]), 2)
            log["place_mm"][k] = round(1e3 * (level - self.put[k]), 2)
            if s.trace and ctl.k % 4 == 0:
                log["seen"].append([round(ctl.reading.t, 3), k, name, *(round(float(x), 2) for x in (f[k], 1e3 * (level - self.put[k]), 1e3 * (plan[k] - self.put[k])))])
