"""Feel for the supporting surface with the fingertips before the grasp, and set the hand height from it.

The open hand stops a few millimetres above the planned grasp, sinks slowly in phase "+feel", stops on a rise in force,
backs off to a chosen tip clearance in phase "+Back off" before the jaws close, and keeps that height correction to the
end of the run. No other phase is called "+feel" and none may touch. The force comes from

  source "axial"  the load cell of the hand along its approach axis (Reading.wrist_N)
  source "load"   the joints that report load, solved for a force on the tips with the forward kinematics.
                  The AM-ARM200 has only this.

The zero is taken while the hand already sinks, so friction has the same sign in the zero and in the touch.
"""
from dataclasses import dataclass

import numpy as np

from fable import kin
from rig import api

from .core import Part

# Outline of one finger from the TCP: along the approach axis, beyond the face, half width, m (robot.short_end).
TIP = ((.029, 0., .032), (.029, .004, .032), (.015, .016, .052))
FACE = .0336                    # TCP to the front of the jaw carrier, m
CLEAR = .003                    # m straight up from a touch before anything else: a slow start let the arm lean on the table, 8.8 N


@dataclass(frozen=True)
class Settings:
    source: str = "axial"
    gap: float = .0006          # m, tip clearance kept after the touch
    hover: float = .0085        # m above the planned grasp where the search starts
    depth: float = .0085        # m below the believed surface where it gives up
    speed: float = .001         # m/s. The peak is the impact: 6.4, 7.8, 9.5 N at 1, 1.5, 2 mm/s, whatever follows it
    away: float = .02           # m/s, retreat from a touch
    least: float = .7           # N, smallest rise that counts as a touch
    sigmas: float = 6.          # and in units of the noise seen while taring
    count: int = 2              # fresh readings in a row
    tare: tuple = (.10, .32)    # s after the start of the descent
    give: float = 0.            # N/mm of a hand with sprung tips, 0 for a rigid one
    near: float = .015          # m, tips planned higher than this do not need the surface
    net: bool = False           # stop, back off and end the run when the force reading can't be believed. The seven numbers below belong to it
    most: float = 2.            # N, largest threshold. It follows the noise, and rose to 29.7 N once: such a reading is too poor to feel with
    held: float = .00015        # m that the arm may hang behind its command, beyond its lag in free air. The encoders see that whatever the cell says. 10.4 N at 0.2 mm
    settle: tuple = (.9, 1.2, .0009)    # s after the start in which the lag in free air is taken, and m that it may reach before: a lift that rose last stands
                                # still for up to 0.9 mm until its friction has turned round, which looks like a table
    silent: float = .1          # s without a new reading
    knock: float = 5.           # N on the load cell at which the hand stops before its zero is known. At errors of 9 mm it came down on the table at 30 mm/s: 55 N
    same: tuple = (12, 40)      # equal readings in a row that no live sensor gives: load cell, motor loads (those come in steps of 1%)
    beside: float = 0.          # m to the dish alone that the place beside it should keep. 0, or none found: as everything else, about 8.5 mm.
                                # A first build is 10 mm off sideways, and at 8.5 mm the hand took a bowl for the table once
    far: bool = False           # two hands on a dish: only where no place close beside it is free, look all round it and up to 0.28 m farther out, and go there over the dish
    over: bool = False          # and to a place close by the hand goes 40 mm higher where it would pass within 14 mm of the dish. Both from int-study9 (90f1191), split in two.
                                # Where it can't rise it looks for another place, with ``far`` also farther out, before it goes past the rim as it always did
    slant: bool = False         # study 13: from the table on both hands come to a dish from farther out, at the height just found. Planned is a way in along the lean of the hand, 10 to 15 mm back at
                                # its beginning; this doubles it. In a first build the feeling hand came back 7 to 8 mm farther in than it had left at the same command (play and friction of the
                                # joints) and 5 mm too low, and its outer finger came down on the rim with 14 to 80 N


class Force:
    """Vertical force on the tips of one hand, up positive, N."""

    def __init__(self, source, spec, kin, tag):
        self.source, self.joints, self.kin, self.tag = source, spec.arms[tag], kin[tag], tag
        self.weights = None
        dx, dz, *_ = spec.notes.get("finger", (0., TIP[0][0]))  # tip edge from the TCP: along closing, along approach
        self.tip = np.array([dz, dx, 0.])
        if source == "axial" and not spec.wrist_force:
            raise ValueError(f"{spec.name} has no wrist cell: use source='load'")

    def aim(self, q):
        """Weights that turn load fractions into the upward part of a force on the tips at posture q. The other two
        parts are solved for as well: friction on the surface loads the wrist more than the touch does. Returns the
        newtons of noise for one unit of load noise."""
        def tip(q):
            p, R = self.kin.fk(q)
            return p + R @ self.tip
        w = np.zeros((len(self.joints), 3))         # load fractions for 1 N along x, y and z
        for i, j in enumerate(self.joints):
            if j.reports_load:
                h = 1e-4 * np.eye(len(self.joints))[i]
                w[i] = -(tip(q + h) - tip(q - h)) / 2e-4 / j.effort
        self.weights = np.linalg.pinv(w, rcond=.1)[2]
        return float(np.linalg.norm(self.weights))

    def __call__(self, reading):
        if self.source == "axial":
            if reading.wrist_N[self.tag] is None:   # control/gentle.py and the net below ask before
                raise api.Stopped("internal", f"the load cell of hand {self.tag} gives no value, and the hand feels by it")
            down = -self.kin.fk(reading.q[self.tag])[1][2, 0]
            return reading.wrist_N[self.tag] / max(down, .3)
        return float(self.weights @ np.nan_to_num(reading.load[self.tag]))


def lowest(R, gap=0.):
    """How far the lowest fingertip point is below the TCP for a hand with axes R and this jaw opening."""
    return -min(R[2] @ (x, a * (.5 * gap + y), b * z) for x, y, z in TIP for a in (-1, 1) for b in (-1, 1))


def clearance(prog, tag, name):
    """Planned height of the open fingertips over the believed surface where segment ``name`` begins, and the hand axes there."""
    pose = kin.forward(prog.arms[tag], prog.at(next(s.t0 for s in prog.segments if s.name == name))[1]["ab".index(tag)], (0., 0., 0.))
    R = kin.hand_axes(pose)
    return float(pose[2] - lowest(R, prog.gap) - prog.c["room"]["z"]), R


class Feel(Part):
    def __init__(self, ctl, settings=Settings(), first=1):
        super().__init__(ctl)
        self.s, self.tag = settings, ctl.arms[0]
        self.first = first          # attempt from which on the hand feels
        prog, d = ctl.prog, ctl.prog.c["room"]
        self.clear, R = clearance(prog, self.tag, "Grip")
        self.why = "two hands" if len(ctl.arms) > 1 else "the hand does not point down" if R[2, 0] >= -.85 else \
            "the tips stay well above the surface" if self.clear >= settings.near else \
            "the article reaches the jaw carrier" if d["dims"][2] >= lowest(R) + FACE - .005 else None
        self.on = self.why is None
        # Under a wall unit the hand comes down in front of the article and slides in: it has to feel before the slide.
        names = [x.name for x in prog.segments]
        self.at = "Enter" if self.on and clearance(prog, self.tag, "Enter")[0] < settings.near else "Grip"
        self.ramp = prog.segments[names.index(self.at) - 1]     # the hand rises to the hover height during this one
        self.now, self.z = None, 0.
        self.edge = None            # control.edge.Edge, if it felt for the surface before
        self.done = False           # the height found once holds to the end of the run
        self.probe, self.checks = None, 0
        self.lean = {}              # by hand, on the way in with ``slant``: see leaning()
        if len(ctl.arms) == 2 and d["item"] in ("plate", "bowl"):
            from .probe import FAR, NEAR, find
            for places in (NEAR, FAR)[:1 + settings.far]:
                for beside in dict.fromkeys((settings.beside, 0.)):     # nearer to the dish rather than not at all
                    place, n = find(prog, settings.hover, beside, places, settings.over)
                    self.checks += n
                    if place:
                        place.update(beside_mm=1e3 * beside, **({"far": True} if places is FAR else {}))
                        self.probe = place if self.probe is None or not place.get("close") else self.probe
                    if self.probe and not self.probe.get("close"):
                        break
                if self.probe and not self.probe.get("close"):
                    break
            self.why = None if self.probe else "no checked place beside the dish"
        ctl.log["feel"] = dict(on=self.on or self.probe is not None, why=self.why, first=first, clear_mm=1e3 * self.clear)

    @property
    def active(self):
        """Does it touch at all in this run?"""
        return self.on or self.probe is not None

    def beside(self):
        """Touch the bare surface with one hand, then move both hands by what it found."""
        ctl, s, tag, log = self.ctl, self.s, self.probe["tag"], self.ctl.log["feel"]
        start, level = ctl.plain.q[tag], ctl.trim[tag] * (1., 1., 0., 1.)
        if "up" in self.probe:                      # over the dish, not past its rim
            yield from ctl.swing("Probe", tag, self.probe["up"])
        yield from ctl.swing("Probe", tag, self.probe["over"])
        if ctl.trim[tag][2]:                        # the search starts at the believed height, without a jump
            yield from ctl.glide("Probe", {tag: level})
        down = ctl.swing("Probe", tag, self.probe["above"])
        yield from careful(ctl, tag, s, down, log) if s.net and s.source == "axial" else down
        found = yield from touch(ctl, tag, s, 0., -s.hover - s.depth, log)
        yield from rise(ctl, tag, ctl.trim[tag][2] + CLEAR, s.away)
        if s.slant and found is not None:
            self.lean = {k: self.leaning(k, start if k == tag else ctl.plain.q[k]) for k in ctl.arms}
            log["slant_mm"] = {k: round(1e3 * float(np.hypot(*(v[1] * v[2]))), 1) for k, v in self.lean.items()}
            level = level + self.aside(tag) + (0., 0., max(0., found + s.hover), 0.)
        yield from ctl.glide("Back off", {tag: level}, s.away)
        yield from ctl.swing("Probe", tag, self.probe["over"])
        if "up" in self.probe:
            yield from ctl.swing("Probe", tag, self.probe["up"])
        yield from ctl.swing("Probe", tag, start)
        z = 0. if found is None else found + s.hover
        log.update(probe=tag, touch_mm=None if found is None else 1e3 * z, trim_mm=1e3 * z)
        yield from ctl.glide("Probe", {k: ctl.trim[k] * (1., 1., 0., 1.) + (0., 0., z, 0.) + (self.aside(k) if k in self.lean and k != tag else 0.) for k in ctl.arms})

    def leaning(self, k, q):
        """[height of the TCP at the end of the way in, m that are left to it, m farther out for each of these] of a hand that stands at joints q above the rim."""
        ctl = self.ctl
        z = [kin.forward(ctl.prog.arms[k], ctl.prog.at(next(s.t0 for s in ctl.prog.segments if s.name == n))[1]["ab".index(k)], (0., 0., 0.))[2] for n in ("Enter", "Grip")]
        p, R = ctl.kin[k].fk(q)
        return [float(p[2]) - (z[0] - z[1]), float(z[0] - z[1]), R[:2, 0] / R[2, 0]]

    def aside(self, k):
        return np.array([*(self.lean[k][1] * self.lean[k][2]), 0., 0.])

    @property
    def known(self):
        """m, the height of the surface over the believed one as control/edge.py found it. The search stays centred on it."""
        return self.edge.height(self.tag) if self.edge else 0.

    def during(self, name, u):
        if self.on and self.now is self.ramp:
            self.ctl.trim[self.tag][2] = self.known + (self.z + (self.s.hover - self.z) * u ** 3 * (10 - 15 * u + 6 * u * u))
        for k, v in self.lean.items():
            left = max(0., self.ctl.height(k, self.ctl.plain.q[k]) - v[0]) if name == "Enter" else 0.
            left = min(left, v[1])
            self.ctl.trim[k][:2] -= (v[1] - left) * v[2]
            v[1] = left

    def before(self, name):
        if self.ctl.attempt < self.first or self.done:
            self.now = None
            return
        if self.checks and name == "Enter":         # the search for the place was made before the start, but it is paid for
            self.ctl.log["feel"]["search_s"] = yield from self.ctl.think("Probe", self.checks)
            self.checks = 0
        if self.probe and name == "Enter":
            yield from self.beside()
            self.done = True
        self.now, trim = self.ctl.segment(), self.ctl.trim[self.tag]
        self.z = float(trim[2]) - self.known        # m above the surface as it is known by now
        if self.on and name == self.at:
            top = self.known + self.s.hover
            if self.z < self.s.hover - 1e-4:                 # a second attempt starts from here
                yield from self.ctl.glide("Probe", {self.tag: np.array([*trim[:2], top, trim[3]])})
            end = self.known - self.s.depth - max(0., self.clear)
            found = yield from touch(self.ctl, self.tag, self.s, top, end, self.ctl.log["feel"])
            z = self.known if found is None else found + max(self.s.gap, self.clear if self.clear > .002 else self.s.gap)
            yield from settle(self.ctl, self.tag, z, self.ctl.log["feel"], self.s.away)
            self.done = True


HIGH = "it met something above the height where the search begins"


class Net:
    """The safety net of the feeling descent. Called at each tick, says what is wrong or None."""

    def __init__(self, ctl, tag, s):
        self.ctl, self.tag, self.s = ctl, tag, s
        self.planned = ctl.height(tag, ctl.plain.q[tag])
        self.first, self.last, self.same, self.old, self.rest, self.held, self.early = None, None, 0, 0., [], 0., 0.

    def __call__(self, t, z):
        r, s, axial = self.ctl.reading, self.s, self.s.source == "axial"
        self.old = 0. if r.fresh else self.old + self.ctl.step_s
        if self.old > s.silent:
            return "no new readings"
        if not r.fresh:
            return None
        raw = [r.wrist_N[self.tag]] if axial else [x for x, j in zip(r.load[self.tag], self.ctl.spec.arms[self.tag]) if j.reports_load]
        if any(x is None or not np.isfinite(x) for x in raw):
            return "no force reading"
        self.same = self.same + 1 if raw == self.last else 0
        self.last = raw
        if self.same >= s.same[0 if axial else 1]:
            return "the force reading does not move"
        self.first = raw[0] if self.first is None else self.first
        if axial and t < s.tare[1] and raw[0] - self.first > s.knock:
            return HIGH
        lag = self.ctl.height(self.tag, r.q[self.tag]) - self.planned - z
        if t >= s.settle[1]:
            self.held = max(self.held, lag - (float(np.mean(self.rest)) if self.rest else 0.))
        elif t >= s.settle[0]:
            self.rest.append(lag)
        if s.tare[0] < t < s.settle[1]:             # before that the readings are still those of the way here, and the hand came down faster there
            self.early = max(self.early, lag)
        if self.held > s.held or self.early > s.settle[2]:
            return "something holds the arm up and the force reading does not show it"

    def seen(self):
        return dict(held_mm=round(1e3 * self.held, 3), early_mm=round(1e3 * self.early, 3))

    def leave(self, z, why, log, label="Back off"):
        """Generator: up to where the search began, then the end of the run. Going on would mean gripping at a height that nobody knows."""
        log.update(refused=why, held_mm=round(1e3 * self.held, 3))
        yield from rise(self.ctl, self.tag, z, self.s.away, label)
        raise api.Stopped("internal", f"hand {self.tag} can't feel: {why}")


def careful(ctl, tag, s, moves, log, label="Probe", back="Back off", rest=None):
    """Generator: ``moves``, a way on which nothing should be met, for example down to where the search begins. The first reading above ``knock`` holds the hand, the second ends the
    run. ``rest``: a list that keeps what the cell read in free air from one such way to the next, for a hand that points down on all of them."""
    rest = [] if rest is None else rest
    last, hits, held = None, 0, 0
    while hits < 2 and held * ctl.step_s < .1:
        c = ctl.wait(label) if hits else next(moves, None)
        if c is None:
            return
        held = held + 1 if hits else 0
        yield c
        f = ctl.reading.wrist_N[tag]
        if not ctl.reading.fresh or f is None or not np.isfinite(f) or f == last:
            continue
        last = f
        if len(rest) < 10:
            rest.append(f)
        else:
            hits = hits + 1 if f - np.mean(rest) > s.knock else 0
    log.update(refused=HIGH)
    yield from rise(ctl, tag, ctl.trim[tag][2] + .02, s.away, back)
    raise api.Stopped("internal", f"hand {tag} can't feel: {HIGH}")


def touch(ctl, tag, s, z, end, log, label="feel", back="Back off"):
    """Sink from trim z to trim end until the tips meet something. Returns the trim at the touch, or None. ``label``, ``back``: names of the phases, by which the scorer
    books the time (plant/attempts.py)."""
    force = Force(s.source, ctl.spec, ctl.kin, tag)
    if s.source == "load":
        log["N_per_load"] = force.aim(np.array(ctl.plain.q[tag], dtype=float))
    planned = ctl.height(tag, ctl.plain.q[tag])
    dt, tare, hits, t = ctl.step_s, [], 0, 0.
    zero = limit = None
    top, start = 0., z
    net = Net(ctl, tag, s) if s.net else None
    while z > end:
        t += dt
        z -= s.speed * min(1., t / .08) * dt
        ctl.trim[tag][2] = z
        yield ctl.wait(label)
        why = net(t, z) if net else None
        if why:
            yield from net.leave(start, why, log, back)
        if not ctl.reading.fresh:
            continue
        f = force(ctl.reading)
        if t < s.tare[0]:
            continue
        if t < s.tare[1]:
            tare.append(f)
            continue
        if zero is None:
            zero = float(np.mean(tare))
            limit = max(s.least, s.sigmas * float(np.std(tare)))
            if net and limit > s.most:
                yield from net.leave(start, f"noise, the threshold would be {limit:.1f} N", log, back)
        top = max(top, f - zero)
        hits = hits + 1 if f - zero > limit else 0
        if hits >= s.count:
            at = ctl.height(tag, ctl.reading.q[tag]) - planned
            if s.give:
                at += (f - zero) / s.give * 1e-3
            log.update(touch_mm=1e3 * at, felt_N=top, limit_N=limit, feel_s=t, **(net.seen() if net else {}))
            return at
    log.update(touch_mm=None, felt_N=top, limit_N=limit, feel_s=t, **(net.seen() if net else {}))
    return None


def rise(ctl, tag, z, speed, label="Back off"):
    """Move to trim z without delay at a steady speed."""
    step = speed * ctl.step_s
    while ctl.trim[tag][2] != z:
        ctl.trim[tag][2] += float(np.clip(z - ctl.trim[tag][2], -step, step))
        yield ctl.wait(label)


def settle(ctl, tag, z, log, speed, seconds=.30):
    """Move to trim z and take out the standing difference between command and encoder."""
    yield from rise(ctl, tag, z, speed)
    planned, rest = ctl.height(tag, ctl.plain.q[tag]), []
    for n in range(round(seconds / ctl.step_s), 0, -1):
        yield ctl.wait("Back off")
        if n < 12 and ctl.reading.fresh:
            rest.append(ctl.height(tag, ctl.reading.q[tag]) - planned)
    error = float(np.clip(z - np.mean(rest), -.0006, .0006)) if rest else 0.
    ctl.trim[tag][2] = z + error
    log.update(trim_mm=1e3 * ctl.trim[tag][2], standing_mm=-1e3 * error)
