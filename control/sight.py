"""See the own hand in the frame of the own fixed camera, and move the hands to where the camera sees the article: option ``sight``, off by default (study 7, 26 December 2026).

The camera saw the article in one place and the arm goes to another, about 10 mm away on a first build. Nothing in the program notices, because camera and arm never look at the same thing. Here they
do: before the hand reaches into the kitchen it stands open in front of the camera for a moment, the camera takes one more frame, the known shape of the hand is laid over the points
near the place where the joints say that it is, and moved until it fits. What it had to be moved by is the error of the arm in the terms of the camera: injected offset, joint zeros, play and sag at
that posture, and the mounting error of the camera cancels, because the article was seen with the same one. The correction is kept to the end, faded where the arm can't make it (control/edge.py).
A second look follows right before the entry, where the posture is that of the grasp.

It uses what a controller has: nominal calibration, frame, commands, the shape of the robot, the believed room. The world side is plant/frames.py, which says what a frame contains and where every number in it
comes from. The scored robot gives that frame since 30 December 2026 (score/run.py), by leave of the lead, and only to this option. score/looks.py compares every one with a second one made from the hidden
draws. ASSUMED: camera and hand are as rigid as in the simulator, the hand has the shape of its model, and nothing glossy. An error of the base doesn't show, because camera and hand ride on it.
A turned camera, which shows the hand less far off than the article, it cancels in part only. Under a shelf the arm can't make the correction, so shelves do without: {"skip": ["shelf"]}, control.chosen.
"""
from dataclasses import dataclass

import mujoco as mj
import numpy as np

from . import fitted
from .core import Part
from .edge import Edge

HAND = ("palm", "carrier", "guide", "lstem", "lpad", "lstrip", "lnose", "rstem", "rpad", "rstrip", "rnose", "pitchl", "pitchr", "yoke", "gearl", "gearr", "spindle")     # what turns with the hand, or nearly
MOUNT = ("depth_unit", "camera_seat", "riser-1", "riser1")
NEAR = .030             # m from the hand's believed surface, points farther away are something else
OWN = .012              # m, and a point must not lie so close to the room or to another part of the robot
LEAST = 60              # points
MOST, TRIES = 900, 40   # points that the model is laid over, and trials of the fit: the most work of a look, whatever it sees. No fit of 208 looks needed more than 40


@dataclass(frozen=True)
class Settings:
    still: float = .35          # s that the hand stands before the frame can be there
    patience: float = 1.        # s to wait for it
    think: float = 2.           # s to find the hand in it, while the robot stands, whether it takes them or not. On a slow core of this laptop 208 looks took .3 s in the middle, and with every trial of the fit used up
                                # (MOST, TRIES) two hands take 0.9 to 1.4. The core itself stalls now and then: step_max_ms in the record says how long the longest step of a run really took
    points: int = 300           # fewer on the hand, or
    rest: float = .0007         # m, a worse fit in the middle: not believed. Where it was wrong by more than 4 mm it was .8 to 1.4 mm or ``firm`` below .004 (227 views, study7/hand.py on int-study7)
    firm: float = .008          # the least share of points whose surface holds the hand in the direction that is held worst. A hand seen flat on could slide
    tries: int = 3              # stops of the reach at which it may look until it has found the hand once
    most: float = .025          # m, a larger correction is not believed
    own: float = .004           # m that the arm keeps from the rest of the robot on the way back, or what the plan had if that was less
    fade: float = .04           # m/s at which the correction goes there
    change: float = .008        # m, nor a second one that differs more from the first
    limit: float = 14.          # s in all: tries + 1 looks of still, patience and think, and the way of the hands after two of them
    bulk: float = 0.            # m by which palm, fingers and the rest of the hand are larger, on every side, in the model that is laid over the points than the robot's own are: a hand that is not built as drawn. For trials;
                                # negative: smaller. Only this overlay changes, never the robot, and not the check that the arm keeps clear of itself
    second: bool = False        # the second form of what is made of a frame: control/fitted.py, with its own tests for belief in place of points, rest, firm, most and change. Out by its one trial on unused requests (plant/jobs/r9/second.json): no candidate has it on
    sent: bool = False          # the third form (study 22), only with ``second``: on which side of its play each joint lies at the grip is reckoned once more by the part Anew below, after a hand has gone a way that the program doesn't know. What it does in the loop: study22/lists.py. Out by its one trial on unused requests (plant/jobs/r10/look.json): no candidate has it on, and there is no fourth form
    anew: float = 1.            # s that the hands stand for that, whether it takes them or not


def shapes(m, v, names):
    out = []
    for n in names:
        i = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, n)
        if i >= 0:
            out.append((int(m.geom_type[i]), v.geom_xpos[i].copy(), v.geom_xmat[i].reshape(3, 3).copy(), m.geom_size[i].copy()))
    return out


def far(points, shape):
    """Signed distance of points from a ball (2), capsule (3), cylinder (5) or box (6)."""
    kind, p, R, s = shape
    x = (points - p) @ R
    if kind == 6:
        d = np.abs(x) - s
        return np.linalg.norm(np.maximum(d, 0.), axis=1) + np.minimum(d.max(axis=1), 0.)
    if kind == 5:
        d = np.column_stack([np.hypot(x[:, 0], x[:, 1]) - s[0], np.abs(x[:, 2]) - s[1]])
        return np.linalg.norm(np.maximum(d, 0.), axis=1) + np.minimum(d.max(axis=1), 0.)
    if kind == 3:
        z = np.clip(x[:, 2], -s[1], s[1])
        return np.linalg.norm(np.column_stack([x[:, :2], x[:, 2] - z]), axis=1) - s[0]
    if kind == 2:
        return np.linalg.norm(x, axis=1) - s[0]
    return np.full(len(points), np.inf)


def least(points, all_):
    return np.min([far(points, s) for s in all_], axis=0) if all_ else np.full(len(points), np.inf)


def around(points, all_, margin):
    """The points in the box round these shapes and ``margin`` more. A quick sieve before ``least``, which takes 0.2 s for a whole frame: it leaves out nothing that is within ``margin`` of a shape."""
    size = [np.linalg.norm(s) if kind == 6 else np.hypot(s[0], s[1]) if kind == 5 else s[0] + s[1] if kind == 3 else s[0] for kind, _, _, s in all_]
    low, high = np.min([z[1] - r for z, r in zip(all_, size)], axis=0) - margin, np.max([z[1] + r for z, r in zip(all_, size)], axis=0) + margin
    return points[((points >= low) & (points <= high)).all(axis=1)]


def grown(all_, bulk):
    """The same shapes, ``bulk`` larger on every side. Nothing gets thinner than 1 mm."""
    return [(kind, p, R, np.where(s > 0., np.maximum(s + bulk, .0005), s)) for kind, p, R, s in all_]


def find(cloud, model, tag, bulk=0.):
    """``cloud``: points of the frame in the start frame of the base. ``model``: anything with m, v and names, set to the joints as commanded. ``bulk``: see Settings.
    -> dict(offset: m, where the camera sees the hand less where the joints say it is, points, rest) or None"""
    from scipy.optimize import least_squares
    m, v = model.m, model.v
    hand = [tag + n for n in HAND]
    mine, other = shapes(m, v, hand), shapes(m, v, [n for n in model.names if n and n not in hand and n not in MOUNT])
    mine = grown(mine, bulk) if bulk else mine
    if not mine:
        return None
    cloud = around(cloud, mine, NEAR)
    cloud = cloud[least(cloud, mine) < NEAR]
    if len(cloud) < LEAST:
        return None
    cloud = cloud[least(cloud, other) > OWN]
    if len(cloud) < LEAST:
        return None
    seen, cloud = len(cloud), cloud[:: -(-len(cloud) // MOST)]
    best = None
    for x in (0., .010, -.010):
        for y in (0., .010, -.010):
            for z in (0., .007, -.007):
                cost = float(np.minimum(np.abs(least(cloud - (x, y, z), mine)), .008).mean())
                if best is None or cost < best[0]:
                    best = cost, np.array([x, y, z])
    fit = least_squares(lambda t: np.append(least(cloud - t, mine), .02 * t), best[1], loss="soft_l1", f_scale=.0025, max_nfev=TRIES)
    on = cloud - fit.x
    d = least(on, mine)
    on = on[np.abs(d) < .003]
    turn = np.column_stack([least(on + 5e-4 * e, mine) - least(on - 5e-4 * e, mine) for e in np.eye(3)]) / 1e-3      # which way the surface looks at each point that lies on it
    return dict(offset=fit.x, points=seen, rest=float(np.median(np.abs(d))), firm=float(np.linalg.eigvalsh(turn.T @ turn / len(cloud))[0]))


class Sight(Edge):
    """The correction itself is that of Edge: ``fit``, ``share``, ``during`` and ``height`` come from there, with one goal for each hand."""

    def __init__(self, ctl, settings=Settings()):
        Part.__init__(self, ctl)
        self.s, names = settings, [x.name for x in ctl.prog.segments]
        self.at = ctl.prog.segments[names.index("Reach")] if "Reach" in names else None
        self.tried = 0
        self.fits, self.now, self.goals, self.gripped = {}, {}, {}, False
        self.arms = "ab" if "Receive" in names or "Share" in names else ctl.arms    # the second hand of a hand-over comes when nothing may wait any more
        self.log = ctl.log["sight"] = dict(on=self.at is not None, looks=[])
        self.model = self.form = None
        self.left, self.feel = 0, None              # for the third form: number of the command with which this part was done at its last stop, and the part that feels for the table

    def before(self, name):
        yield from self.stop(name)
        if self.s.sent:
            self.left = self.ctl.n

    def stop(self, name):
        ctl, s = self.ctl, self.s
        self.gripped |= name == "Grip"
        first = name == "Reach" and not self.goals and self.tried < s.tries and not self.gripped
        if not first and not (name == "Enter" and self.at is not None and not self.gripped) or ctl.plain is None:
            return
        self.tried += 1
        for _ in range(round(s.still / ctl.step_s)):
            yield ctl.wait("Sight")
        look = ctl.reading.look
        for _ in range(round(s.patience / ctl.step_s)):
            if look is not None and look.valid and look.image is not None:
                break
            yield ctl.wait("Sight")
            look = ctl.reading.look
        else:
            self.log["looks"].append(dict(at=name, why="no frame"))
            return
        found = self.see(look.image, name)
        for _ in range(round(s.think / ctl.step_s)):
            yield ctl.wait("Sight")
        if not self.goals and len(self.arms) == 2 and len(found) == 1:       # a hand that the camera doesn't see errs at least by what both share
            k = next(iter(found))
            found = {t: found[k] for t in self.arms}
        if not found:
            return
        # What another part has added to the correction stays: under a wall unit the hand already stands at the height from which it feels for the table (control/feel.py, at "Enter"), and a second look that
        # took it down to where it believes the table met it with 21 to 77 N (judge of round 8, tests/test_study17.py)
        more = {k: ctl.trim[k] - (self.goals[k] * self.now[k] if k in self.goals else 0.) for k in "ab"}
        more = {k: np.where(np.abs(x) < 1e-9, 0., x) for k, x in more.items()}
        for k, d in found.items():
            self.goals[k] = np.append(-d, 0.)
        self.fits = {k: self.fit(k) for k in self.goals}
        self.now = {k: self.share(k) for k in self.goals}
        self.log["least"] = {k: x[:, 1:].min(axis=0).round(2).tolist() for k, x in self.fits.items()}
        self.log["trim_mm"] = {k: np.round(1e3 * g[:3], 2).tolist() for k, g in self.goals.items()}
        yield from ctl.glide("Sight", {k: self.goals[k] * self.now[k] + more[k] for k in self.goals})

    def see(self, image, name):
        """{tag: offset} of the hands that are found well enough."""
        from fable.world import World
        from robot import home_view
        ctl, s, out = self.ctl, self.s, {}
        if self.model is None:
            self.model = World(ctl.prog.c)
        c = ctl.plain
        q = {k: ctl.moved(k, c.q[k], ctl.trim[k], ctl.shift[k])[0] for k in "ab"}
        x = float(c.base[0]) if c.base else 0.
        if s.second:
            return self.again(image, name, q, x)
        self.model.set(q["a"], q["b"], base=(x, 0., 0.), gaps=tuple(c.jaw[k].open_m for k in "ab"))
        cloud = home_view.calibration("right").cloud(image) + (x, 0., 0.)       # the camera rides on the base
        for k in self.arms:
            f = find(cloud, self.model, k, s.bulk)
            note = dict(at=name, hand=k, **({} if f is None else dict(off_mm=np.round(1e3 * f["offset"], 2).tolist(), points=f["points"], rest_mm=round(1e3 * f["rest"], 2), firm=round(f["firm"], 4))))
            good = f is not None and f["points"] >= s.points and f["rest"] <= s.rest and f["firm"] >= s.firm and np.linalg.norm(f["offset"]) <= s.most \
                and (k not in self.goals or np.linalg.norm(f["offset"] + self.goals[k][:3]) <= s.change)
            self.log["looks"].append(dict(note, used=bool(good)))
            if good:
                out[k] = f["offset"]
        return out

    def again(self, image, name, q, x):
        """The same by the second form. It says for every hand what will be off when it grips, also for one that the camera doesn't see"""
        from robot import home_view
        ctl = self.ctl
        if self.form is None:
            self.form = fitted.Second(ctl.prog, ctl.kin, self.model, home_view.calibration("right"), HAND, MOUNT, bulk=self.s.bulk)
        r = ctl.reading
        out, fits = self.form(image, self.arms, ctl.k * ctl.step_s, x, q, r.q, r.jaw, {k: ctl.trim[k][:3] for k in "ab"}, **(dict(aside=self.aside()) if self.s.sent else {}))
        for k, f in fits.items():
            self.log["looks"].append(dict(at=name, hand=k, **({} if f is None else dict(off_mm=np.round(1e3 * f["offset"], 2).tolist(), points=f["points"], rest_mm=round(1e3 * f["rest"], 2), std_mm=round(1e3 * f["std"], 2),
                                                                                      through=round(f["through"], 3), margin=round(f["margin"], 3))), used=bool(f and f["used"])))
        self.log.setdefault("grip_mm", []).append({k: np.round(1e3 * v, 2).tolist() for k, v in out.items()})
        return out

    def aside(self):
        """{hand: (s of the program, [joint goals])}: where control/feel.py, beside, will send the hand that feels for the table beside a dish before the program goes on with its way in"""
        f, prog = self.feel, self.ctl.prog
        if f is None or not f.probe or f.done:
            return {}
        k, t = f.probe["tag"], next(s.t0 for s in prog.segments if s.name == "Enter")
        out, high = [np.array(f.probe[n], dtype=float) for n in ("up", "over") if n in f.probe], np.array(f.probe["above"], dtype=float)
        down, _ = self.ctl.kin[k].nudge(high, (0., 0., -f.s.hover))
        return {k: (t, [*out, high, down, high, *out[::-1], np.array(prog.at(t)[1]["ab".index(k)], dtype=float)])}

    # Edge has one goal for all hands. Here each has its own.
    def fit(self, tag):
        self.goal = self.goals[tag]
        return self.apart(tag, super().fit(tag))

    def apart(self, tag, table):
        """The correction may bring the arm nearer to its own mast than the planner allowed, most likely on the way back, where the elbow folds (shelf 9 of once01: 4.2 mm planned, 5.4 mm used up by the
        correction of an edge, 120 N). There the hand has let go and is on its way out, so the correction goes back in time. What it leaves elsewhere is only noted."""
        ctl, i, g = self.ctl, "ab".index(tag), self.goals[tag][:3]
        names = [ctl.prog.segments[ctl.prog.index(round(float(x), 7))].name for x in table[:, 0]]
        back, rate = [n for n, x in enumerate(names) if x == "Withdraw"], .1 * self.s.fade / max(1e-9, float(np.linalg.norm(g)))
        least = self.s.own

        def own(q, base, u):
            q = np.array(q)
            q[i], ok = ctl.kin[tag].nudge(q[i], g * u) if u else (q[i], True)
            self.model.set(q[0], q[1], base=(float(base), 0., 0.), gaps=(ctl.prog.gap,) * 2)
            return self.model.clearance(ignore_article=True)[1] if ok else 0.
        for n in back:
            _, q, base, *_ = ctl.prog.at(round(float(table[n, 0]), 7))
            need = min(self.s.own, own(q, base, 0.)) - 1e-5
            share = next(u for u in (1., .75, .5, .25, 0.) if not u or own(q, base, u) >= need)
            table[n, 1:] = np.minimum(table[n, 1:], share)
            least = min(least, own(q, base, share))
        if back:
            table[back, 1:] = np.minimum.accumulate(table[back, 1:], axis=0)
            for n in back[-2::-1]:
                table[n, 1:] = np.minimum(table[n, 1:], table[n + 1, 1:] + rate)
            table[back[-1]:, 1:] = np.minimum(table[back[-1]:, 1:], table[back[-1], 1:])
            self.log.setdefault("own_mm", {})[tag] = round(1e3 * least, 2)
        return table

    def during(self, name, u):
        for k in self.fits:
            new = self.share(k)
            if (new != self.now[k]).any():
                trim = self.ctl.trim[k] + self.goals[k] * (new - self.now[k])
                self.ctl.trim[k][:] = np.where(np.abs(trim) < 1e-9, 0., trim)
                self.now[k] = new

    def height(self, tag):
        return float(self.goals[tag][2] * self.now[tag][2]) if tag in self.now else 0.


class Anew(Part):
    """The third form of sight, setting ``sent`` (study 22, 1 January 2027). It stands behind control/feel.py in the list of parts and takes no frame.

    The play of a joint lies on the side to which it was driven last, and the second form reckons from the program which side that will be at the grip. Two hands go another way than the program says: the one that feels for the table beside
    a dish, out and back, and the one that still rested at the last look, when its play didn't show. For the first one a look already reckons with that way (Sight.aside), because the robot is about to send it. Then, here, the same is
    reckoned once more from the commands that were sent: the readings show how each joint stands to the last one, and the program with the corrections is what the robot is about to send from here to the grip.
      after the touch, before "Enter"       the hands stand for ``anew`` seconds and then go to the new place. Sideways only: their height is from the touch
      the second hand of a hand-over        at the beginning of its way in, without a stop, because nothing may wait while the article is carried: it goes to the new place during that segment
    Nothing else of what sight does or believes changes. ASSUMED, as by the second form: encoders behind the gears, and play that stays where the last motion left it."""

    def __init__(self, ctl, sight):
        super().__init__(ctl)
        self.sight, names = sight, [s.name for s in ctl.prog.segments]
        sight.feel = next((x for x in ctl.parts if type(x).__name__ == "Feel"), None)
        shut = {k: next((n for n, s in enumerate(ctl.prog.segments) if k in s.grip), None) for k in sight.arms}
        self.first = [k for k, n in shut.items() if n is not None and names[n] == "Grip"]
        self.later = {k: names[n - 1] for k, n in shut.items() if n is not None and names[n] != "Grip"}
        self.way, self.done = {}, False
        self.log = ctl.log["anew"] = dict(on=sight.at is not None, hands=[])

    def reckon(self, name, hands, touched):
        """-> {hand: m, the correction for the grip as it looks from here}"""
        ctl, v, out = self.ctl, self.sight, {}
        x = float(ctl.plain.base[0]) if ctl.plain.base else 0.
        for k in hands:
            q, _ = ctl.moved(k, ctl.plain.q[k], ctl.trim[k], ctl.shift[k])
            off = v.form.anew(k, ctl.k * ctl.step_s, x, q, np.array(ctl.reading.q[k], dtype=float), ctl.trim[k][:3], touched)
            good = np.linalg.norm(off) <= v.s.most
            self.log["hands"].append(dict(at=name, hand=k, was_mm=np.round(1e3 * v.goals[k][:3], 2).tolist(), now_mm=np.round(-1e3 * off, 2).tolist(), used=bool(good)))
            if good:
                out[k] = np.array([*-off[:2], v.goals[k][2] if touched else -off[2], 0.])
        return out

    def before(self, name):
        ctl, v = self.ctl, self.sight
        if v.form is None or not v.goals or ctl.attempt > 1:
            return
        if name == "Enter" and not self.done and ctl.n > v.left:        # another part has sent commands since sight was done
            self.done = True
            new = self.reckon(name, [k for k in self.first if k in v.goals], True)
            more = {k: ctl.trim[k] - v.goals[k] * v.now[k] for k in new}
            v.goals.update(new)
            v.fits.update({k: v.fit(k) for k in new})
            v.now.update({k: v.share(k) for k in new})
            for _ in range(round(v.s.anew / ctl.step_s)):
                yield ctl.wait("Sight again")       # not "Sight": there the camera would take a frame
            if new:
                yield from ctl.glide("Sight again", {k: v.goals[k] * v.now[k] + more[k] for k in new})
        for k, at in self.later.items():
            if name == at and k in v.goals and k not in self.way:
                self.way.update({k: (v.goals[k].copy(), g) for k, g in self.reckon(name, [k], False).items()})

    def during(self, name, u):
        ctl, v, w = self.ctl, self.sight, min(1., max(0., (u - .1) / .8))
        for k, (old, new) in self.way.items():
            if name == self.later[k] and (v.goals[k] != new).any():
                goal = new.copy() if w == 1. else old + (new - old) * w ** 3 * (10 - 15 * w + 6 * w * w)
                ctl.trim[k] += (goal - v.goals[k]) * v.now[k]
                v.goals[k] = goal
