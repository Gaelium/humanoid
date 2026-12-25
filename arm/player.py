"""Plans and plays the three first tests on one arm with a hinge jaw: a block, a spoon and the rim of a standing plate.

A test is ``dict(object, pick=(x, y, yaw), goal=(x, y, yaw), size=None)`` in the arm's base frame, metres and radians: where the
object is believed to be. The planner sees that, the robot spec and its kinematics, nothing else.

``ArmPlayer`` is a ``rig.play.Player``: it plays the plan by ``reading.t``, waits at each phase's end until the arm has
arrived, and passes every command through ``adjust``, where a controller can correct it from the readings.
After closing it looks at the jaw: closed on nothing means go home and say so. It feels for the table only if asked to
(option "feel") and does not retry; package 3's controller can take its place.

The hinge jaw's moving tip swings on an arc. It reaches up to 3.7 mm further than the fixed tip while it closes, so every
height is taken over the whole swing from the kinematics, and the hand leans: 4.9 degrees towards the fixed finger for a
block, whose side then lies flat on that finger, and 7 degrees the other way for a spoon, which levels the two tips
(arm/results/p4_hinge.json).
"""
from dataclasses import dataclass

import mujoco
import numpy as np

from rig import api, play
from .bf.collision import plane_distance
from .kin import pointing
from .robot import TAG

HOME = ((0., -.24, .16), 52.)       # start and end pose: jaws forward of the base, clear of everything on the table
SPEED = .6                          # rad/s at the fastest joint
CLEAR = {"block": .004, "spoon": .001}      # m between any part of the hand and the believed table over the whole closing swing
SIDE = {"block": .018, "spoon": .014, "plate": .015}    # m free on each side of the object before closing
COVER = .001                        # m of a spoon's handle that the lower tip must still reach down beside
LEAN = {"block": 1., "spoon": -.1222, "plate": 1.}      # block and plate: times the fixed face's own lean; spoon: rad
DEPTH = .033                        # m from the fixed tip that the object may reach in along the finger; further in is the hinge
BITE = .020                         # m the tips reach in from the plate's edge
# Option "feel": with the jaw open the hand comes down slowly beside the object until the joint loads say it stands on the table,
# goes up again by CLEAR and only then closes. There is no force cell: the force is worked out from shoulder, elbow and wrist.
FEEL_M, FEEL_SPEED = .012, .005     # m above and below the believed height that is searched, m/s
FEEL_N, FEEL_SIGMAS = 2.0, 4.       # the mean of the last readings (NOW) above that force, and above that many times its own noise, is the table
FEEL_LAG = .001                     # m that the tip stays further behind its command than on the way down is the table too, whatever the loads say
TARE = (.17, .68, 10)               # s of the descent, and readings at least, that give both zeros and the noise; friction has settled into the direction of motion by then
NOW = (.12, 3)                      # s, and readings at least, that a push is judged by
# m, unless a test brings its own "size": length, width, height; plate: diameter, height, foot diameter, wall. Block and
# spoon are the nominal articles of robot/home_layout.py. The plate is smaller than theirs (210 mm): it must stand upright.
SIZES = {"block": (.043, .034, .052), "spoon": (.175, .0126, .005), "plate": (.160, .014, .096, .005)}
FORCE = {"block": 10., "spoon": 8., "plate": 10.}
PHASES = ("approach", "reach", "close", "lift", "carry", "lower", "open", "leave", "home")


class Refusal(Exception):
    def __init__(self, why, detail=""):
        super().__init__(f"{why}: {detail}")
        self.why = why


@dataclass
class Seg:
    phase: str
    path: np.ndarray                # joint way points, (n, 6)
    open_m: float
    force: float = None
    seconds: float = 0.
    width: float = None             # of what the jaw closes on


class Hand:
    """Lowest point of the hand for a pose, from the boxes of the arm model."""

    def __init__(self, kin):
        m = kin.model
        self.kin, self.m, self.d = kin, m, kin.solver.data
        hand = {m.body(n).id for n in ("Fixed_Jaw", "Moving_Jaw", "wrist_yaw", "Lower_Arm", "Wrist_Pitch_Roll")}
        self.geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in hand]
        self.jaw = m.joint("gripper").qposadr[0]

    def low(self, q, a, b=None):
        """Over the whole swing from jaw opening a to b."""
        out = []
        for o in (a,) if b is None else np.linspace(a, b, 12):
            self.d.qpos[self.jaw] = self.kin.jaw.to_joint(o)
            self.kin.fk(q)
            out += [plane_distance(self.m, self.d, g) for g in self.geoms]
        return min(out)

    def tips(self, q, a):
        """Lowest point of the fixed and of the moving finger at jaw opening a."""
        self.d.qpos[self.jaw] = self.kin.jaw.to_joint(a)
        self.kin.fk(q)
        return [min(plane_distance(self.m, self.d, g) for g in self.geoms if self.m.geom_bodyid[g] == self.m.body(b).id) for b in ("Fixed_Jaw", "Moving_Jaw")]


def home(kin):
    p, tilt = HOME
    q, ok, _ = kin.ik(np.array(p), pointing(-np.pi / 2, np.radians(tilt), np.pi), np.array([0., -.47, .87, 1.31, 0., 0.]))
    if not ok:
        raise Refusal("pose_unreachable", "home")
    return q


def line(kin, q, p0, p1, R, step=.01):
    """Joint path that moves the TCP straight from p0 to p1 with orientation R, starting near q."""
    out = []
    for s in np.linspace(0., 1., max(2, int(np.ceil(np.linalg.norm(p1 - p0) / step)) + 1)):
        g, ok, margin = kin.ik(p0 + s * (p1 - p0), R, q)
        if not ok or margin < .02:
            raise Refusal("pose_unreachable", f"{np.round(p0 + s * (p1 - p0), 3).tolist()}")
        if len(out) and np.abs(g - q).max() > .30:
            raise Refusal("no_path", "the arm would have to change shape on a straight line")
        out.append(g)
        q = g
    return np.array(out)


def grasps(kind, size, pick, own=0.):
    """(R of the hand, the same without its lean, width across the jaws) to try, best first. own: lean of the fixed face."""
    x, y, yaw = pick
    radial = np.arctan2(y, x)
    lean = own * LEAN[kind] if kind != "spoon" else LEAN[kind] * (own > 0.)

    def both(*how):
        return pointing(*how, lean), pointing(*how)
    out = []
    if kind == "plate":
        d, h, base, wall = size
        slope = np.degrees(np.arctan2(h, .5 * (d - base)))
        for tilt in sorted((52., 48., 45., 56., 60.), key=lambda t: abs(90. - slope - t)):
            out.append((*both(yaw + np.pi, np.radians(tilt), np.pi / 2), wall))
        return out
    a, b, _ = size
    for tilt in (80., 75., 70., 65., 60., 52., 45.):    # the steeper, the deeper the object reaches between the fingers
        for width, across in ((b, yaw + np.pi / 2), (a, yaw))[:2 if kind == "block" and a < .046 else 1]:
            for h in (across + np.pi / 2, across - np.pi / 2):
                off = (h - radial + np.pi) % (2 * np.pi) - np.pi
                if abs(off) < 1.1:
                    for roll in (np.pi, 0.):
                        out.append((*both(h, np.radians(tilt), roll), width))
    return out


def plan(test, spec, kin, feel=False):
    """-> list of Seg. Raises Refusal with one of rig.record.REFUSALS."""
    kind = test["object"]
    if kind not in SIZES:
        raise Refusal("unsupported_task", kind)
    size = tuple(test.get("size") or SIZES[kind])
    jaw, (dx, dz, own) = spec.jaws[TAG], spec.notes["finger"]
    if test["goal"][2] != test["pick"][2]:
        raise Refusal("heading_unreachable", "turning the object is not planned here")
    mujoco.mj_resetData(kin.model, kin.solver.data)     # else the plan depends, in its last digit, on what was asked before, and a try can't be repeated exactly
    q0, hand, why = home(kin), Hand(kin), Refusal("heading_unreachable", "no side of the object the jaws can take faces the arm")
    pick, goal = np.array([*test["pick"][:2], 0.]), np.array([*test["goal"][:2], 0.])
    for R, straight, width in grasps(kind, size, test["pick"], own):
        a, c = straight[:, 0], straight[:, 1]       # along the object's side and across it
        edge = dx * R[:, 1] + dz * R[:, 0]          # from the TCP to the fixed finger's tip edge
        opened = min(jaw.max_open, width + 2. * SIDE[kind])
        if opened - width < .010:
            continue                                # does not fit the jaw this way round
        try:
            # The fixed finger does not move: the object ends up against it. hold, before: from where the tips
            # shall be, on the object's middle plane, to the TCP.
            gap = .5 * (opened - width)
            hold = -.5 * width * c - edge
            before = hold - c * gap
            if kind == "plate":
                r, h, base = .5 * size[0], size[1], .5 * size[2]
                n = np.array([np.cos(test["pick"][2]), np.sin(test["pick"][2]), 0.])
                along = np.array([0., 0., -(r - base)]) - h * n
                rim = np.array([0., 0., 2. * r]) + h * n
                seat = rim + BITE * along / np.linalg.norm(along)
                lift, back = .035, .035
            else:
                lift, back = .055, .050

                def tips(z):                        # height z, the overlap with the object centred on it
                    over = .5 * (size[2] - z) * a / -a[2]
                    return np.array([over[0], over[1], z])
                far = .5 * min(.024, size[0] + size[1] - width) * np.hypot(a[0], a[1])      # half of what the finger covers, 24 mm wide
                least = size[2] + a[2] * (DEPTH - far)
                z = max(least, .2 * size[2])
                for _ in range(2):                  # as deep as DEPTH and the table allow
                    q, ok, _ = kin.ik(pick + tips(z) + before, R, q0)
                    if not ok:
                        raise Refusal("pose_unreachable", "grasp")
                    z = max(z + CLEAR[kind] - hand.low(q, opened, width), least)
                if kind == "spoon":                 # a thick handle: as far from its top as from the table
                    z += max(0., .5 * (size[2] - COVER - z - CLEAR[kind]))
                if z > .8 * size[2]:
                    raise Refusal("no_path", "the table leaves the fingers nothing to hold")
                seat = tips(z)
            at = pick + seat
            look = feel and kind != "plate" and hand.low(q, opened, width) <= FEEL_M       # a table the search cannot reach is only ever found by mistake
            down = line(kin, q0, at + before - back * a, at + before + [0., 0., FEEL_M * look], R)
            search = line(kin, down[-1], at + before + [0., 0., FEEL_M], at + before - [0., 0., FEEL_M], R, .004) if look else None
            # The rack holds the plate, so there the hand comes to it while closing; the others slide to the fixed finger,
            # and go straight up from where they then lie.
            held = hold if kind == "plate" else before
            shut = line(kin, down[-1], at + before, at + held, R, .002)
            up = line(kin, shut[-1], at + held, at + held + [0., 0., lift], R)
            to = goal + seat + hold
            low = [0., 0., .001 if kind == "block" else .003 if kind == "plate" else .002]     # let go this high
            land = line(kin, up[-1], to + [0., 0., lift], to + low, R)
            off = line(kin, land[-1], to + low - c * (.5 * gap), to + low - c * (.5 * gap) - back * a, R)
            mid = _between(kin, up[-1], land[0], R)
        except Refusal as e:
            why = e
            continue
        enter, leave = _between(kin, q0, down[0], None), _between(kin, off[-1], q0, None)
        if min(hand.low(q, opened) for path in (enter, down[:-1], mid, leave) for q in path) < .0005:
            why = Refusal("no_path", "a link would touch the table")
            continue
        force = min(FORCE[kind], jaw.max_force)
        first = [Seg("approach", enter, opened), Seg("reach", down, opened)]
        if look:
            first += [Seg("+feel table", search, opened, None, 2. * FEEL_M / FEEL_SPEED), Seg("back off", np.array([search[-1], shut[0]]), opened, None, .2)]
        segs = [*first, Seg("close", shut, opened, force, 1.2 if kind == "plate" else .4, width),
                Seg("lift", up, opened, force), Seg("carry", mid, opened, force), Seg("lower", land, opened, force),
                Seg("open", land[-1:], min(jaw.max_open, width + gap), None, .7), Seg("leave", off, opened), Seg("home", leave, opened)]
        for s in segs:
            if len(s.path) > 1:
                s.seconds = s.seconds if s.phase in ("+feel table", "back off") else max(s.seconds, .4, 1.6 * float(np.abs(np.diff(s.path, axis=0)).max(1).sum()) / SPEED)
        return segs
    raise why


def _between(kin, a, b, R, n=9):
    """Joint-space move, with the TCP path kept straight when R is given and the arm can."""
    if R is not None:
        try:
            return line(kin, a, kin.fk(a)[0], kin.fk(b)[0], R, .02)
        except Refusal:
            pass
    return a + np.linspace(0., 1., n)[:, None] * (b - a)


def along(path, s):
    """Point at fraction s of a polyline, by its largest joint travel, with a smooth start and stop."""
    if len(path) == 1:
        return path[0]
    s = np.clip(s, 0., 1.)
    s = s ** 3 * (10. - 15. * s + 6. * s * s)
    reach = np.r_[0., np.cumsum(np.abs(np.diff(path, axis=0)).max(1) + 1e-9)]
    return np.array([np.interp(s * reach[-1], reach, path[:, k]) for k in range(path.shape[1])])


class ArmPlayer(play.Player):
    def __init__(self, segs, spec, kin):
        self.segs, self.spec, self.kin = segs, spec, kin
        width = next(s.width for s in segs if s.phase == "close")
        self.empty = .5 * (width + spec.notes["closed_m"])      # a jaw that closes further than this holds nothing,
        self.wide = width + .010                                # and one still open wider than this has not reached the object
        self.k, self.since, self.outcome = 0, None, None
        self.seen, self.down, self.felt, self.touches = [], [], None, []       # felt: m the table is higher than believed

    def step(self, reading):
        t = reading.t
        if self.since is None:
            self.since = t
            off = np.abs(reading.q[TAG] - self.segs[0].path[0])
            if off.max() > self.spec.notes["start_rad"]:
                self.outcome = f"not at the start pose: joints off by {np.round(off, 2).tolist()} rad"
                return None
        s = self.segs[self.k]
        if t - self.since >= s.seconds and self.arrived(reading, s, t):
            self.finished(s, reading)
            self.k += 1
            self.since = t
            if self.k >= len(self.segs):
                self.outcome = self.outcome or "finished"
                return None
            s = self.segs[self.k]
        elif s.phase == "+feel table" and self.on_table(reading, s):
            self.k, self.since = self.k + 1, t
            s = self.segs[self.k]
        q = along(s.path, (t - self.since) / s.seconds if s.seconds else 1.)
        if s.phase[0] == "+":
            q = self.segs[self.k].path
            q = np.array([np.interp((t - self.since) / s.seconds, np.linspace(0., 1., len(q)), q[:, j]) for j in range(6)])     # steady speed
            self.touches[-1:] = [(self.since, t)]
        self.last = q
        c = api.Command(t=t, q={TAG: q}, jaw={TAG: api.Grip(s.open_m, s.force)}, phase=s.phase)
        return self.adjust(c, reading)

    def on_table(self, reading, s):
        """The table's push from what the loads changed since the descent began. If it is there, everything after is moved to its height."""
        if not reading.fresh:
            return False
        q, load = reading.q[TAG], reading.load[TAG] * np.array([j.effort for j in self.spec.arms[TAG]])

        def tip(x):
            p, R = self.kin[TAG].fk(x)
            return p + self.spec.notes["finger"][1] * R[:, 0]
        t = reading.t - self.since
        self.down.append((t, load, tip(q)[2] - tip(self.last)[2]))
        free = [x for n, x in enumerate(self.down) if x[0] >= TARE[0]]
        free = [x for n, x in enumerate(free) if x[0] < TARE[1] or n < TARE[2]]
        now = [x for n, x in enumerate(self.down) if t - x[0] < NOW[0] - 1e-6 or n >= len(self.down) - NOW[1]]
        if len(free) < TARE[2] or now[0][0] <= free[-1][0]:
            return False
        J = np.array([tip(q + d) - tip(q) for d in 1e-4 * np.eye(6)]) / 1e-4       # the force has a sideways part: the tip drags
        up = -np.linalg.pinv(J)[2]
        lag = (np.mean([x[2] for x in now]) - np.mean([x[2] for x in free])) / FEEL_LAG
        free, now = np.array([x[1] for x in free]) @ up, np.array([x[1] for x in now]) @ up
        force = (now.mean() - free.mean()) / max(FEEL_N, FEEL_SIGMAS * free.std() * np.sqrt(1. / len(now) + 1. / len(free)))
        if np.hypot(max(force, 0.), max(lag, 0.)) < 1.:     # two signs of the same touch: either is enough, or less of both
            return False
        self.felt = Hand(self.kin[TAG]).low(q, s.open_m)
        moved = []
        for n in self.segs[self.k + 1:]:
            if n.phase != "home":
                n.path = np.array([self.kin[TAG].nudge(x, [0., 0., self.felt])[0] for x in n.path])
                moved.append(n)
        self.segs[self.k + 1].path[0] = self.last
        self.segs[-1].path[0] = moved[-1].path[-1]
        return True

    def arrived(self, reading, s, t):
        """At the segment's end: within 2 mrad (about 0.6 mm at the tip) before closing and setting down, else 20 mrad. Or a second has passed."""
        if s.phase == "close":                      # until the jaw has stopped for 0.3 s
            self.seen = [(a, g) for a, g in self.seen if t - a < .5] + [(t, reading.jaw[TAG])]
            still = t - self.seen[0][0] > .3 and abs(self.seen[0][1] - reading.jaw[TAG]) < .0005
            return still or t - self.since > 25.      # a jaw with a late servo closes at 5 mm/s
        near = .002 if s.phase in ("approach", "reach", "carry") else .02
        return np.abs(reading.q[TAG] - s.path[-1]).max() < near or t - self.since > s.seconds + 1.

    def finished(self, s, reading):
        if s.phase in ("close", "carry") and not self.empty <= reading.jaw[TAG] <= self.wide:
            self.outcome = "missed" if s.phase == "close" else "dropped"
            here = reading.q[TAG]
            back = Seg("home", np.vstack([here, self.segs[1].path[0], self.segs[-1].path[-1]]), self.segs[0].open_m)
            back.seconds = max(1., 1.6 * float(np.abs(np.diff(back.path, axis=0)).max(1).sum()) / SPEED)
            self.segs[self.k + 1:] = [back]


def make(test, spec, kin, feel=False, **options):
    """The controller for one test, in the manner of control.make: options are off by default."""
    if options:
        raise ValueError(f"Unknown controller options {sorted(options)}")
    return ArmPlayer(plan(test, spec, kin[TAG], feel), spec, kin)

