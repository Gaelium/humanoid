"""Plans and plays the three first tests on one arm: a block, a spoon and the rim of a standing plate.

A test is ``dict(object, pick=(x, y, yaw), goal=(x, y, yaw), size=None)`` in the arm's base frame, metres and radians: where the
object is believed to be. The planner sees that, the robot spec and its kinematics, nothing else.

``ArmPlayer`` is a ``rig.play.Player``: it plays the plan by ``reading.t``, waits at each phase's end until the arm has
arrived, and passes every command through ``adjust``, where a controller can correct it from the readings.
After closing it looks at the jaw: closed on nothing means go home and say so. It does not feel for the surface
and does not retry. That is package 3's work, to be compared with this.
"""
from dataclasses import dataclass

import numpy as np

from rig import api, play
from .bf.collision import plane_distance
from .kin import pointing
from .robot import TAG

HOME = ((0., -.24, .16), 52.)       # start and end pose: jaws forward of the base, clear of everything on the table
SPEED = .6                          # rad/s at the fastest joint
CLEAR = .004                        # m between any part of the hand and the believed table while closing on a block
# m, unless a test brings its own "size": length, width, height; plate: diameter, height, foot diameter, wall. Block and
# spoon are the nominal articles of robot/home_layout.py. The plate is smaller than theirs (210 mm): it must stand upright.
SIZES = {"block": (.043, .034, .052), "spoon": (.175, .0126, .005), "plate": (.160, .014, .096, .005)}
FORCE = {"block": 10., "spoon": 10., "plate": 12.}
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


class Hand:
    """Lowest point of the hand for a pose, from the boxes of the arm model."""

    def __init__(self, kin):
        m = kin.model
        self.kin, self.m, self.d = kin, m, kin.solver.data
        hand = {m.body(n).id for n in ("Fixed_Jaw", "Moving_Jaw", "wrist_yaw", "Lower_Arm", "Wrist_Pitch_Roll")}
        self.geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in hand]
        self.jaw = m.joint("gripper").qposadr[0]

    def low(self, q, *opening):
        """Over the given jaw openings: the hinged jaw's tip moves on an arc."""
        out = []
        for o in opening:
            self.d.qpos[self.jaw] = self.kin.jaw.to_joint(o)
            self.kin.fk(q)
            out += [plane_distance(self.m, self.d, g) for g in self.geoms]
        return min(out)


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


def grasps(kind, size, pick):
    """(R of the hand, width across the jaws) to try, best first."""
    x, y, yaw = pick
    radial = np.arctan2(y, x)
    out = []
    if kind == "plate":
        d, h, base, wall = size
        slope = np.degrees(np.arctan2(h, .5 * (d - base)))
        for tilt in sorted((52., 48., 45., 56., 60.), key=lambda t: abs(90. - slope - t)):
            out.append((pointing(yaw + np.pi, np.radians(tilt), np.pi / 2), wall))
        return out
    a, b, _ = size
    for tilt in ((60., 52., 68., 45.) if kind == "block" else (75., 70., 80., 65., 60.)):
        for width, across in ((b, yaw + np.pi / 2), (a, yaw))[:2 if kind == "block" and a < .046 else 1]:
            for h in (across + np.pi / 2, across - np.pi / 2):
                off = (h - radial + np.pi) % (2 * np.pi) - np.pi
                if abs(off) < 1.1:
                    for roll in (np.pi, 0.):
                        out.append((pointing(h, np.radians(tilt), roll), width))
    return out


def plan(test, spec, kin):
    """-> list of Seg. Raises Refusal with one of rig.record.REFUSALS."""
    kind = test["object"]
    if kind not in SIZES:
        raise Refusal("unsupported_task", kind)
    size = tuple(test.get("size") or SIZES[kind])
    jaw, face, tip = spec.jaws[TAG], spec.notes["fixed_face_m"], spec.notes["tip_m"]
    if test["goal"][2] != test["pick"][2]:
        raise Refusal("heading_unreachable", "turning the object is not planned here")
    q0, hand, why = home(kin), Hand(kin), Refusal("heading_unreachable", "no side of the object the jaws can take faces the arm")
    pick, goal = np.array([*test["pick"][:2], 0.]), np.array([*test["goal"][:2], 0.])
    for R, width in grasps(kind, size, test["pick"]):
        a, c = R[:, 0], R[:, 1]
        opened = min(jaw.max_open, width + (.014 if kind == "block" else .016))
        if opened - width < .010:
            continue                                # does not fit the jaw this way round
        try:
            # The fixed finger does not move: the object ends up against it, half its width beyond the face.
            gap = .5 * (opened - width)
            hold = c * (face - .5 * width)
            before = hold - c * gap
            if kind == "plate":
                r, h, base = .5 * size[0], size[1], .5 * size[2]
                n = np.array([np.cos(test["pick"][2]), np.sin(test["pick"][2]), 0.])
                along = np.array([0., 0., -(r - base)]) - h * n
                rim = np.array([0., 0., 2. * r]) + h * n
                seat = rim + .012 * along / np.linalg.norm(along)       # 12 mm in from the edge
                lift, back = .035, .035
            else:
                seat = np.array([0., 0., .5 * size[2]])
                lift, back = .055, .050
                # as deep as the table allows: CLEAR for a block; for a thin handle a quarter of its thickness.
                # At 0.35 it squeezed out of the jaws in 3 of 20 tries of a perfect mock arm; at 1 mm a table 1 mm high stops the arm
                q, ok, _ = kin.ik(pick + seat + before, R, q0)
                if not ok:
                    raise Refusal("pose_unreachable", "grasp")
                room = hand.low(q, opened, .5 * (opened + width), width) - (CLEAR if kind == "block" else .25 * size[2])
                seat[2] -= min(room, seat[2] - .5 * tip) if kind == "block" else room
            at = pick + seat
            down = line(kin, q0, at + before - back * a, at + before, R)
            up = line(kin, down[-1], at + hold, at + hold + [0., 0., lift], R)
            to = goal + seat + hold
            land = line(kin, up[-1], to + [0., 0., lift], to + [0., 0., .001], R)
            off = line(kin, land[-1], to + [0., 0., .001] - c * (.5 * gap), to + [0., 0., .001] - c * (.5 * gap) - back * a, R)
            mid = _between(kin, up[-1], land[0], R)
        except Refusal as e:
            why = e
            continue
        enter, leave = _between(kin, q0, down[0], None), _between(kin, off[-1], q0, None)
        if min(hand.low(q, opened) for path in (enter, down[:-1], mid, leave) for q in path) < .0005:
            why = Refusal("no_path", "a link would touch the table")
            continue
        force = min(FORCE[kind], jaw.max_force)
        segs = [Seg("approach", enter, opened), Seg("reach", down, opened), Seg("close", down[-1:], opened, force, .4),
                Seg("lift", np.vstack([down[-1:], up]), opened, force), Seg("carry", mid, opened, force), Seg("lower", land, opened, force),
                Seg("open", land[-1:], min(jaw.max_open, width + .5 * gap + .004), None, .7), Seg("leave", off, opened), Seg("home", leave, opened)]
        for s in segs:
            if len(s.path) > 1:
                s.seconds = max(.4, 1.6 * float(np.abs(np.diff(s.path, axis=0)).max(1).sum()) / SPEED)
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
    def __init__(self, segs, spec, kin, width):
        self.segs, self.spec, self.kin, self.width = segs, spec, kin, width
        self.k, self.since, self.outcome = 0, None, None
        self.seen = []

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
        q = along(s.path, (t - self.since) / s.seconds if s.seconds else 1.)
        c = api.Command(t=t, q={TAG: q}, jaw={TAG: api.Grip(s.open_m, s.force)}, phase=s.phase)
        return self.adjust(c, reading)

    def arrived(self, reading, s, t):
        """At the segment's end: within 2 mrad (about 0.6 mm at the tip) before closing and setting down, else 20 mrad. Or a second has passed."""
        if s.phase == "close":                      # until the jaw has stopped for 0.3 s
            self.seen = [(a, g) for a, g in self.seen if t - a < .35] + [(t, reading.jaw[TAG])]
            still = t - self.seen[0][0] > .3 and abs(self.seen[0][1] - reading.jaw[TAG]) < .0005
            return still or t - self.since > 5.
        near = .002 if s.phase in ("approach", "reach", "carry") else .02
        return np.abs(reading.q[TAG] - s.path[-1]).max() < near or t - self.since > s.seconds + 1.

    def finished(self, s, reading):
        if s.phase in ("close", "carry") and reading.jaw[TAG] < .5 * self.width:
            self.outcome = "missed" if s.phase == "close" else "dropped"
            here = reading.q[TAG]
            back = Seg("home", np.vstack([here, self.segs[1].path[0], self.segs[-1].path[-1]]), self.segs[0].open_m)
            back.seconds = max(1., 1.6 * float(np.abs(np.diff(back.path, axis=0)).max(1).sum()) / SPEED)
            self.segs[self.k + 1:] = [back]


def make(test, spec, kin, **options):
    """The controller for one test, in the manner of control.make."""
    if options:
        raise ValueError(f"Unknown controller options {sorted(options)}")
    segs = plan(test, spec, kin[TAG])
    size = test.get("size") or SIZES[test["object"]]
    return ArmPlayer(segs, spec, kin, size[3] if test["object"] == "plate" else min(size[:2]))

