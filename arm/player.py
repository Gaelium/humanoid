"""Plans and plays the three first tests on one arm with a hinge jaw: a block, a spoon and the rim of a standing plate.

A test is ``dict(object, pick=(x, y, yaw), goal=(x, y, yaw), size=None)`` in the arm's base frame, metres and radians: where the
object is believed to be. The planner sees that, the robot spec and its kinematics, nothing else.

``ArmPlayer`` is a ``rig.play.Player``: it plays the plan by ``reading.t``, waits at each phase's end until the arm has
arrived, and passes every command through ``adjust``, where a controller can correct it from the readings.
After closing it looks at the jaw: closed on nothing means go home and say so. It feels for the table only if asked to
(option "feel") and does not retry; package 3's controller can take its place.

Three options for servos that rub and push as softly as others have measured them (study of 26 December 2026, study_servo/, all simulated), off by default:
"level"   the encoders show how far each joint stays behind the plan, and why (Behind): its weight, friction, speed. That much is added to its goal beforehand, and the hand waits before it closes and before it lets go until the encoders say it is there
"calm"    the fastest joint moves at this many rad/s instead of SPEED
"feel": "patient"   a touch is believed only once the fingertip has followed its command down and then stops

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
THICK, HIGH = .008, .8              # a spoon's handle at least so many m thick is gripped by so great a share of the way from the lowest place that the table allows to the highest at which the lower tip still reaches down beside it; a thinner one
#   in the middle between the two. Soft servos let the hand hang lower than planned, hardly ever higher. A handle of 12 mm on 20 arms, 4 tries each, without feeling: in the middle 70 of 80 worked and 32 pressed with more than 10 N,
#   at HIGH 74 and 16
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
SEARCH = .008, .012, .007           # the same for "patient": m above, m below, m/s. Nothing trembles on that way, and an encoder that freezes there is not noticed before it is over (arm.robot), so it is kept short
# Feeling "patient". A servo that rubs does not begin to move before its goal is some mm away, and until then both signs above say "table" in free air.
RAN = (.6, .6)                      # s, and share of its command, that the tip has come down before anything counts as a touch
STEADY = .85                        # with this share it keeps up,
HALT = .35                          # and the table is where it then comes down by less than that share of its command in the same time,
PRESS_M, PRESS_N = .0015, 1.5       # with the tip that much further behind than when it moved, or the loads up by that force and by FEEL_SIGMAS times their noise
HOP_M, HOP_S = .008, (.7, 1.2)     # m that the hand goes up after it, and s for the way up, at once, before the joints begin to tremble again, and down: standing on the table no joint shows where it is, and play lies the other way round
FREE_M = .002                       # so much higher than at the touch it is off the table, and the joints may tremble again
ONSET_M = .0007                     # it began to touch when it fell behind by that much more
GREW = .2                           # of full scale: a servo that pushes so much harder than on the way down stands on the table, too. A stiff one gets there before its tip is 1.5 mm behind
STUCK_M = .012                      # a tip that has never moved and is so far behind stands on something, too
# Option "level"
BEHIND = np.array([[.17, .011, .12, 0.], [.115, .011, .12, 0.]])      # what a joint stays behind, large servos and small ones: rad per share of full scale that the arm's weight asks for, rad of friction, s, rad;
UNSURE, NOISE = (.08, .008, .06, .008), .03                            # how unsure each of the four is, and rad by which one reading may be off
REST_GAIN, FADES, QUICK = 1., .5, .3                                   # 1/s: how fast a resting joint makes up for the rest of it (whoever runs this sets ArmRobot.trims to False, or the two work against each other); s in which that fades when it moves on; rad/s that all this may change by
MOST = .09                          # rad that they may take over in all. A P value of 16 and a weak shoulder servo leave .07 to the arm's own weight
LEAN_ON = (.42, .25)                # share of full scale, large and small servos, from which it grows no more: such a joint stands against something
CLOSE_TO, LONGER = (.0008, .0015), 4.      # m that the mean fingertip may be off in height and sideways before the jaw closes or opens, and s that this may take beyond the plan
SWING = .8                          # s: a resting joint trembles (arm.robot), so its place is the mean over about a whole swing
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


def plan(test, spec, kin, feel=False, calm=None, search=(FEEL_M, FEEL_M, FEEL_SPEED), gentle=None, way=None):
    """-> list of Seg. Raises Refusal with one of rig.record.REFUSALS.
    gentle: s that lifting, setting down and backing away take at least; the way home takes twice that. The large servos stop at the load of lifting the arm itself, and a quick lift adds to it. The way over is left
    alone: with 4 s for it, joint 4 stood still and pushed for so long that ArmRobot took its encoder for dead (11 of 20 tries on the arm without errors).
    way: m before the object where the hand turns onto its straight way in (35 mm for the plate, 50 for the others; many places have no plan beyond 70). On its way there the arm hangs up to 20 mm low, and a finger
    that comes down on a plate's rim stays there, with every joint pushing against the rack."""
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
                if kind == "spoon":
                    z += max(0., (HIGH if size[2] >= THICK else .5) * (size[2] - COVER - z - CLEAR[kind]))
                if z > .8 * size[2]:
                    raise Refusal("no_path", "the table leaves the fingers nothing to hold")
                seat = tips(z)
            at = pick + seat
            above, below, slow = search
            look = feel and kind != "plate" and hand.low(q, opened, width) <= FEEL_M       # a table the search cannot reach is only ever found by mistake
            down = line(kin, q0, at + before - (way or back) * a, at + before + [0., 0., above * look], R)
            found = line(kin, down[-1], at + before + [0., 0., above], at + before - [0., 0., below], R, .004) if look else None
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
            first += [Seg("+feel table", found, opened, None, (above + below) / slow), Seg("back off", np.array([found[-1], shut[0]]), opened, None, .2)]
        segs = [*first, Seg("close", shut, opened, force, 1.2 if kind == "plate" else .4, width),
                Seg("lift", up, opened, force), Seg("carry", mid, opened, force), Seg("lower", land, opened, force),
                Seg("open", land[-1:], min(jaw.max_open, width + gap), None, .7), Seg("leave", off, opened), Seg("home", leave, opened)]
        for s in segs:
            if len(s.path) > 1:
                s.seconds = s.seconds if s.phase in ("+feel table", "back off") else max(s.seconds, .4, 1.6 * float(np.abs(np.diff(s.path, axis=0)).max(1).sum()) / (calm or SPEED))
                s.seconds = max(s.seconds, (gentle or 0.) * dict(lift=1., lower=1., leave=1., home=2.).get(s.phase, 0.))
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


class Behind:
    """How far each joint stays behind its goal: a part for the arm's own weight, one for friction, against the way it goes, one for its speed (the servo's own
    brake, and what comes late; learned only to keep it out of the others), and what is left. It begins with what servos of P 22 do and learns each arm's own four numbers while that arm moves (least squares, joint by joint)."""

    def __init__(self, spec, kin):
        self.kin, self.effort, self.way, self.seen, self.goes = kin, np.array([j.effort for j in spec.arms[TAG]]), np.zeros(6), None, np.zeros(6)
        self.x = np.repeat(BEHIND, 3, axis=0)
        self.C = np.array([np.diag(np.square(UNSURE))] * 6)

    def wants(self, q, v, fades):
        self.goes = self.goes + .3 * (v - self.goes)
        self.way = np.where(np.abs(self.goes) > .003, np.sign(self.goes), self.way * (1. - fades))       # the hand feels for the table at .01 to .02 rad/s. A joint that rests trembles, and that shakes friction out
        self.seen = np.stack([self.kin.gravity(q) / self.effort, self.way, v, np.ones(6)], axis=1)
        return (self.seen * self.x)[:, [0, 1, 3]].sum(1)       # not what comes with speed: every joint is late by about the same time, so the hand stays on its way

    def learn(self, lag, moved):
        if self.seen is None:
            return
        steady = (np.abs(self.seen[:, 2]) > .05) & (np.abs(self.goes - self.seen[:, 2]) < .5 * np.abs(self.seen[:, 2]))        # it follows, and has gone that way for a while
        for k in np.flatnonzero(moved & steady):
            r, C = self.seen[k], self.C[k]
            gain = C @ r / (r @ C @ r + NOISE ** 2)
            self.x[k] += gain * (lag[k] - r @ self.x[k])
            self.C[k] = C - np.outer(gain, r @ C)


class ArmPlayer(play.Player):
    def __init__(self, segs, spec, kin, level=False, patient=False):
        self.segs, self.spec, self.kin = segs, spec, kin
        self.level, self.patient = level, patient
        self.shift, self.places, self.before, self.floor = np.zeros(6), [], None, None      # rad added to the plan; the last places read, with what the plan wanted there; lowest goal of the fingertip
        self.behind, self.extra = Behind(spec, kin[TAG]), np.zeros(6)
        self.ran, self.met, self.notes = None, None, dict(waited=[])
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
            self.notes["waited"].append([s.phase, round(t - self.since - s.seconds, 2)])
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
        if s.phase == "back off" and self.met is not None and self.fingertip(reading.q[TAG])[2] > self.fingertip(self.met[0])[2] + FREE_M:
            self.met = None                         # it is off the table
        c = api.Command(t=t, q={TAG: self.levelled(q, s, reading) if self.level else q}, jaw={TAG: api.Grip(s.open_m, s.force)},
                        phase="+feel table" if self.feeling(s) else s.phase)        # the beginning of the hop belongs to it: nothing trembles before the fingertip is off the table (arm.robot), or it presses once more
        return self.adjust(c, reading)

    def levelled(self, q, s, reading):
        """The plan and what the joints will stay behind it. What the hand does while it feels, closes or opens teaches nothing, because then it stands against something."""
        dt = 0. if self.before is None else min(reading.t - self.before[0], .1)
        v = (q - self.before[1]) / dt if dt else np.zeros(6)
        if reading.fresh and self.before is not None:
            off = self.before[1] - reading.q[TAG]
            self.places = [x for x in self.places if reading.t - x[0] < SWING] + [(reading.t, reading.q[TAG], self.before[1])]
            rests = np.ptp([x[2] for x in self.places], axis=0) < .002
            whole = reading.t - self.places[0][0] > .8 * SWING
            mean = np.mean([x[2] - x[1] for x in self.places], axis=0) if whole else np.zeros(6)
            free = s.phase not in ("close", "open") and not self.feeling(s)
            against = (np.abs(reading.load[TAG]) > np.repeat(LEAN_ON, 3)) & (mean * reading.load[TAG] > 0.)
            self.extra = np.where(rests & free & ~against, self.extra + dt * REST_GAIN * np.where(np.abs(mean) > .002, mean, 0.), self.extra)
            self.extra = np.where((np.abs(v) > .03) & free, self.extra * (1. - dt / FADES), self.extra)
            if free:
                self.behind.learn(off + self.shift, np.ptp([x[1] for x in self.places if reading.t - x[0] < .25], axis=0) > .004)
        if s.phase not in ("close", "open"):
            self.shift += np.clip(np.clip(self.behind.wants(q, v, 0. if self.feeling(s) else dt / FADES) + self.extra, -MOST, MOST) - self.shift, -QUICK * dt, QUICK * dt)
        self.before = reading.t, q
        lower, upper = np.array([(j.lower, j.upper) for j in self.spec.arms[TAG]]).T
        out = q + self.shift
        if self.floor is not None:                  # the hand has felt the table: until it lifts, no goal lies lower than the one that it stood there with, so nothing presses harder either
            if s.phase in ("lift", "home"):
                self.floor = None
            elif (low := self.floor - self.fingertip(out)[2]) > 0.:
                out = self.kin[TAG].nudge(out, [0., 0., low])[0]
                self.shift = out - q
        return np.clip(out, lower + 1e-6, upper - 1e-6)

    def feeling(self, s):
        """Nothing trembles then (arm.robot): on the way down to the table and, if patient, on the hop until it is off the table"""
        return s.phase == "+feel table" or s.phase == "back off" and self.met is not None

    def there(self, reading, s):
        """By the encoders and over a whole swing: is the fixed fingertip where the plan wants it?"""
        q = [x[1] for x in self.places if reading.t - x[0] < SWING]
        if len(q) < 4 or np.ptp([x[2] for x in self.places], axis=0).max() > .002:
            return False
        off = self.fingertip(np.mean(q, axis=0)) - self.fingertip(s.path[-1])
        return abs(off[2]) < CLOSE_TO[0] and np.hypot(*off[:2]) < CLOSE_TO[1]

    def fingertip(self, x):
        p, R = self.kin[TAG].fk(x)
        return p + self.spec.notes["finger"][0] * R[:, 1] + self.spec.notes["finger"][1] * R[:, 0]

    def stands(self, reading, s):
        """Option feel "patient": the tip has come down with its command, and now it does not, although the command goes on."""
        q, load = reading.q[TAG], reading.load[TAG] * np.array([j.effort for j in self.spec.arms[TAG]])
        self.down.append((reading.t - self.since, load, self.fingertip(q)[2], self.fingertip(self.last)[2], q.copy(), self.last.copy()))
        t, (span, share) = self.down[-1][0], RAN
        now = [x for x in self.down if t - x[0] <= span + 1e-6]
        if t < span:
            return False
        grew = np.abs(np.mean([x[1] for x in now[-3:]], axis=0) - np.mean([x[1] for x in (self.ran[1] if self.ran else self.down[:5])], axis=0)) / [j.effort for j in self.spec.arms[TAG]]
        fell, asked = (np.mean([x[k] for x in now[:3]]) - np.mean([x[k] for x in now[-3:]]) for k in (2, 3))
        lag = np.mean([x[2] - x[3] for x in now[-3:]])
        if fell > share * asked and grew.max() < GREW:
            if self.ran is None or lag < self.ran[0] or fell > STEADY * asked:
                self.ran = lag, now                 # the latest lag at which the tip kept up: in the first second it changes by some mm, while one joint after the other comes through its friction
            return False
        if self.ran is None:
            return lag > STUCK_M or grew.max() > GREW
        J = np.array([self.fingertip(q + d) - self.fingertip(q) for d in 1e-4 * np.eye(6)]) / 1e-4
        up = -np.linalg.pinv(J)[2]
        free, push = np.array([x[1] for x in self.ran[1]]) @ up, np.array([x[1] for x in now[-5:]]) @ up
        pushed = (push.mean() - free.mean()) / max(PRESS_N, FEEL_SIGMAS * free.std() * np.sqrt(1. / len(push) + 1. / len(free)))
        if not (grew.max() > GREW or fell < HALT * asked and (lag - self.ran[0] > PRESS_M or pushed > 1.) or pushed > 2. and lag - self.ran[0] > .5 * PRESS_M):
            return False
        # The table is where the tip began to stay behind. Until this is certain the goal has gone on, and the play that no encoder sees has turned over: both would put the table too low
        first = next((x for x in self.down[::-1] if x[2] - x[3] < self.ran[0] + ONSET_M), now[0])
        self.met = first[4], first[5]
        return True

    def on_table(self, reading, s):
        """The table's push from what the loads changed since the descent began. If it is there, everything after is moved to its height."""
        if not reading.fresh:
            return False
        if self.patient:
            if not self.stands(reading, s):
                return False
            self.lay(reading, s)
            return True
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
        self.lay(reading, s)
        return True

    def lay(self, reading, s):
        """The table is where the hand stands: everything that follows is moved to its height."""
        q, goal = self.met or (reading.q[TAG], self.last)
        self.felt = Hand(self.kin[TAG]).low(q, s.open_m)
        self.floor = self.fingertip(goal + self.shift)[2] if self.level else None
        moved = []
        for n in self.segs[self.k + 1:]:
            if n.phase != "home":
                n.path = np.array([self.kin[TAG].nudge(x, [0., 0., self.felt])[0] for x in n.path])
                moved.append(n)
        self.segs[self.k + 1].path[0] = self.last
        self.segs[-1].path[0] = moved[-1].path[-1]
        if self.patient:
            off, to = self.segs[self.k + 1], self.segs[self.k + 1].path[-1]
            up = self.kin[TAG].nudge(to, [0., 0., HOP_M])[0]
            off.path, off.seconds = np.array([self.last, up]), HOP_S[0]
            self.segs.insert(self.k + 2, Seg("settle", np.array([up, to]), off.open_m, None, HOP_S[1]))

    def arrived(self, reading, s, t):
        """At the segment's end: within 2 mrad (about 0.6 mm at the tip) before closing and setting down, else 20 mrad. Or a second has passed."""
        if s.phase == "close":                      # until the jaw has stopped for 0.3 s
            self.seen = [(a, g) for a, g in self.seen if t - a < .5] + [(t, reading.jaw[TAG])]
            still = t - self.seen[0][0] > .3 and abs(self.seen[0][1] - reading.jaw[TAG]) < .0005
            return still or t - self.since > 25.      # a jaw with a late servo closes at 5 mm/s
        if self.patient and self.segs[self.k + 1:] and self.segs[self.k + 1].phase == "+feel table":
            return True                             # straight on: every joint now rubs the way it will rub on the way down. After a rest the shoulder needed up to 3 s to come through its friction again, and the tip seemed to stand
        if self.level and s.phase in ("reach", "settle", "lower") + ("back off",) * (not self.patient):
            return self.there(reading, s) or t - self.since > s.seconds + LONGER
        near = .002 if s.phase in ("approach", "reach", "carry") else .02
        return np.abs(reading.q[TAG] - s.path[-1]).max() < near or t - self.since > s.seconds + 1.

    def finished(self, s, reading):
        if s.phase in ("close", "carry") and not self.empty <= reading.jaw[TAG] <= self.wide:
            self.outcome = "missed" if s.phase == "close" else "dropped"
            here = reading.q[TAG]
            back = Seg("home", np.vstack([here, self.segs[1].path[0], self.segs[-1].path[-1]]), self.segs[0].open_m)
            back.seconds = max(1., 1.6 * float(np.abs(np.diff(back.path, axis=0)).max(1).sum()) / SPEED)
            self.segs[self.k + 1:] = [back]


def make(test, spec, kin, feel=False, level=False, calm=None, gentle=None, way=None, **options):
    """The controller for one test, in the manner of control.make: options are off by default."""
    if options:
        raise ValueError(f"Unknown controller options {sorted(options)}")
    if feel not in (False, True, "patient"):
        raise ValueError(f"feel is False, True or patient, not {feel}")
    return ArmPlayer(plan(test, spec, kin[TAG], bool(feel), calm, SEARCH if feel == "patient" else (FEEL_M, FEEL_M, FEEL_SPEED), gentle, way), spec, kin, level=bool(level), patient=feel == "patient")

