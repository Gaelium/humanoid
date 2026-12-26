"""The common planner on every body.

``installed(body)`` swaps, for the time of one job, the module attributes through which ``fable`` finds the arm and
the model: kin.Arm / inverse / forward / elbow / AXES, hardware.build and the values of plan.WEIGHT. The scara bodies
need nothing else. A 5-axis arm cannot choose the heading of a level hand, so the four single-arm skills are replaced
by subclasses that only propose the headings the arm can have at each base stop; every collision check, limit and
acceptance rule stays the inherited one. Two-hand carries and the handover keep their own generator with a 0.10 rad
heading allowance: what they cannot reach is refused.

The common planner drives the base straight ahead and never turns it, on every body. An arm that cannot choose its heading
loses most by that. XLeRobot's base is also slower than the common .31 m/s: ``base_m_s`` in data/bodies.json, what its servos can do.

``plan_case`` returns the program or a refusal with a reason, never an exception for a request a body cannot do.
"""
from collections import Counter
import contextlib
from dataclasses import replace
from math import cos, pi

import numpy as np

from fable import hardware, kin, plan, program, skills, skills_bimanual, skills_furniture, skills_handoff, skills_wipe
from fable.plan import Context
from fable.skills_furniture import Hold
from fable.world import World, settings
from robot import home_domain as domain
from rig import planner as compiled
from rig.reference import Reference
from robot.home_layout import DISHES

from . import arms, model, serial

# Largest angle, rad, between the hand axis a skill asks for and the one a 5-axis arm has there.
SLACK = dict(grip=.10,                  # when the fingers close
             path=.80,                  # along a path on which a round article or bar may turn with the hand
             level=.15,                 # along any other path
             pair=.10,                  # two-hand carries and the handover
             drawer=.30,                # hand heading on a horizontal bar, as the reference skill allows
             turn=np.radians(8.))       # final heading of a dish; the scorer's gate is 10 degrees
LOAD = dict(most=1.)                    # largest share of a joint's torque that a candidate may need to stand still
PITCHES = 1.35, 1.0, .6, .2             # rad, hands between the inherited 90, 66, 46, 26 and 0 degrees
TILTS = -.3, .3, -.6, .6, .9, 1.2       # rad, hands on a bar, tried after the level one
STOPS = 12
# Metres of hand travel per radian (or metre) of each slot, for the density of the collision checks.
TRAVEL = dict(xlerobot=(1., .46, .43, .31, .20, .10))


def loose(world, slack):
    world.arms = {t: replace(a, slack=slack) for t, a in world.arms.items()}


class Tied:
    """What every single-arm skill needs on an arm whose heading follows from the position of the hand.

    The search also asks what the joints can hold. A candidate that is too heavy at the grip or at the goal, or whose finished
    program is too heavy anywhere, is dropped and the search goes on to the next posture."""

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.statics = Statics(self.w)
        self.witness["load"] = Counter()

    def summary(self):
        out = super().summary()
        if self.log["load"]:
            out["stages"]["load"] = self.log["load"]
        return out

    def bears(self, tag, branch, shift, *tcps):
        """The arm can stand still with the hand at these places, holding the article. False only for places it reaches."""
        w, base = self.w, self.room["drive"] + shift
        for tcp in tcps:
            q, margin = kin.inverse(w.arms[tag], tcp, (base, 0., 0.), branch)
            if margin < 0.:
                return True                             # the reach test names that
            pair = [w.stow["a"], w.stow["b"]]
            pair["ab".index(tag)] = q
            if self.statics.ratio(pair, base, tag) > LOAD["most"]:
                return False
        return True

    def held(self, c, parts):
        """The candidate as it is, or a rejection if its whole program is too fast or needs more torque than the joints have."""
        if c is None:
            return c, parts
        prog = self.program((c, parts))
        if not prog.check["feasible"]:
            return self.reject("transit", "reference")
        if LOAD["most"] < np.inf and holding(self.w, prog)["ratio"] > LOAD["most"]:
            return self.reject("load", "program")
        return c, parts

    def stops(self):
        """Base stops 2 to 3 cm apart: moving the base is the only way to change the heading over an article."""
        close = domain.offsets(self.room)[1]
        return [round(float(s), 7) for s in np.linspace(close, -.14, STOPS)]

    def tied(self, tag, shift, point):
        return float(self.w.arms[tag].heading(point[0], point[1], self.room["drive"] + shift))

    def off(self, tag, shift, tcp):
        """Angle between the hand axis of a proposed pose and the one this arm would have there."""
        turn = kin.wrap(tcp[3] - self.tied(tag, shift, tcp))
        return float(np.arccos(np.clip(cos(tcp[4]) ** 2 * cos(turn) + np.sin(tcp[4]) ** 2, -1., 1.)))

    def fits(self, tag, g, gap):
        """As inherited, but at the real base stop: sliding the base would turn this hand."""
        key = (g.family, tag, round(self.here, 3))
        if key not in self.fit:
            w = self.w
            pair, gaps = [w.stow["a"], w.stow["b"]], [.092, .092]
            for branch in (1, -1):
                q, margin = kin.inverse(w.arms[tag], g.tcp, (self.here, 0., 0.), branch)
                if margin >= 0.:
                    break
            pair["ab".index(tag)], gaps["ab".index(tag)] = q, gap
            w.set(pair[0], pair[1], (self.here, 0., 0.), tuple(gaps))
            self.p.calls += 1
            self.fit[key] = w.clearance(held=tag)[2] >= self.p.grasp
        return self.fit[key]


class PickPlace(Tied, skills.PickPlace):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        loose(self.w, SLACK["path"])

    def proposals(self, tag, shift, origin, goal, wanted):
        """(grasp, heading change) pairs this arm can have at this stop."""
        d, k = self.room, self.room["item"]
        first = self.tied(tag, shift, origin)
        turn = float(kin.wrap(self.tied(tag, shift, goal) - first))
        if k in skills.ROUND:
            found = skills.round_grasps(d, origin, [first], self.pad)
            found += [skills.Grasp(f"p{p:.2f}x{xc * 1000:.0f}/{first:+.2f}", skills.inclined(origin, d["dims"][2] + dh, xc, p, first),
                                   d["dims"][0], 9., f"p{p:.2f}x{xc * 1000:.0f}") for p in PITCHES for xc, dh in ((.160, -.012), (.170, -.022))]
        else:
            found = skills.box_grasps(d, origin) if k == "block" else skills.spoon_grasps(d, origin)
        for g in found:
            if self.off(tag, shift, g.tcp) > SLACK["grip"]:
                continue
            down = abs(g.tcp[4] - skills.DOWN) < 1e-6           # the roll axis turns a vertical hand freely
            if k in DISHES and not down and abs(kin.wrap(turn - wanted)) > SLACK["turn"]:
                continue
            yield g, wanted if down else turn

    def candidate(self, tag, branch, shift, g, origin, goal, theta):
        if not self.bears(tag, branch, shift, g.tcp, skills.moved_grasp(g.tcp, origin, goal, theta)):
            return self.reject("load", "grip")
        return self.held(*super().candidate(tag, branch, shift, g, origin, goal, theta))

    def search(self):
        """The inherited search with the arm chosen before the grasp, because the arm decides the heading."""
        d, w, p = self.room, self.w, self.p
        origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        goal0, wanted = skills.goal_pose(d)
        w.rest = {t: w.stow[t] for t in "ab"}
        stow = np.stack([w.stow["a"], w.stow["b"]])
        best = None
        for shift in self.stops():
            self.here = d["drive"] + shift
            if not p.ok(Context(base=self.here), stow, skills.FLOOR):
                self.reject("stop")
                continue
            for goal in self.placements(origin, goal0):
                for tag in "ab":
                    empty = True
                    for g, theta in self.proposals(tag, shift, origin, goal, wanted):
                        empty = False
                        for branch in (1, -1):
                            self.tried += 1
                            c, parts = self.candidate(tag, branch, shift, g, origin, goal, theta)
                            if c is None:
                                continue
                            parts["turn"] = float(kin.wrap(theta - wanted))
                            if best is None or c > best[0]:
                                best = (c, parts)
                            if c >= p.need or p.calls > self.limit:
                                return self.program(best)
                        if p.calls > self.limit:
                            return self.program(best) if best else None
                    if empty:
                        self.reject("reach", "heading")
        return self.program(best) if best else None


def turned(yaw, pitch):
    """Turn of the roll joint that keeps the pads along a drawer's bar when a tilted hand comes from beside its normal."""
    return float(np.arctan(np.sin(pitch) * np.tan(yaw)))


class Furniture(Tied, skills_furniture.Furniture):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        loose(self.w, SLACK["path" if self.kind == "cupboard" else "level"])

    def stops(self):
        back = -min(.167, self.room["drive"] - .035)
        return [s for s in Tied.stops(self) if s >= back]

    def holds(self, rank=0):
        """The level hold, then the hand tilted about a drawer's bar, or in the plane of the pads on a door's bar."""
        if rank:
            return []
        level = super().holds(0)
        return level + [replace(level[0], label=f"tilt{p:+.1f}", pitch=p) for p in TILTS]

    def candidate(self, tag, branch, shift, hold):
        yaw, roll = self.tied(tag, shift, self.h.origin), hold.roll
        if self.kind == "drawer":
            if abs(yaw) > SLACK["drawer"]:
                return self.reject("reach", "heading")
            roll += turned(yaw, hold.pitch)
        hold = replace(hold, label="tied" if not hold.pitch else "tied " + hold.label, yaw=yaw, roll=roll)
        if not self.bears(tag, branch, shift, self.h.pose(hold, 0.)):
            return self.reject("load", "grip")
        return super().candidate(tag, branch, shift, hold)

    def resolve(self, c, z):
        got = super().resolve(c, z)
        if got is not None and holding(self.w, got[1])["ratio"] > LOAD["most"]:
            self.reject("load", "program")
            return None
        return got


class Wipe(Tied, skills_wipe.Wipe):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        loose(self.w, SLACK["path" if self.kind == "palmbrush" else "level"])
        d = self.room
        origin = (d["x"] + d["drive"], d["y"])
        self.yaws = [self.tied(t, s, origin) for t in "ab" for s in self.stops()]

    def candidate(self, tag, branch, shift, g, origin, goal=None, theta=0.):
        self.here = self.room["drive"] + shift
        if self.off(tag, shift, g.tcp) > SLACK["grip"]:
            return self.reject("reach", "heading")
        if not self.bears(tag, branch, shift, g.tcp):
            return self.reject("load", "grip")
        return self.held(*super().candidate(tag, branch, shift, g, origin, goal, theta))

    def grasps(self, origin, goal=None, theta=0.):
        """The brush also with the tilts between the inherited ones."""
        out = super().grasps(origin, goal, theta)
        if self.kind != "palmbrush":
            return out
        a, _, h, _ = self.room["dims"]
        return out + [skills.Grasp(f"p{p:.2f}x160/{phi:+.2f}", skills.inclined(origin, h - .012, .160, p, phi), a, self.squeeze, f"p{p:.2f}x160")
                      for p in PITCHES for phi in self.yaws]


class Solved(Reference):
    """The functions that rig/planner.py asks about, with this package's arm solver allowed in the place of fable's. The C
    file has no arm solver: Python gives it joint angles, and a plan is the same bits with either planner (screen.both)."""
    own = {"fable.kin.inverse": arms.inverse, "fable.kin.forward": arms.forward}

    def rows(self):
        return [(label, f, ok or self.own.get(label) is f, words) for label, f, ok, words in super().rows()]


def paced(append, top):
    """A method that appends a segment to a program, with the base never faster than ``top`` m/s."""
    def slower(self, name, seconds=program.MIN_TIME, *args, base=None, **kw):
        if base is not None:
            seconds = max(seconds, 1.875 * abs(base - self.base) / top)        # 1.875: peak over mean speed of the smooth step
        return append(self, name, seconds, *args, base=base, **kw)
    return slower


@contextlib.contextmanager
def installed(body):
    changes = [(hardware, "build", lambda c, p: model.build(body, c, p)), *model.eyes(body)]
    if model.SPEC[body]["build"] != "flat":                 # that arm is the reference one
        changes += [(kin, "Arm", None), (kin, "inverse", arms.inverse), (kin, "forward", arms.forward), (kin, "elbow", arms.elbow)]
    if body == "aharobot":
        known = compiled.reference()
        solved = Solved(known.name, *known.groups)
        changes.append((compiled, "reference", lambda: solved))
    weight = plan.WEIGHT.copy()
    if model.SPEC[body]["solver"] == "serial5":
        changes += [(kin, "AXES", model.SLOTS), (skills, "PickPlace", PickPlace), (skills_furniture, "Furniture", Furniture),
                    (skills_wipe, "Wipe", Wipe)]
        plan.WEIGHT[:] = TRAVEL[body]
    if "base_m_s" in model.SPEC[body]["fields"]:
        changes += [(where, name, paced(getattr(where, name), model.number(body, "base_m_s"))) for where, name in
                    ((program.Program, "add"), (skills_bimanual.PairProgram, "carry"), (skills_furniture.Motion, "swing"))]
    old = [(where, name, getattr(where, name)) for where, name, _ in changes]

    def make(side, link, shoulder, x0, offset, lower, upper):
        a = model.arm_of(body, side, link, shoulder, x0, offset, lower, upper)
        return replace(a, slack=SLACK["pair"]) if isinstance(a, arms.Serial5) else a

    five = model.SPEC[body]["solver"] == "serial5"
    ranges = [model.number(body, k) for k in ("elbow_range", "wrist_range", "roll_range")] if five else []
    physics = serial.installed([.5 * sum(r) for r in ranges]) if five else contextlib.nullcontext()
    try:
        for where, name, value in changes:
            setattr(where, name, make if name == "Arm" else value)
        with physics:
            yield
    finally:
        for where, name, value in old:
            setattr(where, name, value)
        plan.WEIGHT[:] = weight


@contextlib.contextmanager
def ignoring(heading=False):
    """The search as it would run if the joints could hold anything, and, with ``heading``, if the arm also had any heading it is asked
    for. For naming a refusal only."""
    old, most = dict(SLACK), LOAD["most"]
    LOAD["most"] = np.inf
    if heading:
        SLACK.update(dict.fromkeys(SLACK, 2. * pi))
    try:
        yield
    finally:
        SLACK.update(old)
        LOAD["most"] = most


def search(case, room, fast=True):
    """``fast`` takes the compiled planner where it was compared with the plain one on this body. XLeRobot's skills are
    subclasses and were not compared, so there the patched solver keeps Python in place by itself."""
    skill = skills.make(case, room)
    if skill is None:
        return None, None, {}
    how = compiled.accelerate(skill) if fast else "python: switched off"
    prog = skill.plan()
    return skill, prog, dict(skill.summary(), fast=how)


def plan_case(case, room):
    """(program or None, refusal or None, detail). Call inside ``bodies.using(body)``.

    unsupported_task      no skill for this request
    payload_over_limit    a plan exists, but standing still along it needs more joint torque than the drives give in the model. On
                          XLeRobot that is 1.8 N m, 1.8 times the rated .981: a plan that passes may still be too much for long
    heading_unreachable   the same search gets a plan, or at least past the reach test, once the heading is ignored
    pose_unreachable      no candidate passed the reach test (distance, height or a joint bound), or every candidate that
                          got furthest ran out of reach on the way
    no_path               some candidate was in reach, but none was free of collision over the whole motion, or the
                          timed motion leaves the joint range or speed limits
    """
    with arms.counting() as tally:
        skill, prog, found = search(case, room)
    if skill is None:
        return None, "unsupported_task", {}
    detail = dict(fast=found["fast"], tried=found.get("tried", 0), stages=found.get("stages", {}), deepest=found.get("deepest"),
                  witness=found.get("witnesses", {}).get(found.get("deepest"), {}))
    world = skill.w
    if prog is not None and not prog.check["feasible"]:     # joint range or speed over the timed motion
        detail["check"] = {k: prog.check[k] for k in ("reach_mm", "speed_ratio")}
        return None, "no_path", detail
    if prog is None and detail["stages"].get("load"):       # is it only the torque? The same search without that test
        with ignoring():
            _, prog, _ = search(case, room)
        if prog is not None and not prog.check["feasible"]:
            prog = None
    if prog is not None:
        detail["load"] = load = holding(world, prog)
        return (prog, None, detail) if load["ratio"] <= 1. else (None, "payload_over_limit", detail)
    near = ("stop", "reach", "fit", "pick", None)
    if isinstance(world.arms["a"], arms.Serial5):
        detail["solver"] = dict(tally)
        with ignoring(heading=True):
            _, free, other = search(case, room)
        detail["heading_ignored"] = "plan" if free is not None else other.get("deepest")
        if free is not None or (found.get("deepest") in near and other.get("deepest") not in near):
            return None, "heading_unreachable", detail
    # A path that stops for lack of reach is a reach problem too, for instance half way through opening a drawer.
    short = bool(detail["witness"]) and all(k.startswith("('reach'") for k in detail["witness"])
    if short or not set(detail["stages"]) - {"stop", "reach", "fit"}:
        return None, "pose_unreachable", detail
    return None, "no_path", detail


def standing(case, room, prog):
    """``holding`` for a program that another planning step made in this room."""
    return holding(World(settings(case, room)), prog)


class Statics:
    """Joint torque of a robot that stands still: links, hand and held article, gravity only, no friction."""

    def __init__(self, world):
        self.w, self.article = world, world.m.body("article").id
        m = world.m
        below = lambda top: [k for k in range(m.nbody) if k == top or top in lineage(m, k)]
        rated = dict(zip(kin.AXES, world.b.d.continuous))
        self.arms = {}
        for tag in "ab":
            hand = below(m.body(tag + "wrist").id)
            rows = []
            for axis in kin.AXES:
                j = m.joint(tag + axis)
                if j.type[0] != 3:                  # a slide: the lifts are sized in the design, not here
                    continue
                tree = below(int(j.bodyid[0]))
                rows.append((tag + axis, j.id, [k for k in tree if k not in hand], [k for k in tree if k in hand],
                             float(m.actuator_forcerange[m.actuator(tag + axis).id, 1]), rated[axis]))
            self.arms[tag] = rows, float(m.body_mass[hand].sum())

    def moment(self, j, bodies):
        m, v = self.w.m, self.w.v
        pull = np.zeros((len(bodies), 3))
        pull[:, 2] = -9.81 * m.body_mass[bodies]
        return float(np.cross(v.xipos[bodies] - v.xanchor[j], pull).sum(axis=0) @ v.xaxis[j]) if bodies else 0.

    def at(self, q, base, closed=""):
        """(joint, limit, rating, torque without the hand, torque of the hand, kg of the hand) for every hinge of both arms.
        ``closed`` are the arms that hold the article, each its share of the weight."""
        w = self.w
        w.set(q[0], q[1], (base, 0., 0.))
        for n, tag in enumerate("ab"):
            rows, kg = self.arms[tag]
            tip = kin.forward(w.arms[tag], q[n], (base, 0., 0.))[:3]
            weight = w.m.body_mass[self.article] * 9.81 / max(1, len(closed)) if tag in closed and carries(w) else 0.
            for name, j, links, hand, cap, rated in rows:
                fixed = self.moment(j, links) + float(np.cross(tip - w.v.xanchor[j], [0., 0., -weight]) @ w.v.xaxis[j])
                yield name, cap, rated, fixed, self.moment(j, hand), kg

    def ratio(self, q, base, closed=""):
        """The largest share of its torque that a joint needs."""
        return max(abs(fixed + turning) / cap for _, cap, _, fixed, turning, _ in self.at(q, base, closed))


def holding(world, prog, step=.25):
    """Static joint torque along a program, against the torque each drive may use.

    Without acceleration, so a ratio above 1 cannot be held at all. ``hand_max_kg`` is the
    heaviest hand with the same centre of mass that keeps every hinge of a holding arm at or below that torque.
    ``limit_Nm`` is that torque for the worst joint and ``limit_over_rated`` the same divided by what the joint may give for long, so
    ratio x limit_over_rated is the load against the rating.
    """
    still = Statics(world)
    worst, joint, limit, hand_max = 0., None, None, np.inf
    for t in np.append(np.arange(0., prog.duration, step), prog.duration):
        _, q, x, _, closed = prog.at(float(t))
        for name, cap, rated, fixed, turning, kg in still.at(q, float(np.ravel(x)[0]), closed):
            if abs(fixed + turning) / cap > worst:
                worst, joint, limit = abs(fixed + turning) / cap, name, (cap, cap / rated)
            if abs(turning) > 1e-9:
                hand_max = min(hand_max, max(0., (cap - fixed * np.sign(turning)) / abs(turning)) * kg)
    return dict(ratio=round(worst, 3), joint=joint, limit_Nm=round(limit[0], 3), limit_over_rated=round(limit[1], 2),
                hand_kg=round(still.arms["a"][1], 3), hand_max_kg=round(float(min(hand_max, 99.)), 3))


def carries(world):
    return world.c["room"].get("item") not in ("drawer", "cupboard")


def lineage(m, k):
    out = []
    while k:
        k = int(m.body_parentid[k])
        out.append(k)
    return out
