"""Task skeletons that turn a household request into a planned whole-body program.

A skill enumerates grasp candidates for the requested article, base stops,
placements inside the scored tolerance, arms and elbow branches, validates the
complete action (reach, entry, grip, lift, transfer, placement, release,
withdrawal and the transit from stow) against the room with the dense
clearance checks in ``fable.plan``, and returns the first candidate that keeps
the requested clearance or, failing that, the one with the largest clearance
above a floor. Nothing here reads a dynamic rollout.
"""
import importlib
from collections import Counter
from dataclasses import dataclass, replace
from math import atan2, cos, hypot, pi, sin

import numpy as np

from robot import home_domain as domain, home_motion as motion
from robot.home_layout import DISHES

from . import kin
from .plan import Context, Planner, relative
from .program import Program
from .world import World, settings

DOWN = pi / 2.
NEAR = .0025          # clearance while fingers work next to a support or the article
CARRY = .006          # carried article against the room
BACK = (.12, .20, .30, .42)   # distances short of the stop at which the arm may be posed before driving in
FLOOR = .004          # smallest transit clearance accepted when nothing better exists
TURNS = (.5, -.5, 1., -1., .5 * pi, -.5 * pi)   # final headings tried when the requested one admits no plan
SHIFT = .020          # largest move of the destination inside the 25 mm tolerance (worst observed execution error 4.7 mm)
APEX = .058           # unsupported rise shown at some point of every carry
SUPPORTS = ("surface", "draining_board", "basin")
ROUND = ("cup", "mug", "shelf", "sink", "rack", "palmbrush")
STAGES = ("reach", "fit", "stop", "enter", "carry", "withdraw", "transit")


@dataclass
class Grasp:
    label: str
    tcp: np.ndarray      # world TCP pose at the grip
    width: float         # jaw opening at contact
    force: float
    family: str = ""     # grasps of one family share hand-to-article geometry
    open: float = 0.     # jaw opening on the way in, 0: 26 mm more than the width (control/ample.py)

    @property
    def gap(self):
        """Opening on the way in, m."""
        return self.open or min(.104, self.width + .026)

    @property
    def longer(self):
        """Seconds that jaws open wider than usual need more to close, both fingers together at 30 mm/s."""
        return max(0., self.open - self.width - .026) / .030 if self.open else 0.


def squeeze(d, least):
    """Jaw force (N per jaw) that holds the article against its weight with a margin.

    Parallel pads on a tapered wall are wedged off: each pad holds N (mu cos t - sin t).
    The margin covers carry accelerations; the result never drops below the task default.
    """
    a, _, h, mass = d["dims"]
    taper = atan2(.5 * a * (1. - d.get("base_fraction", 1.)), h)
    hold = max(d["mu"] * cos(taper) - sin(taper), .05)
    return float(np.clip(2.2 * mass * 9.81 / (2. * hold), least, 22.))


def hand_axis(pose):
    return np.array([cos(pose[3]) * cos(pose[4]), sin(pose[3]) * cos(pose[4]), -sin(pose[4])])


def shifted(pose, along):
    out = np.array(pose, dtype=float)
    out[:3] += along
    return out


def unique_angles(values, tolerance=.05):
    out = []
    for a in values:
        a = float(kin.wrap(a))
        if all(abs(kin.wrap(a - b)) > tolerance for b in out):
            out.append(a)
    return out


def azimuths(d, origin, goal, theta, forward=1.75):
    """Hand headings to try: a coarse fan plus headings that put the jaws clear of nearby canisters."""
    fan = [0., -.33, .33, -.66, .66, -1.0, 1.0, -1.35, 1.35]
    special = []
    for u, v, _ in d["neighbors"]:
        n = origin[:2] + (u, v)
        a = atan2(n[1] - goal[1], n[0] - goal[0])
        special += [a - theta, a - theta + pi]
        a = atan2(n[1] - origin[1], n[0] - origin[0])
        special += [a, a + pi]
    out = unique_angles(fan + special)
    return [a for a in out if abs(a) <= forward and abs(kin.wrap(a + theta)) <= forward + .15]


def inclined(center, hk, xc, pitch, phi):
    """TCP pose whose pad line crosses the vertical through ``center`` at height hk, hand-x xc."""
    u = np.array([cos(pitch) * cos(phi), cos(pitch) * sin(phi), -sin(pitch)])
    tcp = np.array([center[0], center[1], center[2] + hk]) + (.155 - xc) * u
    return np.r_[tcp, phi, pitch, 0.]


def round_grasps(d, origin, yaws, pad=.052):
    """Top, inclined and side grasps of an upright round article standing at ``origin``.

    ``pad`` is the half-width of the pad face; a level hand can hold no lower than that."""
    k = d["item"]
    a, _, h, _ = d["dims"]
    r = .5 * a
    low = .60 * h if k == "palmbrush" else 0.   # only the dry handle of the brush may be touched
    above = max(.0305, h - .018)
    out = []
    tops = [above, max(.041, above - .03), max(.041, .55 * h)]
    # Pads are 104 mm wide. Sliding the pinch along the pad width leaves one pad edge inside
    # the article outline, so the article can be set down against a neighbour on that side.
    for offset in (0., .030, -.030):
        for depth in dict.fromkeys(round(x, 4) for x in tops):
            if depth < low + .012:
                continue
            for yaw in yaws:
                tcp = np.array([origin[0] + offset * cos(yaw), origin[1] + offset * sin(yaw), origin[2] + depth,
                                yaw, DOWN, 0.])
                name = f"top{depth * 1000:.0f}{offset * 1000:+.0f}"
                out.append(Grasp(f"{name}/{yaw:+.2f}", tcp, a, 9., name))
    for pitch in (1.15, .80, .45):
        for xc, dh in ((.160, -.012), (.150, 0.), (.170, -.022)):
            for phi in yaws:
                out.append(Grasp(f"p{pitch:.2f}x{xc * 1000:.0f}/{phi:+.2f}",
                                 inclined(origin, h + dh, xc, pitch, phi), a, 9., f"p{pitch:.2f}x{xc * 1000:.0f}"))
    # Side pinches: the article against the carrier, then shallower holds nearer the pad
    # ends for articles that stand deep in an opening the forearm cannot enter.
    deep = float(np.clip(r + .1214 + .0045, .150, .179))
    least = pad + .008
    heights = [max(low + .5 * (h - low), least), least, h - .012]
    if k == "shelf":
        # The jar has a lid 1 % wider than its body over the top 8 % of its height. Pads
        # that straddle the step first bear on the lid and then snap onto the body (a jaw
        # slider speed fault). Keep the whole pad face on the body where it fits.
        body = .92 * h - pad - .002
        if body >= pad + .004:
            heights = [float(np.clip(.5 * h, pad + .004, body)), body, pad + .004] + heights
            least = pad + .004
    for xc in dict.fromkeys((deep, max(deep, .170), .179)):
        for hk in dict.fromkeys(round(x, 4) for x in heights):
            if not low + .02 <= hk <= h - .008 or hk < least - 1e-9:
                continue
            for phi in yaws:
                name = f"side{hk * 1000:.0f}x{xc * 1000:.0f}"
                out.append(Grasp(f"{name}/{phi:+.2f}", inclined(origin, hk, xc, 0., phi), a, 9., name))
    return out


def box_grasps(d, origin, force=5.):
    """Grasps across either pair of vertical faces of a small box (yawed by d['yaw'])."""
    a, b, h, _ = d["dims"]
    psi = d["yaw"]
    out = []
    above = min(.035, max(.0305, h - .012))
    for offset in (0., .030, -.030):
        for across, along, turn in ((b, a, 0.), (a, b, DOWN)):
            for flip in (0., pi):
                yaw = float(kin.wrap(psi + turn + flip))
                if abs(yaw) > 1.75:
                    continue
                fam = f"{'b' if not turn else 'a'}{offset * 1000:+.0f}"
                if abs(offset) < .5 * along + .02:
                    tcp = np.array([origin[0] + offset * cos(yaw), origin[1] + offset * sin(yaw), origin[2] + above,
                                    yaw, DOWN, 0.])
                    out.append(Grasp(f"top-{fam}/{yaw:+.2f}", tcp, across, force, f"top-{fam}"))
                if offset:
                    continue
                for pitch in (1.15, .80):
                    out.append(Grasp(f"p{pitch:.2f}-{fam}/{yaw:+.2f}",
                                     inclined(origin, min(h - .004, .034), .166, pitch, yaw), across, force,
                                     f"p{pitch:.2f}-{fam}"))
                xc = float(np.clip(.5 * along + .1214 + .0045, .150, .179))
                out.append(Grasp(f"side-{fam}/{yaw:+.2f}", inclined(origin, .060, xc, 0., yaw), across, force,
                                 f"side-{fam}"))
    return out


def spoon_grasps(d, origin):
    """Pinch the flat handle across its width from above or steeply inclined."""
    a, b, h, _ = d["dims"]
    psi = d["yaw"]
    c, s = cos(psi), sin(psi)
    out = []
    for offset, width in ((-.05 * a, .60 * b), (-.20 * a, .60 * b), (.10 * a, .60 * b)):
        center = np.array([origin[0] + c * offset, origin[1] + s * offset, origin[2]])
        for flip in (0., pi):
            yaw = float(kin.wrap(psi + flip))
            if abs(yaw) > 1.75:
                continue
            out.append(Grasp(f"stem{offset * 1000:+.0f}/{yaw:+.2f}", np.array([*center[:2], center[2] + .0294, yaw, DOWN, 0.]),
                             width, 5., f"stem{offset * 1000:+.0f}"))
            for pitch in (1.30, 1.10):
                out.append(Grasp(f"stem{offset * 1000:+.0f}p{pitch:.2f}/{yaw:+.2f}",
                                 inclined(center, .0034, .181, pitch, yaw), width, 5.,
                                 f"stem{offset * 1000:+.0f}p{pitch:.2f}"))
    return out


def roomier(d, origin, grasps):
    """The same grasps, each after the ones that keep the hand farther from the support or from the article: a top grasp 8 and
    4 mm higher, a level one up to 8 mm further back. The tips are 1.5 to 6 mm above the support in the usual ones."""
    out = []
    for g in grasps:
        moves = []
        if g.family.startswith("top"):
            top = origin[2] + d["dims"][2] - .004           # the pads still meet the article there
            moves = [(f"u{1e3 * up:.0f}", (0., 0., up)) for up in (.008, .004) if g.tcp[2] + up <= top + 1e-9]
        elif g.family.startswith("side-"):
            u = np.array([cos(g.tcp[3]), sin(g.tcp[3]), 0.])
            left = .024 - float((origin - g.tcp[:3])[:2] @ u[:2])       # the pads are 44 mm long and reach 15 mm past the TCP
            moves = [("back", -min(.008, left) * u)] if left > .002 else []
        out += [replace(g, label=name + g.label, family=name + g.family, tcp=shifted(g.tcp, move)) for name, move in moves]
        out.append(g)
    return out


def goal_pose(d):
    """World goal position of the article origin and the requested heading change."""
    point, theta = motion.destination(d)
    point = np.array(point, dtype=float)
    point[0] += d["drive"]
    return point, theta


def moved_grasp(tcp, origin, goal, theta):
    """TCP pose after the article is rigidly moved from ``origin`` to ``goal`` and turned by ``theta``."""
    out = np.array(tcp, dtype=float)
    rel = tcp[:2] - origin[:2]
    c, s = cos(theta), sin(theta)
    out[0] = goal[0] + c * rel[0] - s * rel[1]
    out[1] = goal[1] + s * rel[0] + c * rel[1]
    out[2] = tcp[2] + goal[2] - origin[2]
    out[3] = tcp[3] + theta
    return out


def article_pose_at(world, goal, theta):
    """Free-joint pose of the article resting at ``goal`` after a heading change."""
    home = world.obj_home
    yaw = 2. * atan2(home[6], home[3]) + theta
    z = goal[2] + (home[2] - world.d["z"])
    return np.array([goal[0], goal[1], z, cos(.5 * yaw), 0., 0., sin(.5 * yaw)])


class PickPlace:
    """Single-arm acquisition, transfer and release of a free rigid article."""

    def __init__(self, case, room, need=.008, margin=.012, seed=0, budget=2500, checks=90000, turns=True, extra=0.):
        self.case = case
        self.room = room
        self.turns = turns            # may set the article down at another heading where the scorer leaves it free
        self.extra = extra            # m, clearance asked for beyond the usual, everywhere, with a few more grasps (control/roomy.py)
        self.near, self.carry = NEAR + extra, CARRY + extra
        self.c = settings(case, room)
        self.w = World(self.c, margin + extra)
        self.p = Planner(self.w, need=need + extra, seed=seed)
        self.p.grasp += extra
        self.budget = budget
        self.limit = self.checks = checks
        self.idle = "stow"            # parked pose of the arm that is not working (shared-carriage study)
        self.log = Counter()
        self.witness = {s: Counter() for s in STAGES}
        self.fit = {}
        self.tried = 0
        self.squeeze = 0.             # > 0 overrides the grasp force (N per jaw)
        m = self.w.m
        self.pad = float(min(m.geom_size[m.geom(t + "lpad").id][2] for t in "ab"))

    # --- candidate sets --------------------------------------------------
    def stops(self):
        close = domain.offsets(self.room)[1]
        return [close, round(.5 * close, 7), 0., -.07, -.14]

    def footprint(self):
        k = self.room["item"]
        a, b, _, _ = self.room["dims"]
        if k == "mug":
            return .5 * a + .049
        if k in ROUND:
            return .5 * a
        return .5 * hypot(a, b)

    def placements(self, origin, goal):
        """The requested goal, moved inside the scored tolerance when a canister crowds it."""
        d = self.room
        r = self.footprint()
        out = []
        for gap in (.008, .004):
            point = goal.copy()
            for _ in range(8):
                push = np.zeros(2)
                for u, v, _ in d["neighbors"]:
                    delta = point[:2] - (origin[:2] + (u, v))
                    dist = float(np.linalg.norm(delta))
                    if dist < r + .029 + gap:
                        push += (delta / dist if dist > 1e-6 else np.array([1., 0.])) * (r + .029 + gap - dist + .0005)
                if not push.any():
                    break
                point[:2] += push
            move = point[:2] - goal[:2]
            size = float(np.linalg.norm(move))
            if size > SHIFT:
                point[:2] = goal[:2] + move * SHIFT / size
            if not any(np.allclose(point, q, atol=5e-4) for q in out):
                out.append(point)
        if not any(np.allclose(goal, q, atol=5e-4) for q in out):
            out.append(goal)
        return out

    def grasps(self, origin, goal, theta):
        out = self.usual(origin, goal, theta)
        return roomier(self.room, origin, out) if self.extra else out

    def usual(self, origin, goal, theta):
        d = self.room
        k = d["item"]
        if k in ROUND:
            yaws = azimuths(d, origin, goal, theta)
            if k == "mug":
                yaws = unique_angles([d["yaw"], d["yaw"] + pi, *yaws])
            elif d.get("facets"):
                # Flat pads seat on opposite facets of a prismatic wall.
                step = 2. * pi / d["facets"]
                flat = sorted((float(kin.wrap(d["yaw"] + n * step)) for n in range(d["facets"])), key=abs)
                yaws = unique_angles([y for y in flat if abs(y) <= 1.4][:7] + yaws)
            return round_grasps(d, origin, yaws, self.pad)
        if k == "block":
            return box_grasps(d, origin)
        if k == "spoon":
            return spoon_grasps(d, origin)
        raise NotImplementedError(k)

    def fits(self, tag, g, gap):
        """Hand-to-article geometry of a grasp family, checked once without the room."""
        symmetric = self.room["item"] in ROUND and self.room["item"] != "mug"
        key = (g.family, tag) if symmetric else (g.label, tag)
        if key not in self.fit:
            self.fit[key] = self.p.grasp_fits(tag, g.tcp, gap) >= self.p.grasp
        return self.fit[key]

    def reject(self, stage, why=None):
        self.log[stage] += 1
        if why is not None:
            self.witness[stage][str(tuple(why)) if not isinstance(why, str) else why] += 1
        return None, stage

    def offsets(self, arm, pose, where, branch, least=0.):
        """Reachable poses from which an open hand can move straight to ``pose`` (and back).

        ``least`` drops moves shorter than the scored retreat distance."""
        R = kin.hand_axes(pose)
        u, wide = R[:, 0], R[:, 2]
        moves = [-.095 * u, -.080 * u, -.068 * u, -.065 * u, -.045 * u]
        if abs(u[2]) > .35:
            # A steep hand can also slide in along its pad width, staying low under a wall unit.
            for sign in (1., -1.):
                flat = sign * np.array([wide[0], wide[1], 0.])
                if flat[0] < -.2 and np.linalg.norm(flat) > .5:
                    flat /= np.linalg.norm(flat)
                    moves += [.10 * flat, .16 * flat, .22 * flat, .075 * flat, .075 * flat + (0., 0., .012)]
            moves += [(-.085, 0., .0), (-.16, 0., 0.), (-.22, 0., 0.), (-.085, 0., .012)]
        out = []
        for m in moves:
            if np.linalg.norm(m) < least:
                continue
            cand = shifted(pose, m)
            if kin.inverse(arm, cand, where, branch)[1] >= 0.:
                out.append(cand)
        return out

    def standoffs(self, arm, pose, where, branch):
        """Poses in the open, toward the robot, from which the hand slides straight to ``pose``."""
        moves = [(0., 0., .008), (0., 0., .016), (0., 0., .030)]
        moves += [(-back, 0., rise) for back in (.10, .18, .26, .34) for rise in (0., .03, -.03)]
        out = []
        for move in moves:
            cand = shifted(pose, move)
            if kin.inverse(arm, cand, where, branch)[1] >= 0.:
                out.append(cand)
        return out

    def carries(self, grip, put, lip, rise):
        """Candidate carried paths: (first lift, intermediate hand poses between grip and put)."""
        out = []
        heights = [(.058, .058), (.084, .084), (.125, .125), (.17, .17), (.058, .012), (.084, .012)]
        if lip:
            heights = [(lip + .058, .058), (lip + .10, .084), (lip + .058, .012), (lip + .030, .030),
                       (lip + .016, .016)]
        for up, over in heights:
            high = shifted(grip, (0., 0., up))
            high2 = shifted(put, (0., 0., over))
            corner_a = np.array(high2)
            corner_a[2] = high[2]
            corner_b = np.array(high)
            corner_b[2] = high2[2]
            for via in ((), (corner_a,), (corner_b,)):
                out.append((up, [high, *via, high2]))
        if not lip:
            # Low carry under a wall unit or inside a shelf: pull back toward the robot, show
            # the lift in the open, return low and set down.
            for low in (.010, .016):
                for back in (.08, .13, .18, .24, .32, .40, .48):
                    a_ = shifted(grip, (0., 0., low))
                    b_ = shifted(a_, (-back, 0., 0.))
                    e_ = shifted(put, (0., 0., max(low, low - rise) if rise < 0 else low))
                    d_ = np.array(e_)
                    d_[0] = b_[0]
                    c_ = np.array(.5 * (b_ + d_))
                    c_[3] = b_[3]
                    c_[2] = max(grip[2], put[2]) + APEX
                    out.append((low, [a_, b_, c_, d_, e_]))
        else:
            # Out of a basin under a wall unit: slide toward the robot inside the basin,
            # rise over the rim where the unit no longer covers the wrist, cross and lower.
            for extra in (.016, .030):
                for back in (.04, .07, .10, .13):
                    a_ = shifted(grip, (0., 0., .012))
                    b_ = shifted(a_, (-back, 0., 0.))
                    c_ = np.array(b_)
                    c_[2] = grip[2] + lip + extra
                    d_ = np.array(put)
                    d_[2] = max(c_[2], put[2] + extra)
                    out.append((lip + extra, [a_, b_, c_, d_]))
        return out

    # --- one complete action ---------------------------------------------
    def candidate(self, tag, branch, shift, g, origin, goal, theta):
        """Validate one complete action. Returns (clearance, parts) or (None, stage)."""
        w, p = self.w, self.p
        d = self.room
        arm = w.arms[tag]
        i = "ab".index(tag)
        base = d["drive"] + shift
        where = (base, 0., 0.)
        idle = "b" if tag == "a" else "a"
        w.rest[tag], w.rest[idle] = w.stow[tag], self.parked(idle)
        other = w.rest[idle]
        lip = d["lip"] if d["item"] in ("sink", "rack") else 0.
        grip = g.tcp
        put = moved_grasp(grip, origin, goal, theta)
        u, u2 = hand_axis(grip), hand_axis(put)
        q, margin = kin.inverse(arm, np.stack([grip, put]), where, branch)
        if margin.min() < 0.:
            return self.reject("reach")
        pres = self.offsets(arm, grip, where, branch)
        aways = self.offsets(arm, put, where, branch, least=.066)
        if not pres or not aways:
            return self.reject("reach")
        gap = g.gap
        if not self.fits(tag, g, gap):
            return self.reject("fit")
        gaps_open = (gap, .092) if tag == "a" else (.092, gap)
        gaps_shut = (g.width, .092) if tag == "a" else (.092, g.width)

        def both(q_):
            pair = [None, None]
            pair[i], pair[1 - i] = q_, other
            return np.stack(pair)

        thin = SUPPORTS if d["dims"][2] < .045 else ()
        ctx = Context(base=base, gaps=gaps_open, held=tag, graze=thin)
        placed = Context(base=base, gaps=gaps_open, held=tag, graze=thin,
                         article=tuple(article_pose_at(w, goal, theta)))
        # Cheap keyframe screen before any dense line.
        c, pair, fixed = p.clearance(ctx, both(q[0]))
        if not fixed or c < self.near:
            return self.reject("enter", pair)
        c, pair, fixed = p.clearance(placed, both(q[1]))
        if not fixed or c < self.near:
            return self.reject("carry", pair)
        pre = why = None
        for cand in pres:
            ok, c_in, why, q_grip = p.line(ctx, tag, cand, grip, branch, other, need=self.near)
            if ok:
                pre = cand
                break
        if pre is None:
            return self.reject("enter", why)
        carry = Context(base=base, gaps=gaps_shut, held=tag, closed=True, graze=thin,
                        attach=(relative(w, tag, q_grip, base),), touching=SUPPORTS)
        free_carry = carry.moved(touching=())
        rise = goal[2] - origin[2]
        best = why = None
        for up, legs in self.carries(grip, put, lip, rise):
            pts = [grip, *legs, put]
            c_carry = w.margin
            for n, (u_, v_) in enumerate(zip(pts, pts[1:])):
                ends = n in (0, len(pts) - 2)
                ok, c, why, _ = p.line(carry if ends else free_carry, tag, u_, v_, branch, other,
                                       need=self.near if ends else self.carry)
                if not ok:
                    break
                if not ends:
                    c_carry = min(c_carry, c)
            else:
                best = (up, legs, c_carry)
                break
        if best is None:
            return self.reject("carry", why)
        up, legs, c_carry = best
        away = None
        for cand in aways:
            ok, c_out, why, _ = p.line(placed, tag, put, cand, branch, other, need=self.near)
            if ok:
                away = cand
                break
        if away is None:
            return self.reject("withdraw", why)
        # Transit from stow with the article resting at home.
        free = Context(base=base, gaps=gaps_open)
        q_pre, _ = kin.inverse(arm, pre, where, branch)
        q_pre[3] = kin.wrap(q_pre[3])
        start = both(w.stow[tag])
        # Transit targets: the approach pose itself, then poses in the open from which the
        # hand moves straight to it (a small rise for hands that approach grazing the
        # support, or a stand-off toward the robot).
        targets = [(None, both(q_pre))]
        path = far = None
        back = 0.

        def more():
            for cand in self.standoffs(arm, pre, where, branch):
                if len(targets) > 4:
                    break
                ok, _, _, _ = p.line(ctx, tag, cand, pre, branch, other, need=self.near)
                if not ok:
                    continue
                q_far, _ = kin.inverse(arm, cand, where, branch)
                q_far[3] = kin.wrap(q_far[3])
                if p.ok(free, both(q_far), FLOOR):
                    targets.append((cand, both(q_far)))

        def search(context, budget, needs, count):
            for far_, goal_q in targets[:count]:
                for need in needs:
                    found = p.connect(context, start, goal_q, tags=tag, budget=budget, need=need)
                    if found is not None:
                        return found, far_
            return None, None

        # 1. straight joint move or a structured detour
        path, far = search(free, 0, (p.need, FLOOR), 1)
        if path is None:
            more()
            if len(targets) > 1:
                targets_direct, targets[:] = targets[:1], targets[1:]
                path, far = search(free, 0, (p.need, FLOOR), len(targets))
                targets[:0] = targets_direct
        # 2. stop short, pose the arm in the open, then drive in with the joints held
        if path is None:
            for back_ in BACK:
                short = Context(base=base - back_, gaps=gaps_open)
                if not p.ok(short, start, FLOOR):
                    continue
                for far_, goal_q in targets[:3]:
                    if not p.ok(short, goal_q, FLOOR) or not p.slide(free, goal_q, base - back_, base, FLOOR)[0]:
                        continue
                    path = p.connect(short, start, goal_q, tags=tag, budget=self.budget // 4, need=FLOOR)
                    if path is not None:
                        back, far = back_, far_
                        break
                if path is not None:
                    break
        # 3. sampling-based search
        if path is None:
            path, far = search(free, self.budget, (p.need, FLOOR), 2)
        if path is None:
            return self.reject("transit")
        moving = free.moved(base=base - back)
        c_path = min(p.edge(moving, a_, b_, FLOOR, report=True)[1] for a_, b_ in zip(path, path[1:]))
        if back:
            c_path = min(c_path, p.slide(free, path[-1], base - back, base, FLOOR)[1])
        clearance = float(min(c_path, c_carry))
        return clearance, dict(tag=tag, branch=branch, shift=shift, grasp=g, pre=pre, grip=grip, legs=legs,
                               put=put, away=away, path=path, gap=gap, up=up, goal=goal, far=far, back=back)

    def parked(self, tag):
        """Pose of an arm that is not working: the inherited stow, or the same with the hand
        level instead of down, which lets a shared carriage descend further over a worktop."""
        q = self.w.stow[tag].copy()
        if self.idle == "level":
            q[4] = 0.
        return q

    def tuck_clear(self):
        """The wrist move from stow to the level parked pose is clear where the robot starts."""
        w, p = self.w, self.p
        for tag in "ab":
            i = "ab".index(tag)
            for s in np.linspace(0., 1., 7)[1:]:
                pair = np.stack([w.stow["a"], w.stow["b"]])
                pair[i, 4] *= 1. - s
                w.rest = {t: w.stow[t] for t in "ab"}
                if not p.ok(Context(base=0.), pair, FLOOR):
                    return False
        return True

    def plan(self):
        """Search with the idle arm in the inherited stow pose. On the shared-carriage hardware
        hypothesis (``tied``) a second search parks the idle hand level when the first one
        finds nothing with full clearance."""
        self.idle = "stow"
        prog = self.search()
        if self.w.tied and (prog is None or prog.screen < self.p.need):
            self.idle = "level"
            if self.tuck_clear():
                self.limit = self.p.calls + self.checks
                other = self.search()
                if other is not None and (prog is None or other.screen > prog.screen):
                    prog = other
        return prog

    def search(self):
        d = self.room
        w, p = self.w, self.p
        origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        goal0, theta0 = goal_pose(d)
        best = None
        w.rest = {t: w.stow[t] for t in "ab"}
        stow = np.stack([w.stow["a"], w.stow["b"]])
        # The inherited scorer gates the final heading of dishes only. For every other article
        # the requested heading is tried first, exactly as before; other headings are searched
        # only when it admits no plan at all (a canister on the spoon's line, a hand that can
        # enter the pick-up from one side and the destination from another).
        free = self.turns and d["item"] not in DISHES
        for turn in (0.,) + (TURNS if free else ()):
            theta = theta0 + turn
            for shift in self.stops():
                if not p.ok(Context(base=d["drive"] + shift), stow, FLOOR):
                    if not turn:
                        self.reject("stop")
                    continue
                for goal in self.placements(origin, goal0):
                    for g in self.grasps(origin, goal, theta):
                        for tag in "ab":
                            for branch in (1, -1):
                                self.tried += 1
                                c, parts = self.candidate(tag, branch, shift, g, origin, goal, theta)
                                if c is None:
                                    continue
                                parts["turn"] = turn
                                if best is None or c > best[0]:
                                    best = (c, parts)
                                if c >= p.need or p.calls > self.limit:
                                    return self.program(best)
                        if p.calls > self.limit:
                            return self.program(best) if best else None
            if best is not None:
                break
        return self.program(best) if best else None

    def summary(self):
        """Counts by rejecting stage and the commonest witnesses of the deepest stage reached."""
        deepest = next((s for s in reversed(STAGES) if self.log[s]), None)
        return dict(tried=self.tried, stages={s: self.log[s] for s in STAGES if self.log[s]}, deepest=deepest,
                    witnesses={s: dict(self.witness[s].most_common(4)) for s in STAGES if self.witness[s]})

    def program(self, best):
        clearance, z = best
        d = self.room
        w = self.w
        tag, branch = z["tag"], z["branch"]
        back = z.get("back", 0.)
        room = domain.shift(d, z["shift"])
        c = dict(self.c, room=room)
        prog = Program(c, w.arms, np.tile(w.b.d.velocity, (2, 1)), np.stack([w.stow["a"], w.stow["b"]]), primary=tag)
        prog.gap = z["gap"]
        prog.effort = self.squeeze or (squeeze(d, z["grasp"].force) if d["item"] in ROUND else z["grasp"].force)
        prog.screen = clearance
        prog.width = z["grasp"].width       # expected jaw opening on the article, for a check after closing
        prog.notes = dict(arm=tag, branch=branch, shift_mm=1000. * z["shift"], grasp=z["grasp"].label,
                          lift_mm=1000. * z["up"], clearance_mm=1000. * clearance, drive_in_mm=1000. * back,
                          place_shift_mm=1000. * float(np.linalg.norm(z["goal"][:2] - goal_pose(d)[0][:2])))
        if z.get("turn"):
            prog.notes["turn_deg"] = float(np.degrees(z["turn"]))
        prog.add("Stand by", .4)
        if self.idle != "stow":
            idle = "b" if tag == "a" else "a"
            prog.add("Tuck", .8, joints={idle: self.parked(idle)})
            prog.rest["ab".index(idle)] = self.parked(idle)
            prog.notes["idle"] = self.idle
        prog.add("Approach", 1.98, base=room["drive"] - back)
        if not back:
            prog.add("Park", .60)
        for q in z["path"][1:]:
            prog.add("Reach", 1.2, joints={tag: q["ab".index(tag)]})
        if back:
            # The arm was posed short of the stop; drive in with the joints held.
            prog.add("Advance", 1.2, base=room["drive"])
            prog.add("Park", .60)
        if z.get("far") is not None:
            prog.add("Reach", 1.3, cart={tag: (z["pre"], branch)})
        prog.add("Enter", 1.5, cart={tag: (z["grip"], branch)})
        prog.add("Grip", prog.shut("Grip", 1.70 + z["grasp"].longer, z["grasp"].width), grip=tag)
        prog.add("Lift", 1.55, cart={tag: (z["legs"][0], branch)}, grip=tag)
        for pose in z["legs"][1:]:
            prog.add("Transfer", 2.27 if len(z["legs"]) == 2 else 1.3, cart={tag: (pose, branch)}, grip=tag)
        prog.add("Place", 1.55, cart={tag: (z["put"], branch)}, grip=tag)
        prog.add("Release", 1.25)
        prog.add("Withdraw", 1.68, cart={tag: (z["away"], branch)})
        prog.add("Settle", .47)
        return prog.finish()


SINGLE = ("cup", "mug", "shelf", "sink", "rack", "block", "spoon")
# Task families implemented in their own modules. Each module exposes
# ``make(case, room, **options)`` returning an object with ``plan()`` (a finished
# ``fable.program.Program`` or None), ``summary()`` (dict with ``tried``, ``stages``,
# ``deepest``, ``witnesses``) and ``p`` (the ``fable.plan.Planner`` used).
REGISTRY = dict(bowl="skills_bimanual", plate="skills_bimanual", bin="skills_bimanual",
                handoff="skills_handoff", drawer="skills_furniture", cupboard="skills_furniture",
                scrubber="skills_wipe", palmbrush="skills_wipe")


def make(case, room, **options):
    """Skill object for a request, or None when no skill covers the task yet."""
    k = room["item"]
    if k in SINGLE:
        return PickPlace(case, room, seed=case["seed"], **options)
    name = REGISTRY.get(k)
    if name is None:
        return None
    try:
        module = importlib.import_module(f".{name}", __package__)
    except ModuleNotFoundError as error:
        if error.name != f"{__package__}.{name}":
            raise
        return None
    return module.make(case, room, **options)
