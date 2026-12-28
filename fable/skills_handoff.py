"""Two-arm exchange of an upright carton (task ``handoff``).

Arm A (left) takes the carton at ``(x, y)``, carries it to a meeting point, arm
B (right) takes it over in the air and sets it down at ``(x, -y)``.

The carton is a box, so every hold is a level side pinch across one pair of
vertical faces. The two holds are planned together:

* different heights: the pads are 104 mm tall and the pad sets of two shut
  hands overlap in plan at the carton corners, so the holds are ``SPLIT`` apart
  along the carton,
* different headings: B is a quarter or half turn round the carton from A, so
  B's raised forearm (belt case 154 mm above its wrist) is never under A's
  palm, which is what stopped the inherited same-heading exchange on short
  cartons,
* the meeting point, the hand headings there and both elbow branches are
  chosen by clearance of the complete two-hand key pose in the room instead of
  a fixed place on the centreline, and only key poses whose exchange (B's
  approach onto the held carton, A's retreat from it) is free are kept,
* the base stop is part of the choice: between close side returns the robot
  stands back so that both arms work stretched with their elbows inside the
  aisle.

Every part of the action is validated densely on the planning copy of the
benchmark model before anything moves: A's entry, lift and carry, B's transit
to the carton while A holds it, B's straight approach onto the held carton,
A's retreat from the carton held by B, B's carry, placement and withdrawal and
the transits from stow. A request is refused rather than executed with a
predicted clash. The finished program is audited once more as it will be
executed (both arms, every segment).
"""
from collections import Counter
from dataclasses import dataclass
from math import atan2, ceil, cos, pi, sin

import numpy as np

from robot import home_domain as domain, home_motion as motion

from . import kin
from .plan import Context, Planner, WEIGHT, relative
from .program import Program, smooth
from .world import World, settings

NEAR = .0025          # fingers working beside the carton or the support
CARRY = .006          # carried carton against the room
FLOOR = .004          # smallest transit clearance accepted when nothing better exists
SUPPORTS = ("surface", "draining_board", "basin")
LOW = .058            # TCP of the lower hold above the carton base (pads 6 mm above the support)
SPLIT = .116          # height between the holds: 104 mm pads and 12 mm between the pad sets
FORCE = 12.           # N per jaw, one value for every carton (no use of the true mass or friction)
CLOSE_RATE = .015     # modelled jaw slide speeds per finger, m/s
OPEN_RATE = .021
STANDOFF = .007       # carrier front face to the near carton face in a hold (tracking allowance)
REACH_MARGIN = .012   # joint-range and reach slack demanded of the two-hand key pose
NARROW = 1.02         # aisle below which the stretched-arm stops are tried first
# Search rounds: (both elbows outward, share of the budget one stop may use, share in total).
ROUNDS = ((True, .08, .45), (True, None, .60), (False, None, 1.))
STAGES = ("stop", "pick", "meet", "exchange", "present", "place", "transfer", "reach", "ready", "retire", "audit")


def inclined(center, hk, xc, pitch, phi):
    """TCP pose whose pad line crosses the vertical through ``center`` at height hk, hand-x xc."""
    u = np.array([cos(pitch) * cos(phi), cos(pitch) * sin(phi), -sin(pitch)])
    tcp = np.array([center[0], center[1], center[2] + hk]) + (.155 - xc) * u
    return np.r_[tcp, phi, pitch, 0.]


def shifted(pose, along):
    out = np.array(pose, dtype=float)
    out[:3] += along
    return out


def heading(pose):
    return np.array([cos(pose[3]), sin(pose[3]), 0.])


def distinct(start, poses):
    """Drop way poses that repeat the pose before them."""
    out, last = [], start
    for pose in poses:
        if not np.allclose(pose, last, atol=1e-6):
            out.append(pose)
        last = pose
    return out


def goal_point(d):
    point, _ = motion.destination(d)
    point = np.array(point, dtype=float)
    point[0] += d["drive"]
    return point


class HandWorld(World):
    """Planning copy in which ``closed`` may name the shut hands one by one.

    ``closed=True`` keeps the inherited meaning (every holding hand is shut). A string such
    as ``"a"`` says that A is shut on the carton while another holding hand (B, arriving with
    open jaws) must still keep the entry clearance beside the faces it is going to pinch.

    Nothing of the shared clearance rules is repeated here: a mixed state is two passes of
    the shared routine over one set of measured distances, the first with every holding hand
    shut, the second with only the open hands holding and their tips held to the entry rule.
    """

    def clearance(self, held="", touching=(), ignore_article=False, carried=False, closed=False, graze=()):
        if not isinstance(closed, str):
            return super().clearance(held, touching, ignore_article, carried, bool(closed), graze)
        arriving = "".join(tag for tag in held if tag not in closed)
        if not arriving or arriving == held:
            return super().clearance(held, touching, ignore_article, carried, not arriving, graze)
        found = self.contacts()
        self.contacts = lambda: found               # both passes read the same distances
        try:
            room, own, grasp, pair = super().clearance(held, touching, ignore_article, carried, True, graze)
            own_pair, grasp_pair = self.own_pair, self.grasp_pair
            tips = super().clearance(arriving, touching, ignore_article, carried, False, graze)[2]
            self.checks -= 1
            if tips < grasp:
                grasp, grasp_pair = tips, self.grasp_pair
            self.own_pair, self.grasp_pair = own_pair, grasp_pair
        finally:
            del self.contacts
        return room, own, grasp, pair


@dataclass(frozen=True)
class Hold:
    """Level side pinch of the carton: hand heading = carton heading + k quarter turns."""
    k: int
    hk: float       # TCP above the carton base
    xc: float       # wrist pitch axis to the carton axis, along the hand
    width: float    # carton extent between the pads

    def pose(self, base_point, hand_heading):
        return inclined(base_point, self.hk, self.xc, 0., hand_heading)

    def carton_heading(self, hand_heading):
        return hand_heading - self.k * pi / 2.


def hold(d, k, hk, standoff=STANDOFF):
    a, b, _, _ = d["dims"]
    length, width = (a, b) if k % 2 == 0 else (b, a)
    # Carrier front face 121.4 mm from the wrist axis; keep ``standoff`` to the near carton face.
    xc = float(np.clip(.5 * length + .1214 + standoff, .150, .179))
    return Hold(k, hk, xc, width)


class Handoff:
    def __init__(self, case, room, need=.008, margin=.012, seed=0, budget=4000, checks=120000, extra=50000,
                 force=FORCE, low=LOW, split=SPLIT, slack=0., across=False):
        self.case = case
        self.turns = (0, -1, 1) if not across else (-1, 1, 0)       # ``across``: hand A first tries the wide side of the carton, so that B, which comes when nobody can feel or
                                                                    # see where in A's hand the carton sits, closes on the narrow one (score/controllers.py, off by default)
        self.room = room
        self.c = settings(case, room)
        self.near, self.carry = NEAR + slack, CARRY + slack     # m, ``slack``: clearance beyond the usual, everywhere (control/roomy.py)
        self.standoff = STANDOFF + min(slack, .005)
        self.w = HandWorld(self.c, margin + slack)
        self.p = Planner(self.w, need=need + slack, seed=seed)
        self.p.grasp += slack
        self.budget = budget
        self.limit = checks      # clearance queries allowed in pass one
        self.extra = extra       # and added for the tree searches of pass two
        self.force = force
        self.low, self.high = low, low + split
        self.log = Counter()
        self.witness = {s: Counter() for s in STAGES}
        self.tried = 0
        d = room
        a, b, h, _ = d["dims"]
        self.gap = float(min(.104, max(a, b) + .030))
        self.cache = {}

    # --- bookkeeping -------------------------------------------------------
    def reject(self, stage, why=None):
        self.log[stage] += 1
        if why is not None:
            self.witness[stage][str(tuple(why)) if not isinstance(why, str) else why] += 1
        return None

    def spent(self):
        return self.p.calls > self.limit

    def summary(self):
        deepest = next((s for s in reversed(STAGES) if self.log[s]), None)
        return dict(tried=self.tried, stages={s: self.log[s] for s in STAGES if self.log[s]}, deepest=deepest,
                    witnesses={s: dict(self.witness[s].most_common(4)) for s in STAGES if self.witness[s]})

    def stops(self):
        """Base stops relative to the requested one, never behind the start.

        The inherited stops stand close. Standing back stretches both arms, which draws the
        elbows in between the side returns: three more stops put the carton .80, .86 and .89 m
        ahead (the outward elbow clears a .93 m aisle from about .86 m). Below ``NARROW`` between
        the returns the far stops come first, otherwise the near ones.
        """
        d = self.room
        close = domain.offsets(d)[1]
        near = [close, round(.5 * close, 7), 0., -.07, -.14]
        far = []
        for ahead in (.86, .89, .80):
            shift = max(round(d["x"] - ahead, 7), -d["drive"])
            if all(abs(shift - other) >= .02 for other in near + far):
                far.append(shift)
        out = far + near if d["aisle"] < NARROW else near + far
        return [shift for shift in out if d["drive"] + shift >= -1e-9]

    def both(self, qa, qb):
        return np.stack([qa, qb])

    def heights(self, role):
        """(A, B) hold heights. Role "high" has A above B."""
        return (self.high, self.low) if role == "high" else (self.low, self.high)

    def gaps(self, a=None, b=None):
        return (self.gap if a is None else a, self.gap if b is None else b)

    def backs(self, arm, pose, where, branch, distances):
        """Reachable poses straight behind ``pose`` along the hand."""
        u = heading(pose)
        out = []
        for back in distances:
            cand = shifted(pose, -back * u)
            if kin.inverse(arm, cand, where, branch)[1] >= 0.:
                out.append(cand)
        return out

    # --- A takes the carton from the support -------------------------------
    def picks(self, shift, role):
        key = ("pick", shift, role)
        if key in self.cache:
            return self.cache[key]
        w, p, d = self.w, self.p, self.room
        base = d["drive"] + shift
        where = (base, 0., 0.)
        origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        arm = w.arms["a"]
        stow_b = w.stow["b"]
        ctx = Context(base=base, gaps=self.gaps(), held="a")
        out = []
        for k in self.turns:
            phi = float(kin.wrap(d["yaw"] + k * pi / 2.))
            if abs(phi) > 1.9:
                continue
            h = hold(d, k, self.heights(role)[0], self.standoff)
            grip = h.pose(origin, phi)
            for branch in (1, -1):
                q, margin = kin.inverse(arm, grip, where, branch)
                if margin < 0.:
                    self.reject("pick", "reach")
                    continue
                c, pair, fixed = p.clearance(ctx, self.both(q, stow_b))
                if not fixed or c < self.near:
                    self.reject("pick", pair)
                    continue
                pre = why = None
                for cand in self.backs(arm, grip, where, branch, (.095, .125, .07)):
                    ok, _, why, q_grip = p.line(ctx, "a", cand, grip, branch, stow_b, need=self.near)
                    if ok:
                        pre = cand
                        break
                if pre is None:
                    self.reject("pick", why or "reach")
                    continue
                out.append(dict(k=k, hold=h, branch=branch, phi=phi, grip=grip, pre=pre, q_grip=q_grip,
                                attach=relative(w, "a", q_grip, base), shift=shift, role=role))
        self.cache[key] = out
        return out

    # --- the two-hand key pose ----------------------------------------------
    def meeting_grid(self, shift, role):
        """Candidate carton positions (base point of the carton) and A headings, cheapest first."""
        d = self.room
        base = d["drive"] + shift
        x_art = d["x"] - shift                      # carton ahead of the base reference at this stop
        nominal = float(np.clip(x_art - .06, .40, .58))
        top = max(self.heights(role))
        out = []
        for dx in (0., -.05, .05, -.10, .10, -.15, .15, .20, .25):
            xm = nominal + dx
            if not .30 <= xm <= x_art + .02:
                continue
            for ym in (0., -.04, .04, -.08, .08):
                for dz in (.06, .09, .045, .13, .17, .22, .27, .32):
                    if d["z"] + dz + top > 1.292:
                        continue
                    for n, (phi_a, rel) in enumerate(((-pi / 4., 1), (-pi / 2., 2), (-pi / 3., 1), (-pi / 6., 1),
                                                      (0., 1), (-pi / 2., 1))):
                        cost = abs(dx) + 1.5 * abs(ym) + .6 * abs(dz - .06) + .012 * n
                        out.append((cost, base + xm, ym, d["z"] + dz, phi_a, rel))
        out.sort(key=lambda z: z[0])
        return out

    def meets(self, pick, branch_b, keep=5, look=700, trials=36):
        """Two-hand key poses for one A hold and one B elbow branch, ranked by clearance then by cost.

        Only poses whose exchange is possible count: B's straight approach onto the held carton
        and A's straight retreat from it. In a narrow aisle the nearest free key poses all fail
        there for one reason (a hand cannot back away sideways), so the walk goes on past them.
        """
        key = ("meet", pick["shift"], pick["role"], pick["k"], pick["branch"], branch_b)
        if key in self.cache:
            return self.cache[key]
        w, p, d = self.w, self.p, self.room
        shift, role = pick["shift"], pick["role"]
        base = d["drive"] + shift
        where = (base, 0., 0.)
        ha = pick["hold"]
        good, fair = [], []
        seen = tested = 0
        for cost, xm, ym, zm, phi_a, rel in self.meeting_grid(shift, role):
            if len(good) >= keep or seen >= look or tested >= trials or self.spent():
                break
            point = np.array([xm, ym, zm])
            hb = hold(d, pick["k"] + rel, self.heights(role)[1], self.standoff)
            pose_a = ha.pose(point, phi_a)
            pose_b = hb.pose(point, phi_a + rel * pi / 2.)
            qa, ma = kin.inverse(w.arms["a"], pose_a, where, pick["branch"])
            if ma < REACH_MARGIN:
                continue
            qb, mb = kin.inverse(w.arms["b"], pose_b, where, branch_b)
            if mb < REACH_MARGIN:
                continue
            seen += 1
            ctx = Context(base=base, gaps=self.gaps(a=ha.width), held="ab", closed="a", attach=(pick["attach"],))
            c, pair, fixed = p.clearance(ctx, self.both(qa, qb))
            if fixed and c >= self.carry:
                # Both hands shut on the carton: the two pad sets must still be apart.
                _, pair, fixed = p.clearance(ctx.moved(gaps=(ha.width, hb.width), closed="ab"), self.both(qa, qb))
            if not fixed or c < self.carry:
                self.reject("meet", pair)
                continue
            m = dict(point=point, phi_a=phi_a, rel=rel, hold_b=hb, pose_a=pose_a, pose_b=pose_b, qa=qa, qb=qb,
                     branch_b=branch_b, clearance=c, cost=cost, ctx=ctx, pick=pick)
            tested += 1
            if self.exchange(m):
                (good if c >= p.need else fair).append(m)
        out = good + sorted(fair, key=lambda m: -m["clearance"])[:keep]
        self.cache[key] = out
        return out

    def exchange(self, m):
        """B's straight approach onto the held carton and A's retreat from the carton held by B."""
        if "exchange" in m:
            return m["exchange"]
        w, p, d = self.w, self.p, self.room
        pick = m["pick"]
        base = d["drive"] + pick["shift"]
        where = (base, 0., 0.)
        m["exchange"] = False
        pre_b = why = None
        # The nose is 56 mm past the near carton face in the hold: 68 mm back is the shortest entry.
        for cand in self.backs(w.arms["b"], m["pose_b"], where, m["branch_b"], (.105, .08, .135, .068)):
            ok, _, why, _ = p.line(m["ctx"], "b", cand, m["pose_b"], m["branch_b"], m["qa"], need=self.near)
            if ok:
                pre_b = cand
                break
        if pre_b is None:
            return self.reject("exchange", why or "reach") or False
        p.apply(m["ctx"], self.both(m["qa"], m["qb"]))
        pose = w.v.qpos[w.obj_q:w.obj_q + 7].copy()
        attach_b = relative(w, "b", m["qb"], base, pose)
        hb = m["hold_b"]
        ctx = Context(base=base, gaps=self.gaps(b=hb.width), held="ab", closed="b", attach=(attach_b,))
        back_a = q_back = None
        for cand in self.backs(w.arms["a"], m["pose_a"], where, pick["branch"], (.115, .09, .145, .068)):
            ok, _, why, q_back = p.line(ctx, "a", m["pose_a"], cand, pick["branch"], m["qb"], need=self.near)
            if ok:
                back_a = cand
                break
        if back_a is None:
            return self.reject("exchange", why or "reach") or False
        q_pre_b, _ = kin.inverse(w.arms["b"], pre_b, where, m["branch_b"])
        m.update(pre_b=pre_b, q_pre_b=q_pre_b, back_a=back_a, q_back_a=q_back, attach_b=attach_b, ctx_b=ctx)
        m["exchange"] = True
        return True

    # --- A carries the carton to the key pose --------------------------------
    def present(self, m):
        if "legs_a" in m:
            return m["legs_a"]
        w, p, d = self.w, self.p, self.room
        pick = m["pick"]
        base = d["drive"] + pick["shift"]
        stow_b = w.stow["b"]
        grip, end = pick["grip"], m["pose_a"]
        carry = Context(base=base, gaps=self.gaps(a=pick["hold"].width), held="a", closed="a",
                        attach=(pick["attach"],), touching=SUPPORTS)
        free = carry.moved(touching=())
        m["legs_a"] = None
        why = None
        for up in (.03, .058, .012, .09):
            first = shifted(grip, (0., 0., up))
            level = np.array(end)
            level[2] = first[2]
            back = np.array(first)
            back[0] = end[0]
            options = [[first, end], [first, level, end], [first, back, end]]
            for legs in options:
                pts = [grip, *legs]
                worst = w.margin
                for n, (u, v) in enumerate(zip(pts, pts[1:])):
                    if np.allclose(u, v, atol=1e-6):
                        continue
                    ok, c, why, _ = p.line(carry if n == 0 else free, "a", u, v, pick["branch"], stow_b,
                                           need=self.near if n == 0 else self.carry)
                    if not ok:
                        break
                    if n:
                        worst = min(worst, c)
                else:
                    m["legs_a"] = (distinct(grip, legs), worst, up)
                    return m["legs_a"]
        return self.reject("present", why)

    def routes(self, q0, q1, i):
        """Structured joint routes for one arm between a stowed and a working pose.

        The shared planner already tries lift, planform and wrist in several orders. These add
        the orders that keep the elbow above the side returns while it swings in: turn the hand
        level and swing at the starting height, lower last (and the mirror image for leaving).
        """
        out = []
        for order in (((4, 5), (1, 2, 3), (0,)), ((1, 2, 3), (4, 5), (0,)), ((4, 5), (1, 2), (0, 3)),
                      ((0,), (4, 5), (1, 2, 3)), ((1, 2), (0, 4, 5), (3,))):
            q, way = q0, []
            for group in order[:-1]:
                q = q.copy()
                q[i, list(group)] = q1[i, list(group)]
                way.append(q)
            out.append(way)
        return out

    def column(self, ctx, q0, q1, i, tries=40, calls=1800):
        """Route between a pose high above the furniture and a working pose low between it.

        In a narrow aisle the stowed elbow is outside the side returns and the working pose is
        under the wall cabinet or under the other arm, so neither "lower first" nor "swing first"
        is free. Fold the arm high up to a planform that fits between the returns in front of
        the cabinet, level the hand, come straight down, then slide to the working pose at the
        working height with the hand heading kept. Candidate planforms are tried nearest first.
        Returns ``(waypoints, clearance)`` or None.
        """
        p = self.p
        down = q0[i, 0] >= q1[i, 0]
        top, work = (q0, q1) if down else (q1, q0)
        if top[i, 0] - work[i, 0] < .10:
            return None
        s1, s2, s3 = work[i, 1:4]
        course = s1 + s2 + s3
        sign = 1. if s2 >= 0. else -1.
        cands = []
        for a in np.arange(-2.4, 2.41, .3):
            for b in np.arange(.45, 2.71, .3):
                yaw = float(kin.wrap(course - a - sign * b))
                if abs(yaw) > p.high[i, 3] - .05:
                    continue
                cost = float(np.max(np.abs(np.array([a - s1, sign * b - s2, yaw - s3])) * WEIGHT[1:4]))
                cands.append((cost, a, sign * b, yaw))
        cands.sort()
        best = None
        start = p.calls
        for _, a, b, yaw in cands[:tries]:
            if p.calls - start > calls:
                break
            low = work.copy()
            low[i, 1:4] = a, b, yaw
            if not p.ok(ctx, low, FLOOR):
                continue
            ok, c_slide, _ = p.edge(ctx, low, work, FLOOR, report=True)
            if not ok:
                continue
            high = low.copy()
            high[i, 0] = top[i, 0]
            if not p.ok(ctx, high, FLOOR):
                continue
            ok, c_fall, _ = p.edge(ctx, high, low, FLOOR, report=True)
            if not ok:
                continue
            fold = top.copy()                 # planform first, hand still as stowed
            fold[i, 1:4] = a, b, yaw
            turn = top.copy()                 # hand first, planform still as stowed
            turn[i, 4:] = high[i, 4:]
            for way in ([], [fold], [turn]):
                pts = [top, *way, high]
                worst = min(c_slide, c_fall)
                for u, v in zip(pts, pts[1:]):
                    ok, c, _ = p.edge(ctx, u, v, FLOOR, report=True)
                    if not ok:
                        worst = None
                        break
                    worst = min(worst, c)
                if worst is None:
                    continue
                if best is None or worst > best[1]:
                    best = ([*pts, low, work], worst)
                break
            if best is not None and best[1] >= p.need:
                break
        if best is None:
            return None
        return (best[0] if down else best[0][::-1]), best[1]

    def transit(self, ctx, q0, q1, tag, deep=False):
        """Joint path for one arm and its clearance: straight, structured routes, a descent in a
        free column, and only when ``deep`` a tree search. The first route with the full transit
        clearance wins, otherwise the roomiest one above the floor."""
        p = self.p
        i = "ab".index(tag)
        if not (p.ok(ctx, q0, FLOOR) and p.ok(ctx, q1, FLOOR)):
            return None
        best = None
        for way in [[]] + p.detours(q0, q1, [i]) + self.routes(q0, q1, i):
            pts = [q0, *way, q1]
            worst = self.w.margin
            for u, v in zip(pts, pts[1:]):
                if np.array_equal(u, v):
                    continue
                ok, c, _ = p.edge(ctx, u, v, FLOOR, report=True)
                if not ok:
                    worst = None
                    break
                worst = min(worst, c)
            if worst is None:
                continue
            if best is None or worst > best[1]:
                best = (pts, worst)
            if worst >= p.need:
                break
        if best is None:
            best = self.column(ctx, q0, q1, i)
        if best is None and deep:
            path = p.connect(ctx, q0, q1, tags=tag, budget=self.budget, need=FLOOR)
            if path is not None:
                best = (path, min(p.edge(ctx, u, v, FLOOR, report=True)[1] for u, v in zip(path, path[1:])))
        return best

    def ready(self, m, deep=False):
        """B from stow to its place behind the carton while A holds it at the key pose."""
        if m.get("path_b") is not None or m.get("ready_tried", -1) >= int(deep):
            return m.get("path_b")
        w, d = self.w, self.room
        pick = m["pick"]
        base = d["drive"] + pick["shift"]
        ctx = Context(base=base, gaps=self.gaps(a=pick["hold"].width), held="a", closed="a",
                      attach=(pick["attach"],))
        m["ready_tried"] = int(deep)
        m["path_b"] = self.transit(ctx, self.both(m["qa"], w.stow["b"]), self.both(m["qa"], m["q_pre_b"]), "b", deep)
        if m["path_b"] is None:
            self.reject("ready", "search" if deep else "routes")
        return m["path_b"]

    # --- B sets the carton down ------------------------------------------------
    def places(self, shift, role, k, branch):
        key = ("place", shift, role, k % 2, branch)
        if key in self.cache:
            return self.cache[key]
        w, p, d = self.w, self.p, self.room
        base = d["drive"] + shift
        where = (base, 0., 0.)
        goal = goal_point(d)
        arm = w.arms["b"]
        stow_a = w.stow["a"]
        hb = hold(d, k, self.heights(role)[1], self.standoff)
        home = w.obj_home
        out = []
        for phi in (0., .33, -.33, .66, -.66, 1.0, -1.0, 1.35):
            put = hb.pose(goal, phi)
            q, margin = kin.inverse(arm, put, where, branch)
            if margin < 0.:
                self.reject("place", "reach")
                continue
            yaw = hb.carton_heading(phi)
            rest = np.array([goal[0], goal[1], goal[2] + (home[2] - d["z"]), cos(.5 * yaw), 0., 0., sin(.5 * yaw)])
            ctx = Context(base=base, gaps=self.gaps(), held="b", article=tuple(rest))
            c, pair, fixed = p.clearance(ctx, self.both(stow_a, q))
            if not fixed or c < self.near:
                self.reject("place", pair)
                continue
            away = why = None
            for cand in self.backs(arm, put, where, branch, (.095, .075)):
                ok, _, why, _ = p.line(ctx, "b", put, cand, branch, stow_a, need=self.near)
                if ok:
                    away = cand
                    break
            if away is None:
                self.reject("place", why or "reach")
                continue
            out.append(dict(phi=phi, put=put, away=away, ctx=ctx, hold=hb))
            if len(out) >= 4:
                break
        self.cache[key] = out
        return out

    def retire(self, m, deep=False):
        """A from its retreat beside the carton back to stow while B holds the carton still."""
        if m.get("path_r") is not None or m.get("retire_tried", -1) >= int(deep):
            return m.get("path_r")
        w = self.w
        ctx = m["ctx_b"].moved(held="b")
        m["retire_tried"] = int(deep)
        m["path_r"] = self.transit(ctx, self.both(m["q_back_a"], m["qb"]), self.both(w.stow["a"], m["qb"]), "a", deep)
        if m["path_r"] is None:
            self.reject("retire", "search" if deep else "routes")
        return m["path_r"]

    def transfer(self, m, place, other):
        """B's carry to the goal, placement and withdrawal with A resting at joint values ``other``."""
        w, p, d = self.w, self.p, self.room
        pick = m["pick"]
        base = d["drive"] + pick["shift"]
        branch = m["branch_b"]
        start, put = m["pose_b"], place["put"]
        carry = m["ctx_b"].moved(held="b", touching=SUPPORTS)
        free = carry.moved(touching=())
        why = None
        for over in (.03, .058, .012):
            above = shifted(put, (0., 0., over))
            level = np.array(above)
            level[2] = start[2]
            side = np.array(above)
            side[0] = start[0]
            for legs in ([above], [level, above], [side, above]):
                pts = [start, *legs, put]
                worst = w.margin
                last = len(pts) - 2
                for n, (u, v) in enumerate(zip(pts, pts[1:])):
                    if np.allclose(u, v, atol=1e-6):
                        continue
                    ok, c, why, _ = p.line(carry if n == last else free, "b", u, v, branch, other,
                                           need=self.near if n == last else self.carry)
                    if not ok:
                        break
                    if n != last:
                        worst = min(worst, c)
                else:
                    ok, _, why, _ = p.line(place["ctx"], "b", put, place["away"], branch, other, need=self.near)
                    if ok:
                        return distinct(start, legs), worst, over
                    break
        return self.reject("transfer", why)

    def reach(self, pick, deep=False):
        """A from stow to the pose behind the carton, B stowed."""
        if pick.get("path_a") is not None or pick.get("reach_tried", -1) >= int(deep):
            return pick.get("path_a")
        w, d = self.w, self.room
        base = d["drive"] + pick["shift"]
        free = Context(base=base, gaps=self.gaps())
        q_pre, _ = kin.inverse(w.arms["a"], pick["pre"], (base, 0., 0.), pick["branch"])
        pick["reach_tried"] = int(deep)
        pick["path_a"] = self.transit(free, self.both(w.stow["a"], w.stow["b"]), self.both(q_pre, w.stow["b"]), "a",
                                      deep)
        if pick["path_a"] is None:
            self.reject("reach", "search" if deep else "routes")
        return pick["path_a"]

    # --- search ------------------------------------------------------------------
    def complete(self, pick, m):
        """Everything of one action that needs straight-line checks only, or None."""
        if not self.exchange(m) or self.present(m) is None:
            return None
        w = self.w
        # A waits beside the exchange if B can leave past it, else it stows first.
        for retired, other in ((False, m["q_back_a"]), (True, w.stow["a"])):
            for place in self.places(pick["shift"], pick["role"], m["hold_b"].k, m["branch_b"]):
                moved = self.transfer(m, place, other)
                if moved is not None:
                    return pick, m, place, moved, retired
        return None

    def plan(self):
        """Cheapest complete action first.

        Pass one uses straight lines and structured joint routes only. Its first round walks
        every stop with both elbows outward (the arms then stay on their own sides and never
        cross) and moves on when a stop has used its share of the budget, the second finishes
        what was cut short, the third admits inward elbows. The first action that keeps the full
        transit clearance is returned. Actions complete except for a transit wait for pass two,
        a tree search.
        """
        d, w, p = self.room, self.w, self.p
        best = None
        settle = 0
        waiting = []
        stow = self.both(w.stow["a"], w.stow["b"])
        stops = []
        for shift in self.stops():
            if p.ok(Context(base=d["drive"] + shift), stow, FLOOR):
                stops.append(shift)
            else:
                self.reject("stop")
        budget = self.limit
        done = set()
        for outward, cap, share in ROUNDS:
            self.limit = share * budget
            for shift in stops:
                start = p.calls

                def over():
                    return (self.spent() or (cap is not None and p.calls - start > cap * budget)
                            or (best is not None and p.calls > settle))

                for role in ("high", "low"):
                    for pick in self.picks(shift, role):
                        for branch_b in (1, -1):
                            if outward != (pick["branch"] == 1 and branch_b == 1) or over():
                                continue
                            for n, m in enumerate(self.meets(pick, branch_b)):
                                key = (shift, role, pick["k"], pick["branch"], branch_b, n)
                                if key in done:
                                    continue
                                if over():
                                    break
                                done.add(key)
                                self.tried += 1
                                found = self.complete(pick, m)
                                if found is None:
                                    continue
                                if self.reach(pick) is None or self.ready(m) is None or (
                                        found[4] and self.retire(m) is None):
                                    waiting.append(found)
                                    continue
                                prog = self.program(*found)
                                if prog is None:
                                    continue
                                if best is None:
                                    settle = p.calls + 15000     # a little more search for a roomier action
                                if best is None or prog.screen > best.screen:
                                    best = prog
                                if prog.screen >= p.need:
                                    return best
            if best is not None:
                return best
        self.limit = budget + self.extra
        for found in waiting:
            if self.spent():
                break
            if self.reach(found[0], deep=True) is None or self.ready(found[1], deep=True) is None:
                continue
            if found[4] and self.retire(found[1], deep=True) is None:
                continue
            prog = self.program(*found)
            if prog is not None:
                return prog
        return None

    # --- program -------------------------------------------------------------------
    def program(self, pick, m, place, moved, retired=False):
        d, w = self.room, self.w
        legs_a, c_a, up = m["legs_a"]
        path_b, c_ready = m["path_b"]
        path_a, c_reach = pick["path_a"]
        legs_b, c_b, over = moved
        clearance = float(min(c_a, c_ready, c_reach, c_b, m["clearance"]))
        if retired:
            clearance = min(clearance, float(m["path_r"][1]))
        room = domain.shift(d, pick["shift"])
        c = dict(self.c, room=room)
        base = room["drive"]
        prog = Program(c, w.arms, np.tile(w.b.d.velocity, (2, 1)), np.stack([w.stow["a"], w.stow["b"]]), primary="a")
        ba, bb = pick["branch"], m["branch_b"]
        ha, hb = pick["hold"], m["hold_b"]
        prog.gap = self.gap
        prog.effort = self.force
        prog.screen = clearance
        free = Context(base=base, gaps=self.gaps())
        enter = Context(base=base, gaps=self.gaps(), held="a")
        hold_a = Context(base=base, gaps=self.gaps(a=ha.width), held="a", closed="a", attach=(pick["attach"],))
        ctxs = []

        def add(ctx, need, name, seconds, **kw):
            prog.add(name, seconds, **kw)
            ctxs.append((ctx, need))

        shut = lambda width: max(1.70, .5 * (self.gap - width) / CLOSE_RATE + .62)
        opened = lambda width: max(1.25, .5 * (self.gap - width) / OPEN_RATE + .50)
        add(Context(base=0., gaps=self.gaps()), None, "Stand by", .4)
        add(None, None, "Approach", 1.98, base=base)
        add(free, FLOOR, "Park", .60)
        for q in path_a[1:]:
            add(free, FLOOR, "Reach", 1.2, joints={"a": q[0]})
        add(enter, self.near, "Enter", 1.5, cart={"a": (pick["grip"], ba)})
        add(None, None, "Grip", prog.shut("Grip", shut(ha.width), ha.width), grip="a")
        add(hold_a.moved(touching=SUPPORTS), self.near, "Lift", 1.55, cart={"a": (legs_a[0], ba)}, grip="a")
        for pose in legs_a[1:]:
            add(hold_a, self.carry, "Present", 1.9, cart={"a": (pose, ba)}, grip="a")
        for q in path_b[1:]:
            add(hold_a, FLOOR, "Ready", 1.2, joints={"b": q[1]}, grip="a")
        add(m["ctx"], self.near, "Receive", 1.5, cart={"b": (m["pose_b"], bb)}, grip="a")
        add(None, None, "Share", prog.shut("Share", shut(hb.width) + .12, hb.width), grip="ab")
        add(None, None, "Yield", opened(ha.width) + .11, grip="b")
        add(m["ctx_b"], self.near, "Separate", 1.44, cart={"a": (m["back_a"], ba)}, grip="b")
        hold_b = m["ctx_b"].moved(held="b")
        if retired:
            for q in m["path_r"][0][1:]:
                add(hold_b, FLOOR, "Clear", 1.2, joints={"a": q[0]}, grip="b")
        for pose in legs_b:
            add(hold_b, self.carry, "Transfer", 2.0, cart={"b": (pose, bb)}, grip="b")
        add(hold_b.moved(touching=SUPPORTS), self.near, "Place", 1.58, cart={"b": (place["put"], bb)}, grip="b")
        add(None, None, "Release", opened(hb.width))
        add(place["ctx"], self.near, "Withdraw", 1.68, cart={"b": (place["away"], bb)})
        add(place["ctx"].moved(held=""), None, "Settle", .47)
        prog.finish()
        prog.contexts = ctxs
        if not prog.check["feasible"]:
            return self.reject("audit", "reference")
        ok, worst, where = self.audit(prog)
        if not ok:
            return self.reject("audit", where)
        prog.notes = dict(prog.notes, arm="a", branch=ba, branch_b=bb, shift_mm=1000. * pick["shift"], role=pick["role"],
                          pick_turn=pick["k"], rel=m["rel"], phi_a=round(float(m["phi_a"]), 3),
                          meet=[round(float(x), 4) for x in (m["point"] - (base, 0., d["z"]))],
                          place_phi=place["phi"], lift_mm=1000. * up, over_mm=1000. * over, retired=bool(retired),
                          clearance_mm=1000. * clearance, audit_mm=1000. * worst, force_N=self.force,
                          gap_mm=1000. * self.gap)
        return prog

    def audit(self, prog, resolution=.012):
        """Dense check of the finished program as it will be executed, both arms together.

        Returns ``(ok, smallest room clearance, first offending (segment, witness))``.
        """
        p = self.p
        worst = self.w.margin
        for seg, (ctx, need) in zip(prog.segments, prog.contexts):
            if ctx is None or need is None:
                continue
            q0 = seg.joints(0., prog.arms, seg.base0)
            q1 = seg.joints(1., prog.arms, seg.base1)
            mid = seg.joints(.5, prog.arms, .5 * (seg.base0 + seg.base1))
            travel = max(np.max(np.abs(q1 - q0) * WEIGHT), 2. * np.max(np.abs(mid - q0) * WEIGHT),
                         2. * np.max(np.abs(q1 - mid) * WEIGHT))
            n = max(1, int(ceil(travel / resolution)))
            for j in range(n + 1):
                s = j / n
                q = seg.joints(s, prog.arms, seg.base0 + s * (seg.base1 - seg.base0))
                c, pair, fixed = p.clearance(ctx.moved(base=float(seg.base0 + s * (seg.base1 - seg.base0))), q)
                if not fixed or c < need - 1e-9:
                    return False, float(c if fixed else -1.), (seg.name, *(pair or ()))
                worst = min(worst, c)
        return True, float(worst), None


def make(case, room, **options):
    return Handoff(case, room, seed=case.get("seed", 0), **options)
