"""Grasp a cleaning implement resting on the worktop, press it down and wipe (scrubber, palm brush).

The scorer (``robot.home.Task``) credits the article's travel along world x between
consecutive 200 Hz samples of phase "Wipe" in which both pads hold the handle and the
worktop load is 2-18 N. It needs 120 mm of such travel, a peak of at most 30 N, an
unsupported rise of 40 mm for 50 ms before the stroke and the article back within 25 mm
of where it stood. The stroke direction, its split around the start point and the number
of passes are free, so they are chosen here by clearance: under a wall unit the hand is
inclined or horizontal, beside a canister the stroke runs to the free side.

Every candidate (base stop, arm, elbow branch, grasp, lift route, stroke) is validated
densely on the kinematic planning copy before anything moves; a request without a
clash-free candidate is refused.

Palm brush: the bristle bundles are sprung, so a fixed descent below the grip height holds
the band open loop.

Scrubber: the block is rigid. Two properties of the unchanged contact model decide the
stroke (measured, see ``.local/fable/notes/wipe.md``):

* a sliding rigid block is pushed up by a normal force that grows with sliding speed; above
  a speed proportional to the press force the block floats at zero penetration and the
  load flickers between 0 and single-step spikes. The stroke therefore runs at a constant
  low speed chosen from the article mass;
* the pads creep on the block under shear, so a fixed hand height loses the press within
  seconds. The lift setpoint is therefore trimmed from the wrist force reading (the same
  100 Hz, 0.1 N, noisy channel the inherited regulator used), tared with the block in the air.
"""
from collections import Counter, deque
from dataclasses import replace
from math import ceil, cos, pi

import numpy as np

from robot import home_domain as domain

from . import kin
from .plan import Context, relative
from .program import Program, smooth, smooth_rate
from .skills import FLOOR, SUPPORTS, Grasp, PickPlace, azimuths, inclined, shifted

DOWN = pi / 2.
STAGES = ("reach", "fit", "stop", "enter", "lift", "stroke", "withdraw", "transit")
RISE = .046           # scored unsupported rise is 40 mm
SIDE = .005           # clearance of the hand and the implement beside obstacles during the stroke
RETREAT = .064        # scored retreat after release is 60 mm
SAFE = .006           # moves with less planned clearance than this run SLOW times longer: in the
SLOW = 2.5            # delayed mode the joints trail a 1.5 s move by 1.5-2.6 mm at the forearm
PASSES = 12           # most stroke ends in one program
HOVER = .0025         # height above the grip pose at which the wrist reading is tared
SLIDE = 15300.        # N s/m per (kg of block x floor friction): measured speed-dependent lift
BRUSH_SPEED = .060    # m/s, constant: load spikes of the sliding bristle bundles grow with speed
                      # (peak 20.6 N at 130 mm/s, 14.2 N at 60 mm/s in the worst of the runs tried),
                      # while the time spent sliding should be short (rare contact-routine glitch)
ACROSS = .25          # |cos(heading)| below which a brush pinch closes along the stroke
ROUGH = .64           # floor friction assumed when choosing the stroke speed (never read from the scene)


def ramp(u, r):
    """Unit move with smooth ends of fraction ``r`` and a constant-speed middle: (s, ds/du)."""
    top = 1. / (1. - r)
    if u < r:
        x = u / r
        return top * r * (x ** 3 - .5 * x ** 4), top * (3. * x * x - 2. * x ** 3)
    if u > 1. - r:
        x = (1. - u) / r
        return 1. - top * r * (x ** 3 - .5 * x ** 4), top * (3. * x * x - 2. * x ** 3)
    return top * (u - .5 * r), top


class WipeProgram(Program):
    """Program whose marked segments move at constant speed, with an optional setpoint trim."""

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.ramps = {}
        self.feedback = None

    def constant(self, r=.10):
        """Mark the last added segment as a constant-speed move with blend fraction ``r``."""
        self.ramps[len(self.segments) - 1] = r

    def at(self, t):
        i = self.index(t)
        seg = self.segments[i]
        h = seg.t1 - seg.t0
        u = min(1., max(0., (t - seg.t0) / h))
        s, rate = ramp(u, self.ramps[i]) if i in self.ramps else (smooth(u), smooth_rate(u))
        base = seg.base0 + s * (seg.base1 - seg.base0)
        return seg.name, seg.joints(s, self.arms, base), base, (seg.base1 - seg.base0) * rate / h, seg.grip


class Regulator:
    """Trim the lift setpoint of one arm so the worktop reaction follows a target.

    The reaction is the tared vertical wrist force: sampled at 100 Hz, with 0.15 N noise,
    0.1 N quantization and a first-order filter (as ``robot.counter.Pressure``), read
    ``delay`` control ticks late in the delayed execution mode. Integral action only, with a
    dead band so the 0.5 mm lift play is not hunted, a rate limit and a travel limit.
    """

    def __init__(self, tag, seed, target=7., band=1., gain=.0004, rate=.0012, down=.006, rest=1.2):
        self.i = "ab".index(tag)
        self.seed = seed
        self.target, self.band, self.gain, self.rate, self.down, self.rest = target, band, gain, rate, down, rest
        self.reset()

    def reset(self):
        self.rng = np.random.default_rng([self.seed, 4471])
        self.z = self.force = 0.
        self.next = self.last = 0.
        self.tare = []
        self.zero = None
        self.queue = deque()
        self.fade = None
        self.log = []

    def __call__(self, t, phase, goals, servo, mon):
        if t < self.last - 1e-9:
            self.reset()
        self.last = t
        self.queue.append(float(mon.forces[self.i][2]))
        if len(self.queue) > getattr(servo, "delay", 0) + 1:
            self.queue.popleft()
        if t + 1e-7 >= self.next:
            self.next += .01
            reading = self.queue[0]
            if phase == "Tare":
                self.tare.append(reading)
            elif self.tare and phase in ("Press", "Wipe", "Place"):
                if self.zero is None:
                    self.zero = float(np.mean(self.tare[len(self.tare) // 3:]))
                obs = round((self.zero - reading + .15 * self.rng.standard_normal()) * 10.) / 10.
                self.force += .28 * (obs - self.force)
                target, band = (self.target, self.band) if phase != "Place" else (self.rest, .4)
                error = self.force - target
                error = 0. if abs(error) <= band else error - np.sign(error) * band
                speed = min(self.rate, max(-self.rate, self.gain * error))
                self.z = min(.002, max(-self.down, self.z + .01 * speed))
                if len(self.log) < 4000:
                    self.log.append((round(t, 3), round(self.force, 2), round(1000. * self.z, 3)))
            elif phase in ("Withdraw", "Settle"):
                if self.fade is None:
                    self.fade = (t, self.z)
                self.z = self.fade[1] * max(0., 1. - (t - self.fade[0]) / 1.2)
        if not self.z:
            return goals
        goals = np.array(goals, dtype=float)
        goals[self.i, 0] += self.z
        return goals


OVER, UP = .016, .014   # m between the open hand and the wet stock below it: 6 for hands that are too low, 3 for the zeros of the joints, 6 for a brush that the first finger tips by 4 degrees. m, most
ROOMY = .010            # m, a way to such a hold that is narrower is none


def raised(d, origin, grasps):
    """The inclined and level pinches on a brush, so much higher that the open hand stays OVER above the stock. The dry part of the handle begins only 19% of the height above the stock (15 to 20 mm),
    so the pads lose nothing of it by that: the usual level hold has its lower edge 2.5 or 5.5 mm above the stock, beside a neck that it can't touch. A hand 10 mm to the side pushes the brush with one
    finger until the other arrives: it tips by 4 degrees, and the rim of its stock rises by 6 mm. Without the shallowest level hold (179): the handle lies 24 mm in front of the TCP there, and pads
    that reach 15 squeeze it out if it lies 10 farther."""
    out = []
    for g in grasps:
        up = round(min(UP, OVER - g.tcp[2] - lowest(kin.hand_axes(g.tcp)) + origin[2] + .406 * d["dims"][2]), 4)
        if not g.family.startswith("top") and not g.family.endswith("x179"):
            name = f"o{1e3 * up:.0f}" if up > .0005 else ""
            out.append(replace(g, label=name + g.label, family=name + g.family, tcp=shifted(g.tcp, (0., 0., max(up, 0.)))))
    return out


def lowest(R):
    """Height of the lowest corner of the finger faces from the TCP, m, below 0: nose and pads."""
    return min(R[2] @ (x, 0., s * z) for x, z in ((.029, .032), (.015, .052)) for s in (-1, 1))


def brush_grasps(d, origin, yaws, force=9.):
    """Pinches on the dry handle of the palm brush: top, inclined and horizontal."""
    a, _, h, _ = d["dims"]
    stock = .406 * h                          # top of the wet stock, 1.2 mm narrower than the handle
    out = []
    # Top pinch: the finger noses (29 mm beyond the TCP) stay beside the recessed neck.
    for depth in dict.fromkeys(round(x, 4) for x in (max(.0305, h - .018), h - .012, h - .006)):
        if depth - .029 < stock + .002:
            continue
        for yaw in yaws:
            name = f"top{depth * 1000:.0f}"
            out.append(Grasp(f"{name}/{yaw:+.2f}", np.array([*origin[:2], origin[2] + depth, yaw, DOWN, 0.]),
                             a, force, name))
    for pitch in (1.15, .80, .45):
        for xc, dh in ((.160, -.012), (.150, 0.), (.170, -.022)):
            for phi in yaws:
                name = f"p{pitch:.2f}x{xc * 1000:.0f}"
                out.append(Grasp(f"{name}/{phi:+.2f}", inclined(origin, h + dh, xc, pitch, phi), a, force, name))
    # Horizontal hand: the 104 mm pads stand upright, so their lower edge must stay above the stock.
    deep = float(np.clip(.5 * a + .1214 + .0045, .150, .179))     # handle against the carrier
    for hk in dict.fromkeys(round(x, 4) for x in (stock + .0545, stock + .0575)):
        for xc in dict.fromkeys((deep, max(deep, .170), .179)):
            for phi in yaws:
                name = f"side{hk * 1000:.0f}x{xc * 1000:.0f}"
                out.append(Grasp(f"{name}/{phi:+.2f}", inclined(origin, hk, xc, 0., phi), a, force, name))
    return out


def sponge_grasps(d, origin, force):
    """Pinches across the short side of the scrubbing block (yawed by d['yaw']).

    The finger noses reach 29 mm beyond the TCP. The hand sinks a few millimetres on the
    block while it presses (pad creep), so every pinch starts with the noses well above
    the worktop.
    """
    a, b, h, _ = d["dims"]
    psi = d["yaw"]
    out = []
    for flip in (0., pi):
        yaw = float(kin.wrap(psi + flip))
        if abs(yaw) > 1.75:
            continue
        for above in (.038, .041):
            name = f"top{above * 1000:.0f}"
            out.append(Grasp(f"{name}/{yaw:+.2f}", np.array([*origin[:2], origin[2] + above, yaw, DOWN, 0.]),
                             b, force, name))
        for pitch in (1.15, .80, .45):
            for xc in (.166, .174):
                name = f"p{pitch:.2f}x{xc * 1000:.0f}"
                out.append(Grasp(f"{name}/{yaw:+.2f}", inclined(origin, min(h - .004, .034) + .006, xc, pitch, yaw),
                                 b, force, name))
        for hk in (.060, .064):
            xc = float(np.clip(.5 * a + .1214 + .0045, .150, .179))
            name = f"side{hk * 1000:.0f}"
            out.append(Grasp(f"{name}/{yaw:+.2f}", inclined(origin, hk, xc, 0., yaw), b, force, name))
    return out


BESIDE = .022      # m of the upright pads that stay beside the scrubbing block when it is held higher. With 11 and 13 mm the block slid through the hand while it wiped, 7 of 8 runs
REACHED = .020      # m from the TCP to the middle of the tool. The noses end 29 mm beyond the TCP: with 24 mm and a first build 10 mm off, the tips close beyond the middle of the brush and it falls over


def lofted(grasps, up, origin, top=None):
    """Before every level or shallow pinch the same one ``up`` higher. A level hand holds with upright pads whose lower edge is planned 12 mm above the worktop, or 3 to 6 mm above the wet
    stock of a brush, and it never feels for the height: with the hands 6 mm low the pads land on it. ``top`` (m in the room): of a scrubbing block, which a level hand must not hold by
    less than BESIDE. Without it the tool is a brush, and a level hand goes no higher where it holds it farther out than REACHED."""
    out = []
    for g in grasps:
        slips = g.tcp[4] == 0. and (np.linalg.norm(g.tcp[:2] - origin[:2]) > REACHED if top is None else top - (g.tcp[2] + up - .048) < BESIDE)
        if g.tcp[4] < 1. and not slips:
            out.append(replace(g, label=g.label.replace(g.family, f"{g.family}+{1000 * up:.0f}"), family=f"{g.family}+{1000 * up:.0f}", tcp=shifted(g.tcp, (0., 0., up))))
        out.append(g)
    return out


class Wipe(PickPlace):
    """Single-arm grasp, unsupported lift, pressed strokes along x, release where it stood."""

    def __init__(self, case, room, depth=None, travel=None, pass_s=1.57, press=7., squeeze=None, speed=None,
                 regulate=None, yaws=None, firm=30., over=False, up=0., **options):
        super().__init__(case, room, **options)
        self.over = over                      # brush: only holds high above the wet stock (raised), and no narrow way to them
        self.kind = room["item"]
        brush = self.kind == "palmbrush"
        # Commanded descent of the hand below the grip height while wiping.
        self.depth = depth if depth is not None else (.0030 if brush else -.0005)
        self.travel = travel if travel is not None else (.150 if brush else .136)
        self.pass_s = pass_s
        self.press = press                    # regulated worktop reaction (N), scrubber
        self.squeeze = squeeze if squeeze is not None else 20.     # pinch force per jaw (N)
        self.firm = firm                      # pinch force (N) of a brush pinch closing across the stroke
        self.yaws = yaws
        self.up = up                          # m, a level hand is asked for so much higher first (score/controllers.py, loft; off by default)
        self.regulate = (not brush) if regulate is None else regulate
        # Constant stroke speed: half the speed at which the sliding block would float.
        self.speed = speed
        if speed is None:
            self.speed = BRUSH_SPEED if brush else .5 * press / (SLIDE * room["dims"][3] * ROUGH)
        self.witness = {s: Counter() for s in STAGES}
        self.parts = tuple(n for n, inside in zip(self.w.names, self.w.article) if inside)

    # --- candidate sets --------------------------------------------------
    def grasps(self, origin, goal=None, theta=0.):
        d = self.room
        if self.kind == "palmbrush":
            yaws = self.yaws if self.yaws is not None else [pi / 2., -pi / 2., *azimuths(d, origin, origin, 0.)]
            out = brush_grasps(d, origin, yaws, self.squeeze)
        else:
            out = sponge_grasps(d, origin, self.squeeze)
        return lofted(out, self.up, origin, None if self.kind == "palmbrush" else origin[2] + d["dims"][2]) if self.up else out

    def tiers(self, origin):
        """Grasp candidates grouped by preference; a later group is used only if the earlier one fails.

        Brush: the drag at the bristles (up to 6 N, 65-80 mm below the pads) turns the brush
        about the pinch axis, which the pads resist by friction only; measured, a pinch with
        its closing axis across the stroke lets the brush pitch over on rough worktops. A
        pinch closing along the stroke carries that moment by pad pressure, so hand headings
        across the stroke come first.
        """
        out = self.grasps(origin)
        if self.kind != "palmbrush":
            return [out]
        across = [g for g in out if abs(cos(g.tcp[3])) <= ACROSS]
        if self.over:
            return [raised(self.room, origin, across)]
        # Otherwise: the heading closest to across first, and a firmer pinch (measured: 20 N lets a
        # slick brush pitch over on the roughest worktop at heading 0, 30 N holds it).
        rest = sorted((g for g in out if abs(cos(g.tcp[3])) > ACROSS), key=lambda g: round(abs(cos(g.tcp[3])), 3))
        return [across, [replace(g, force=max(g.force, self.firm)) for g in rest]]

    def routes(self, grip):
        """Ways to show the unsupported rise and come back: (label, hand poses after the grip)."""
        out = []
        for up in (.058, RISE):
            out.append((f"up{up * 1000:.0f}", [shifted(grip, (0., 0., up))]))
        for low in (.010, .016):
            for back in (.08, .13, .18, .24):
                a_ = shifted(grip, (0., 0., low))
                b_ = shifted(a_, (-back, 0., 0.))
                c_ = shifted(b_, (0., 0., RISE + .004 - low))
                out.append((f"back{back * 1000:.0f}", [a_, b_, c_, b_, a_]))
        return out

    def extent(self, ctx, tag, press, branch, other, sign, need):
        """Largest clear stroke (m) from the press pose toward ``sign`` x, and the first obstacle."""
        why = None
        for size in (.109, .092, .078, .068, .050, .036):
            ok, _, why, _ = self.p.line(ctx, tag, press, shifted(press, (sign * size, 0., 0.)), branch, other,
                                        need=need)
            if ok:
                return size, None
        return 0., why

    def strokes(self, forward, back):
        """Signed x offsets of the stroke ends; the path always returns to the start."""
        half = .5 * self.travel
        best = None
        for first, second in ((min(forward, half), 0.), (-min(back, half), 0.), (forward, 0.), (-back, 0.),
                              (forward, -back), (-back, forward)):
            if not first:
                continue
            ends, x, total = [], 0., 0.
            while total < self.travel - 1e-9 and len(ends) < PASSES:
                for target in (first, second, 0.) if second else (first, 0.):
                    if target != x:
                        ends.append(target)
                        total += abs(target - x)
                        x = target
            if total >= self.travel - 1e-9 and (best is None or len(ends) < len(best)):
                best = ends
        return best

    # --- one complete action ---------------------------------------------
    def candidate(self, tag, branch, shift, g, origin, goal=None, theta=0.):
        w, p = self.w, self.p
        d = self.room
        arm = w.arms[tag]
        i = "ab".index(tag)
        base = d["drive"] + shift
        where = (base, 0., 0.)
        other = w.stow["b" if tag == "a" else "a"]
        grip = g.tcp
        # The regulated hand may sink this far on the block; the stroke is checked there.
        press = shifted(grip, (0., 0., -(.004 if self.regulate else self.depth)))
        q, margin = kin.inverse(arm, np.stack([grip, press]), where, branch)
        if margin.min() < 0.:
            return self.reject("reach")
        pres = self.offsets(arm, grip, where, branch)
        aways = [x for x in pres if np.linalg.norm(x[:3] - grip[:3]) >= RETREAT]
        if not pres or not aways:
            return self.reject("reach")
        gap = min(.104, g.width + .026)
        if not self.fits(tag, g, gap):
            return self.reject("fit")
        gaps_open = (gap, .092) if tag == "a" else (.092, gap)
        gaps_shut = (g.width, .092) if tag == "a" else (.092, g.width)

        def both(q_):
            pair = [None, None]
            pair[i], pair[1 - i] = q_, other
            return np.stack(pair)

        thin = SUPPORTS if d["dims"][2] < .060 else ()
        ctx = Context(base=base, gaps=gaps_open, held=tag, graze=thin)
        c, pair, fixed = p.clearance(ctx, both(q[0]))
        if not fixed or c < self.near:
            return self.reject("enter", pair)
        pre = why = q_grip = None
        c_in = -1.
        for cand in pres:
            ok, c, why_, q_ = p.line(ctx, tag, cand, grip, branch, other, need=self.near)
            if not ok:
                why = why_
            elif c > c_in:
                pre, c_in, q_grip = cand, c, q_
                if c >= SAFE:
                    break
        if pre is None:
            return self.reject("enter", why)
        # The bristle bundles of the brush stand 3 mm apart: pairs inside the article are not obstacles.
        carry = Context(base=base, gaps=gaps_shut, held=tag, closed=True, graze=thin,
                        attach=(relative(w, tag, q_grip, base),), touching=(*SUPPORTS, *self.parts))
        free_carry = carry.moved(touching=self.parts)
        route = why = None
        for label, legs in self.routes(grip):
            pts = [grip, *legs, grip]
            c_route = w.margin
            near = []
            for n, (u_, v_) in enumerate(zip(pts, pts[1:])):
                ends = n in (0, len(pts) - 2)
                ok, c, why, _ = p.line(carry if ends else free_carry, tag, u_, v_, branch, other,
                                       need=self.near if ends else self.carry)
                if not ok:
                    break
                near.append(c)
                if not ends:
                    c_route = min(c_route, c)
            else:
                route = (label, legs, c_route, near)
                break
        if route is None:
            return self.reject("lift", why)
        ok, _, why, _ = p.line(carry, tag, grip, press, branch, other, need=self.near)
        if not ok:
            return self.reject("stroke", why)
        ends = None
        for need in (SIDE + self.extra, self.near):
            forward, why_f = self.extent(carry, tag, press, branch, other, 1., need)
            back, why_b = self.extent(carry, tag, press, branch, other, -1., need)
            ends = self.strokes(forward, back)
            if ends:
                break
        if not ends:
            return self.reject("stroke", why_f or why_b)
        away = why = None
        c_out = -1.
        for cand in aways:
            ok, c, why_, _ = p.line(ctx, tag, grip, cand, branch, other, need=self.near)
            if not ok:
                why = why_
            elif c > c_out:
                away, c_out = cand, c
                if c >= SAFE:
                    break
        if away is None:
            return self.reject("withdraw", why)
        free = Context(base=base, gaps=gaps_open)
        q_pre, _ = kin.inverse(arm, pre, where, branch)
        q_pre[3] = kin.wrap(q_pre[3])
        path = None
        for need in (p.need, FLOOR):
            path = p.connect(free, both(w.stow[tag]), both(q_pre), tags=tag, budget=self.budget, need=need)
            if path is not None:
                break
        if path is None:
            return self.reject("transit")
        c_path = min(p.edge(free, a_, b_, FLOOR, report=True)[1] for a_, b_ in zip(path, path[1:]))
        clearance = float(min(c_path, route[2]))
        return clearance, dict(tag=tag, branch=branch, shift=shift, grasp=g, pre=pre, grip=grip,
                               route=route, ends=ends, away=away, path=path, gap=gap,
                               near=dict(transit=float(c_path), enter=float(c_in), withdraw=float(c_out)))

    def plan(self):
        d = self.room
        w, p = self.w, self.p
        origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        stow = np.stack([w.stow["a"], w.stow["b"]])
        stops = []
        for shift in self.stops():
            if p.ok(Context(base=d["drive"] + shift), stow, FLOOR):
                stops.append(shift)
            else:
                self.reject("stop")
        for group in self.tiers(origin):
            best = None
            for shift in stops:
                for g in group:
                    for tag in "ab":
                        for branch in (1, -1):
                            self.tried += 1
                            c, parts = self.candidate(tag, branch, shift, g, origin)
                            if c is None:
                                continue
                            if best is None or c > best[0]:
                                best = (c, parts)
                            if c >= p.need or p.calls > self.limit:
                                return self.program(best)
                    if p.calls > self.limit:
                        return self.program(best) if best else None
            if best:
                return self.program(best)
        return None

    def summary(self):
        deepest = next((s for s in reversed(STAGES) if self.log[s]), None)
        return dict(tried=self.tried, stages={s: self.log[s] for s in STAGES if self.log[s]}, deepest=deepest,
                    witnesses={s: dict(self.witness[s].most_common(4)) for s in STAGES if self.witness[s]})

    def program(self, best):
        clearance, z = best
        if self.over and clearance < ROOMY:
            return None
        d = self.room
        w = self.w
        tag, branch = z["tag"], z["branch"]
        room = domain.shift(d, z["shift"])
        c = dict(self.c, room=room)
        prog = WipeProgram(c, w.arms, np.tile(w.b.d.velocity, (2, 1)), np.stack([w.stow["a"], w.stow["b"]]),
                           primary=tag)
        prog.gap = z["gap"]
        prog.effort = z["grasp"].force
        prog.screen = clearance
        label, legs, _, near = z["route"]
        grip = z["grip"]

        def pace(c):
            return 1. if c >= SAFE else SLOW
        work = shifted(grip, (0., 0., -self.depth))
        prog.notes = dict(arm=tag, branch=branch, shift_mm=1000. * z["shift"], grasp=z["grasp"].label, route=label,
                          clearance_mm=1000. * clearance, stroke_mm=[round(1000. * x, 1) for x in z["ends"]],
                          depth_mm=1000. * self.depth, squeeze_N=prog.effort,
                          near_mm={k: round(1000. * v, 1) for k, v in dict(z["near"], route=min(near)).items()})
        if self.speed:
            prog.notes.update(speed_mm_s=1000. * self.speed)
        prog.add("Stand by", .4)
        prog.add("Approach", 1.98, base=room["drive"])
        prog.add("Park", .60)
        for q in z["path"][1:]:
            prog.add("Reach", 1.2 * pace(z["near"]["transit"]), joints={tag: q["ab".index(tag)]})
        prog.add("Enter", 1.5 * pace(z["near"]["enter"]), cart={tag: (grip, branch)})
        prog.add("Grip", prog.shut("Grip", 1.70, z["grasp"].width), grip=tag)
        for n, pose in enumerate(legs):
            prog.add("Lift" if not n else "Carry", 1.3 * pace(near[n]), cart={tag: (pose, branch)}, grip=tag)
            if abs(pose[2] - grip[2]) >= RISE - 1e-6:
                prog.add("Show", .30, grip=tag)
        if self.regulate:
            prog.notes.update(press_N=self.press)
            prog.feedback = Regulator(tag, self.case["seed"], target=self.press)
            prog.add("Lower", 1.3 * pace(near[-1]), cart={tag: (shifted(grip, (0., 0., HOVER)), branch)}, grip=tag)
            prog.add("Tare", .60, grip=tag)
            prog.add("Press", 2.2, cart={tag: (work, branch)}, grip=tag)
        else:
            prog.add("Lower", 1.3 * pace(near[-1]), cart={tag: (grip, branch)}, grip=tag)
            prog.add("Press", 1.2, cart={tag: (work, branch)}, grip=tag)
        x = 0.
        for target in z["ends"]:
            cart = {tag: (shifted(work, (target, 0., 0.)), branch)}
            if self.speed:
                blend = .10
                prog.add("Wipe", ceil(10. * abs(target - x) / (self.speed * (1. - blend))) / 10., cart=cart, grip=tag)
                prog.constant(blend)
            else:
                prog.add("Wipe", max(.8, self.pass_s * abs(target - x) / .109), cart=cart, grip=tag)
            x = target
        prog.add("Place", 1.2 if not self.regulate else 1.8, cart={tag: (grip, branch)}, grip=tag)
        prog.add("Release", 1.25)
        prog.add("Withdraw", 1.68 * pace(z["near"]["withdraw"]), cart={tag: (z["away"], branch)})
        prog.add("Settle", .47)
        return prog.finish()


def make(case, room, **options):
    return Wipe(case, room, seed=case["seed"], **options)
