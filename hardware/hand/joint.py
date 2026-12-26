"""The joint between the printed palm and the 12 mm axle of the wrist: ideas compared, strength, fall, coupon. All calculated, nothing measured.

  python -m hardware.hand.joint             the ideas, the strength of the one that was drawn, a fall, the coupon
  python -m hardware.hand.joint --solid     the printed palm of both hands once more in solid elements (about five minutes)

THE JOINT. A metal plate, params.METAL, lies in a pocket of the palm, on the web behind it. Four M5x12 countersunk screws come from behind through the web and
the plate into nuts. One M6x12 pulls the end of the axle against the plate, metal on metal. A moment presses one rim of the plate on the web, on the other
side the heads of the screws press the web on the plate: nowhere does a screw pull on a thread in plastic or the layers apart, and no plastic lies in the grip of
the M6, so creep can't loosen it. The palm turns with the axle and the roll gears carry the twist, so nothing here has to.
FROM THE PLATE TO THE FRAME. The two 3 mm walls beside the plate carry the bending to the four M3 of the frame, at |y| 61 or 65. Until 25 December 2026 they had two
windows on either side, and a strip of 8 mm between these took all of it: a separate checker found that it gives way at 8 to 10 N m, while this file said 18, because it held
the bars along their whole front. The outer windows are closed now, the inner ones shorter and without sharp corners.
LOADS. wrist.TOP: the largest loads in the simulated runs that were metered. That list is no limit: other requests, another controller or a blow shorter than 5 ms can ask for
more. Those of the older palm were read 2.4 mm further out than the present seat: seat_load() adds that lever in full.
NOT COVERED: A ROBOT THAT TIPS OVER (decided by the lead, 25 December 2026). In runs in which it does the load can be twice what the palm holds in the worst case. The joint is
judged by the largest load of a robot that never tips over in its run, SAFETY. A run in which it tips later doesn't count for that either, wherever its largest load came:
in requests 14 and 76 that is .06 s before the robot begins to tip.
WHEN THE JOINT OPENS. The M6 presses the axle's end on the plate. Above opens() this pressure is gone at one edge, and the edge lifts off. That doesn't break the joint: the rest of
the end presses harder, and allowed() counts with it. It gives a little more, and the lifted edge rubs. The load stretches the screw itself only from stretches() on, when half of
the end has lifted. It would matter if it came in every cycle: the rim would wear, the M6 lose tension and at last break from fatigue. The metered runs that delivered stay below
opens(), all of them. The loads above it came in runs that had gone wrong or in which the robot tipped over. So it is a matter of single crashes, after which somebody tries
whether the shaft has play. How many cycles the joint lasts is not calculated: nobody has measured it.
STRENGTH OF THE PLASTIC, MPa, across the layers and along them. Every calculation takes the lower of the two spools that the page allows, PETG HF:
  SHEET    tension by its data sheet, 23 and 34 (store.bblcdn.com/ce12d65176a94f1086e6aefa238e62e2.pdf, ISO 527, printed with 100 % infill and dried)
  P.BEND   bending by the same sheet, 48 and 64 (ISO 178). Higher, because plastic yields at the surface before it breaks
  WORST    15 and 30: along the layers the sheet's 34 less its spread of 4. Across them half of that, because one study found 15.3 MPa standing against
           31.3 lying, 51 % less (PrimaSelect PETG, 100 % infill, cited in doi.org/10.3390/polym19010035, table 6). Used against tension, shear and pressure
  The palm has to be printed with 100 % infill for any of them, order.SOLID. No fatigue, no heat: PETG gets soft from about 60 C.
METAL. 7075-T6 yields at 503 MPa and 6061-T6 at 276 (sendcutsend.com/materials, 73,000 and 40,000 psi). Screws 10.9.
WORST CASE of the M6: 30 % less tension than the torque should give, and the tension doesn't grow when the joint opens. In truth it does, up to the strength of the screw.
IN SOLID ELEMENTS. 20-node bricks of the whole palm, from two halves. It is held at the front faces of its four M3 nuts and nowhere else, without any tension in these screws
beforehand; its bars press on a rigid frame, and the plate on the web, only where they touch. PER_NM is what one newton metre does, the worst of all directions.
Left out: 5 mm around an M5, where the pressure of the heads counts.
How sure: across the layers bricks of 4 to 5 mm give .7 to .8 MPa, and up to .94 with lines 1 mm beside the edges of the plate. Cubes of 1.2, .9 and .72 mm cut from the STL
file, a program of the separate checker, give .5 to .7 beside the windows, and up to .92 at the nuts and at the rim of an M5 head, where the layers are pressed together: more the
finer they are, and most with the short lever of a blow on the frame. PER_NM takes .95.
SHARP EDGES. At an inner edge the peak grows with every finer mesh, so what counts is what a whole cubic millimetre reaches. That is strict: between two layers of printed
PETG a crack needs 1.48 MPa m^.5 (mdpi.com/2076-3417/16/19/9401, one printer), so it starts where the strength is reached .7 to 1.5 mm away from the edge, for 23 and 15 MPa.
THE FALL. The arm goes limp and the hand comes down on the edge of a table. ``MOVING`` kg move with it, everything gives like one spring, no damping: the force
is speed * sqrt(stiffness * mass). It hits either the tip of a finger, which is soft, or the front corner of the frame, which is hard.
THE COUPON is the palm of the slim hand itself on coupon_foot, which takes the place of the frame: a smaller piece would not be pulled where the palm is weakest.
"""
import argparse
from functools import lru_cache
from math import pi, sqrt

import numpy as np

from . import params as P, wrist

SHEET, WORST = (23., 34.), (15., 30.)
YIELD = {"7075-T6": 503., "6061-T6": 276.}
SAFETY = 1.5                # times the largest metered load of a robot that never tips over in its run, that the worst case has to hold
TORQUE = 6.                 # N m on the M6: a 4 mm key with the whole hand. Nothing here counts on the tension of the M5
NUT_FACTOR = .2             # tension = torque / (factor * diameter), the usual estimate for dry steel, +-30 %
PROOF = .8 * 20.1 * 830.    # N, M6 10.9 with a countersunk head: 80 % of the proof load
PER_NM = dict(along=1.3, across=.95, bolt=42., nut=16., tilt=1.8)     # solid(): MPa in the printed palm, N on one M5 and one M3, mrad between axle and frame. test_hand.py calculates them again
CREEP = .5                  # share of its tension that a screw through plastic is taken to keep
MOVING = 1.                 # kg: the hand, .6, and part of the forearm. Assumed
FALL = 50.                  # mm the hand drops freely before it hits. Assumed
HITS = dict(tip=(P.TIP, 50.), frame=(P.FRONT, 500.))       # x of the blow, mm, and stiffness, N/mm: params.K_DRIVE for the finger, a guess for the frame
LEVER, PASS = 180., 7.      # the coupon: mm from the printed back to the hook, kg on the luggage scale
GIVES = PER_NM["tilt"] + .7 # mrad by which its shaft leans for each N m: the palm, solid(), foot and shaft with .3 each. A guess at best, like the stiffness of the plastic


def ring(inner, outer, n=60, m=180):
    """(lever, area) of the pieces of a flat ring."""
    r, angle = inner + (np.arange(n) + .5) * (outer - inner) / n, (np.arange(m) + .5) * 2. * pi / m
    r, angle = (v.ravel() for v in np.meshgrid(r, angle))
    return r * np.cos(angle), r * (outer - inner) / n * 2. * pi / m


def seat_load(runs="stands"):
    """N m of bending at the end of the axle: the largest of the metered runs, with the lever between the place where it was read and this one. ``runs``: stands, the robot
    never tips over in that run, not even after this load; tips, it does; delivered, the run did its task."""
    asked = dict(stands=lambda r: r["tips"] is None, tips=lambda r: r["tips"] is not None, delivered=lambda r: r["outcome"] == "delivered")[runs]
    return max(r["bend"] + 1e-3 * r["side"] * (r["at"] - P.AXLE_SEAT) for r in wrist.TOP if asked(r))


# --- the metal: axle, M6 and plate -----------------------------------------------------------------------------------------
def tension(share=1., torque=TORQUE, d=6.):
    return share * 1e3 * torque / (NUT_FACTOR * d)


def opens(n, hole=3.2):
    """N m at which one edge of the axle's end lifts off, for a screw tension of ``n`` newtons and a hole of this radius."""
    r = P.AXLE
    return 1e-3 * n * (r**2 + hole**2) / (4. * r)


def lifted(bend, n, hole=3.2):
    """Share of the axle's end that has left the plate at ``bend`` N m, if the tension stays ``n`` and the pressure falls in a straight line from rim to rim."""
    x, a = ring(hole, P.AXLE)
    low, high = -P.AXLE, 1e4                    # how far behind the screw the pressure ends, mm
    for _ in range(60):
        mid = .5 * (low + high)
        p = np.maximum(0., x + mid) * a
        low, high = (mid, high) if (p * x).sum() * n > 1e3 * bend * p.sum() else (low, mid)
    return float(a[x + high <= 0.].sum() / a.sum())


def stretches(n, hole=3.2):
    """N m at which half of the end has lifted. The line runs through the screw then, and every load above this one stretches it."""
    x, a = (v[ring(hole, P.AXLE)[0] > 0.] for v in ring(hole, P.AXLE))
    return 1e-3 * n * float((x * x * a).sum() / (x * a).sum())


def tips(n, strength=YIELD["7075-T6"]):
    """N m at which the axle tips over, if the tension stays ``n``: it stands on a piece at its rim that is just large enough for the strength of the plate."""
    x, a = ring(3.2, P.AXLE)
    order = np.argsort(-x)
    area = np.cumsum(a[order])
    k = np.searchsorted(area, n / strength) + 1
    return 1e-3 * n * float((x * a)[order][:k].sum() / area[k - 1])


def plate(strength=YIELD["7075-T6"], thick=P.METAL[2]):
    """N m that begin to bend the plate at the rim of the axle: half of the moment goes into it as bending, half as shear."""
    return 1e-3 * strength * pi * P.AXLE * thick**2 / 3.


def axle(strength):
    """N m that begin to bend a 12 mm axle with an M6 hole."""
    return 1e-3 * strength * pi / 4. * (P.AXLE**4 - 3.**4) / P.AXLE


# --- the printed palm --------------------------------------------------------------------------------------------------------
def heads(limit):
    """N m at which the head of the most loaded M5 presses with ``limit`` MPa on its cone, seen along the screw."""
    return limit * pi * (4.65**2 - 2.75**2) / PER_NM["bolt"]


def nuts(limit):
    """The same for the most loaded M3 of the frame, under its socket head: smaller than its nut in the palm."""
    return limit * pi * (2.75**2 - 1.7**2) / PER_NM["nut"]


def palm(limits):
    """N m at which the printed palm reaches these strengths (across, along)."""
    return min(limits[0] / PER_NM["across"], limits[1] / PER_NM["along"], heads(limits[1]), nuts(limits[1]))


def allowed(metal="7075-T6"):
    """{piece: N m it holds in the worst case}. The smallest is the strength of the joint."""
    return dict(m6=tips(tension(.7), YIELD[metal]), plate=plate(YIELD[metal]), palm=palm(WORST))


def best(metal="7075-T6"):
    """The same with the strengths of the data sheets, the bending strength of the plastic, and a screw that stretches up to its proof load."""
    return dict(m6=tips(PROOF, YIELD[metal]), plate=1.5 * plate(YIELD[metal]), palm=palm(P.BEND))


# --- ideas that were not drawn ----------------------------------------------------------------------------------------------
@lru_cache(maxsize=None)
def pressure(bend, pull, tilts=True, inner=2.7, axle_=6., head=4.65):
    """The joint until 25 December 2026: one M5 through a printed floor. Largest pressure in MPa of the axle's end on the floor and of the screw head on it.
    None if nothing balances the moment. Neither can pull on the floor, and the pressure grows with the depth by which each is pushed in. tilts: axle, screw
    and head tip as one stiff piece, else the head stays flat and the tension stays."""
    (x, a), (y, b) = ring(inner, axle_, 24, 72), ring(inner, head, 24, 72)
    in_floor, in_head = pull / a.sum(), pull / b.sum()
    down = tip = 0.
    for _ in range(500):
        p = np.maximum(0., in_floor + down + tip * x)
        q = np.maximum(0., in_head - down - tip * y) if tilts else np.full_like(y, in_head)
        miss = np.array([(p * a).sum() - (q * b).sum(), (p * a * x).sum() - (q * b * y).sum() - 1e3 * bend])
        if np.abs(miss).max() < 1e-3 * (1. + bend):
            return float(p.max()), float(q.max())
        i, j = p > 0., (q > 0.) & tilts
        k = np.array([[a[i].sum() + b[j].sum(), (a * x)[i].sum() + (b * y)[j].sum()],
                      [(a * x)[i].sum() + (b * y)[j].sum(), (a * x * x)[i].sum() + (b * y * y)[j].sum()]])
        if abs(np.linalg.det(k)) < 1e-6:
            return None
        step = np.linalg.solve(k, -miss)
        down, tip = down + .5 * step[0], tip + .5 * step[1]
    return None


def floor(limit, tilts=False, torque=1.):
    """N m that this old joint holds until the floor is pressed with ``limit`` MPa."""
    low, high = 0., 40.
    while high - low > 1e-3:
        mid = .5 * (low + high)
        p = pressure(round(mid, 4), tension(1., torque, 5.), tilts)
        low, high = (mid, high) if p and max(p) <= limit else (low, mid)
    return low


NYLON = 214. * .7, 8.78 * 84.   # N at which an M4 nylon screw gives way. Least: it begins to stretch in a supplier's test (plasticnutsandbolts.com/mechtech.html, no
                            # breaking load given), less 30 % for the water that nylon takes up from the air. Most: stress area times 84 MPa, dry PA 66


def nylon(newton):
    """(least, most) N m over the two main directions at which four nylon screws in the present holes let the palm go. It tips on the rim of the plate."""
    out = []
    for edge, at in zip(P.METAL[:2], P.BOLTS):
        far, near = edge + at, edge - at
        out.append(1e-3 * newton * 2. * (far**2 + near**2) / far)
    return min(out), max(out)


def ideas():
    """[(idea, N m in the worst case, N m at which it opens and begins to work loose, what speaks for or against it)]"""
    deep = P.METAL_FRONT - P.PALM[0]
    soft, now, small = tension(.7 * CREEP), allowed(), opens(tension(.7 * CREEP, 1., 5.), 2.7)
    return [
        ("one M5 through a printed floor, as until now", floor(WORST[1]), small, "too weak, and the plastic under the screw creeps"),
        ("the same, printed on its side", floor(WORST[1]), small, "no gain: the floor is crushed, not pulled apart. And supports in both servo seats"),
        (f"no screws: the axle deeper in the palm, {deep:.1f} mm", 1e-3 * WORST[1] * 2. * P.AXLE * deep**2 / 6., 0., "contact alone. The plug of the jaw servo leaves no more depth, and any play is felt at the tips"),
        ("large steel washers on both sides of the floor, one M6", tips(soft), opens(soft), "cheapest. But it opens at a load that a run which delivers asks for, because the plastic in its grip creeps"),
        ("metal plate, four M5 through the web, M6 metal on metal", min(now.values()), opens(tension(.7)), "DRAWN. The screws stand far apart and all plastic is pressed"),
        ("the same with nylon screws as a weak point", nylon(NYLON[0])[0], None, "see WEAK POINT")]


# --- fall and coupon ---------------------------------------------------------------------------------------------------------
def fall(hit, height=FALL, mass=MOVING):
    """(force N, bending N m) at the joint for a blow across the hand."""
    x, k = HITS[hit]
    force = sqrt(2. * 9.81 * 1e-3 * height) * sqrt(1e3 * k * mass)
    return force, 1e-3 * force * (x - P.AXLE_SEAT)


def survives(hit, bend):
    """Height in mm from which a joint that holds ``bend`` N m just holds."""
    return (bend / fall(hit, 1.)[1])**2


def foot(limit):
    """N m at which coupon_foot bends with ``limit`` MPa along its layers, between a clamp and the two screws beside it, across the recesses of their heads."""
    f = P.FOOT
    return limit * (2. * f["wide"] - 2. * 6.6) * f["thick"]**2 / 6. / (2. * PER_NM["nut"] * (f["clamp"] - P.palm_screws(P.SLIM)[0]))


def pull(kg=PASS, mm=LEVER):
    """N m at the seat with a luggage scale at ``kg`` on the shaft, ``mm`` from the printed back."""
    return 9.81e-3 * kg * (mm + P.WEB)


# --- the palm in solid elements ----------------------------------------------------------------------------------------------
def printed(x, y, z, screw, bar):
    """Is there plastic at this place of the palm, y >= 0? As cad.palm, without the screw holes and the slopes of the bars. ``screw``: |y| of the frame screws,
    ``bar``: half length of the bars."""
    (x0, x1, x2, _), (lo, hi), (a, b, c, d, cut) = P.PALM, P.PALM_Z, P.WINDOW
    if not lo < z < hi:
        return x > P.NUT[1] and y < bar
    if x < x1:
        return not (x > P.AXLE_SEAT and y < P.METAL[0] + P.ROOM and abs(z) < P.METAL[1] + P.ROOM or x < P.AXLE_SEAT and y * y + z * z < 6.2**2
                    or (y - P.ROLL_Y)**2 + z * z < .25 * P.HORN_HOLE**2 or x > P.ROLL_FACE and P.ROLL_Y - 10.36 < y < P.ROLL_Y + 35.37 and abs(z) < 12.62)
    if x < x2 and (z > hi - 3. or z < lo + 3.):
        return not (a < x < b and c < y < d and min(x - a, b - x) + min(y - c, d - y) >= cut)
    if x < x2 and y > P.PALM_Y - P.PALM_WALL:
        return not (57. < x < 79. and abs(z) < 11.)
    return x > 84. and y < bar and abs(z) > 17. and not (P.NUT[0] < x < P.NUT[1] and abs(y - screw) < 2.8 and abs(z) > P.FRAME_SCREW[1] - 3.2)


def lines(marks, size):
    """Every mark, unless it lies closer than .3 mm to the one before, and lines between them."""
    from .spring import cut
    marks = sorted(marks)
    out = marks[:1]
    for v in marks[1:]:
        if v - out[-1] > .3:
            out.append(v)
    return cut((*out[:-1], marks[-1]), size)


def solid(hand="slim", levers=(70., 130., LEVER), size=4., e=1500., nu=.38):
    """What one N m does to the palm: for each lever, mm in front of the seat, a row for a force along -z, one along +z and one along y. along and across: the largest tension in
    the layers, and pull and shear between them, that a cubic millimetre reaches, MPa. where: their places. sharp: the same two at the peak. bolt and nut: N on
    the most loaded M5 and M3. metal: MPa in the plate. tilt: mrad of the axle against the frame.

    The palm is its own mirror image, a load along y and the touching faces are not. So one half is solved twice, once moving like its image and once against it."""
    import scipy.sparse as sp
    from scipy.sparse.linalg import splu
    from .spring import CORNERS, slopes
    h, (x0, x1, x2, x3), (lo, hi), (wide, high, thick), (sy, sz) = P.HANDS[hand], P.PALM, P.PALM_Z, P.METAL, P.BOLTS
    top, front, bar, (screw, level), (a, b, c, d, cut) = P.AXLE_SEAT, P.METAL_FRONT, P.half(h), P.palm_screws(h), P.WINDOW
    xs = lines([x0, .5 * (x0 + top), top, P.ROLL_FACE, front, a - 1., a, a + .5 * cut, a + cut, b - cut, b - .5 * cut, b, b + 1., 79., 84., x2, *P.NUT, x3], 1.25 * size)
    ys = lines([0., 6., c, c + .5 * cut, sy - 3., sy + 3., wide, wide + P.ROOM, d - cut, d - .5 * cut, d, d + 1., 50.5, screw - 2.8, screw + 2.8, bar, 75.5, P.PALM_Y], size)
    zs = lines([-P.SPAN, lo, lo + 3., 3.2 - level, -high - P.ROOM, -high, -sz - 3., 3. - sz, -6., 0., 6., sz - 3., sz + 3., level - 3.2, high, high + P.ROOM, hi - 3., hi, P.SPAN], size)
    at, nodes, elements, metal = lambda v, i: .5 * (v[i // 2] + v[(i + 1) // 2]), {}, [], []
    for i in range(1, 2 * len(xs) - 2, 2):
        for j in range(1, 2 * len(ys) - 2, 2):
            for k in range(1, 2 * len(zs) - 2, 2):
                x, y, z = at(xs, i), at(ys, j), at(zs, k)
                inside = top < x < front and y < wide and abs(z) < high
                if inside or printed(x, y, z, screw, bar):          # plate and web have nodes of their own where they touch
                    elements.append([nodes.setdefault((inside, *(round(at(v, n + int(q)), 5) for v, n, q in zip((xs, ys, zs), (i, j, k), corner))), len(nodes)) for corner in CORNERS])
                    metal.append(inside)
    X, of_metal = np.array([n[1:] for n in nodes]), np.array([n[0] for n in nodes])
    con, metal, n, m = np.array(elements), np.array(metal), len(nodes), len(elements)
    dof = (3 * con[:, :, None] + np.arange(3)).reshape(m, 60)
    D = []
    for young, poisson in ((e, nu), (71000., .33)):
        q = np.diag([2.] * 3 + [1.] * 3) * young / (2. + 2. * poisson)
        q[:3, :3] += young * poisson / (1. + poisson) / (1. - 2. * poisson)
        D.append(q)
    D, k, B, volume, place = np.array(D)[metal.astype(int)], 0., [], [], []
    for p in np.array(np.meshgrid(*[(-3.**-.5, 3.**-.5)] * 3)).reshape(3, 8).T:
        q = slopes(p)
        jac = np.einsum("ak,eab->ekb", q, X[con])
        g, r = np.einsum("ekj,aj->eka", np.linalg.inv(jac), q), np.zeros((m, 6, 60))
        for row, (i, j) in enumerate(((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2))):
            r[:, row, i::3] += g[:, j]
            if i != j:
                r[:, row, j::3] += g[:, i]
        volume.append(np.linalg.det(jac))
        k = k + np.matmul((r * volume[-1][:, None, None]).transpose(0, 2, 1), np.matmul(D, r))
        B.append(r)
        place.append(np.einsum("a,eab->eb", (.5 + .5 * CORNERS[:8] * p).prod(1), X[con[:, :8]]))
    volume, place, metal = np.concatenate(volume), np.concatenate(place), np.tile(metal, 8)
    on, ties = lambda c, v: np.abs(X[:, c] - v) < 1e-6, []

    def tie(*groups):
        """The mean of a group of nodes, less that of another one if there are two: one row for each direction."""
        for c in range(3):
            row = np.zeros(3 * n)
            for sign, group in zip((1., -1.), groups):
                row[3 * np.flatnonzero(group) + c] = sign / group.sum()
            ties.append(row)

    for z in (sz, -sz):                                             # an M5 ties the plate to the web
        near = np.hypot(X[:, 1] - sy, X[:, 2] - z) < 4.7
        tie(near & ~of_metal & (X[:, 0] < top - .01), near & of_metal)
    for z in (level, -level):                                       # a nut M3 pulls the palm on the frame
        tie(~of_metal & on(0, P.NUT[1]) & (np.abs(X[:, 1] - screw) < 2.81) & (np.abs(X[:, 2] - z) < 3.21))
    ties, stiff = sp.csc_matrix(np.array(ties)), np.repeat([3e5, 3e5, 1e5, 1e5], 3)     # N/mm: about 6 mm of an M5 and 9 mm of an M3
    K = sp.csc_matrix((k.ravel(), (np.repeat(dof, 60, 1).ravel(), np.tile(dof, (1, 60)).ravel())), (3 * n, 3 * n)) + ties.T @ sp.diags(stiff) @ ties
    web, bars = {tuple(X[i]): i for i in np.flatnonzero(on(0, top) & ~of_metal)}, np.flatnonzero(on(0, x3))
    pairs = np.array([(web[tuple(X[j])], j) for j in np.flatnonzero(on(0, top) & of_metal) if tuple(X[j]) in web])
    count, i = len(pairs) + len(bars), np.arange(len(pairs))        # where plate and web, bars and frame may press on each other
    right = sp.csc_matrix((np.r_[np.ones(len(pairs)), -np.ones(count)], (np.r_[3 * pairs[:, 1], 3 * pairs[:, 0], 3 * bars], np.r_[i, i, len(pairs) + np.arange(len(bars))])), (3 * n, count))
    end, middle = np.flatnonzero(of_metal & on(0, top) & (np.hypot(X[:, 1], X[:, 2]) < P.AXLE + .01)), np.flatnonzero(on(1, 0.))
    share, loads, arms = np.where(X[end, 1] < 1e-6, .5, 1.), {}, {}
    for like, c in (("image", 2), ("against", 1)):                  # a moment about y moves both halves alike, one about z against each other. Half of it for this half
        arms[like], loads[like] = X[end, c], np.zeros((3 * n, 2))   # the moment, and the force times its lever
        loads[like][3 * end, 0], loads[like][3 * end + c, 1] = 500. * X[end, c] * share / (X[end, c]**2 * share).sum(), -500. * share / share.sum()
    moved, central = {}, np.r_[X[pairs[:, 1], 1], X[bars, 1]] < 1e-6
    for like in loads:
        held = 3 * middle + 1 if like == "image" else np.r_[3 * middle, 3 * middle + 2]
        free, u = np.setdiff1d(np.arange(3 * n), held), np.zeros((3 * n, count + 2), np.float32)
        lu = splu(K[free][:, free].tocsc(), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0., options=dict(SymmetricMode=True))
        for i in range(0, count, 64):
            u[free, i:min(i + 64, count)] = lu.solve(right[free, i:min(i + 64, count)].toarray())
        u[free, count:] = lu.solve(loads[like][free])
        moved[like] = u
        del lu
    here, there = np.arange(count), np.flatnonzero(~central)        # the places of this half, and those of its image
    part = {like: sp.csr_matrix((np.r_[np.where(central, own, .5), np.full(len(there), sign)], (np.r_[here, there], np.arange(count + len(there)))), (count, count + len(there)))
            for like, own, sign in (("image", .5, .5), ("against", 0., -.5))}
    give = sum(2. * (part[k].T @ (part[k].T @ (right.T @ moved[k][:, :count])).T) for k in part)
    give, out = .5 * (give + give.T), []
    for lever, (way, like, sign) in ((v, w) for v in levers for w in (("-z", "image", 1.), ("+z", "image", -1.), ("y", "against", 1.))):
        both = ("image",) if like == "image" else ("image", "against")
        alone = sign * (moved[like][:, count] + moved[like][:, count + 1] / lever).astype(float)
        gap, force = 2. * (part[like].T @ (right.T @ alone)), np.zeros(len(give))
        touch = gap < 0.
        for turn in range(400):                                     # they press on each other or part
            force[:] = 0.
            force[touch] = np.linalg.solve(give[np.ix_(touch, touch)], -gap[touch])
            wrong = np.where(touch, force < 0., gap + give @ force < -1e-9)
            if not wrong.any():
                break
            if turn < 40:
                touch = touch ^ wrong
            else:
                touch[np.flatnonzero(wrong)[-1]] ^= True
        else:
            raise ValueError("No balance between plate and web, or between palm and frame")
        u = {k: (moved[k][:, :count] @ (part[k] @ force)).astype(float) for k in both}
        u[like] += alone
        row = dict(lever=lever, way=way, along=0., across=0., where=[None, None], sharp=[0., 0.], bolt=0., nut=0., metal=0.)
        for v in (u["image"],) if like == "image" else (u["image"] + u["against"], u["image"] - u["against"]):
            s = np.concatenate([np.einsum("eij,ej->ei", D, np.einsum("ejk,ek->ej", b, v[dof])) for b in B])
            layers = .5 * (s[:, 1] + s[:, 2]) + np.hypot(.5 * (s[:, 1] - s[:, 2]), s[:, 4])
            between = np.sqrt(np.maximum(s[:, 0], 0.)**2 + s[:, 3]**2 + s[:, 5]**2)
            far = np.flatnonzero(~metal & (np.hypot(place[:, 1] - sy, np.abs(place[:, 2]) - sz) > 5.))
            for i, (name, value) in enumerate((("along", layers), ("across", between))):
                order = far[np.argsort(-value[far])]
                level_ = float(value[order[np.searchsorted(np.cumsum(volume[order]), 1.)]])
                if level_ > row[name]:
                    row[name], row["where"][i], row["sharp"][i] = level_, place[order[0]].round(1).tolist(), float(value[order[0]])
            pulls = stiff * np.abs(ties @ v)
            row["bolt"], row["nut"] = max(row["bolt"], *pulls[[0, 3]]), max(row["nut"], *pulls[[6, 9]])
            row["metal"] = max(row["metal"], float(np.sqrt(s[:, 1]**2 + s[:, 2]**2 - s[:, 1] * s[:, 2] + 3. * s[:, 4]**2)[metal].max()))
        arm, v = arms[like], u[like]
        row["tilt"] = float(1e3 * abs((arm * share * v[3 * end]).sum() / (arm**2 * share).sum()))
        out.append(row)
    return out


def text():
    load, over, clean, now, top = seat_load(), seat_load("tips"), seat_load("delivered"), allowed(), best()
    shut = tension(.7)
    need, least = SAFETY * load, min(now.values())
    low, high = nylon(NYLON[0])[0], nylon(NYLON[1])[1]
    show = lambda d: ", ".join(f"{dict(m6='axle on plate', plate='plate', palm='printed palm')[k]} {v:.1f}" for k, v in d.items())
    out = [f"Largest bending in the {wrist.RUNS} simulated runs that were metered, at this seat: {load:.2f} N m where the robot never tips over, {over:.2f} N m where it does, "
           f"{clean:.2f} N m where it delivers. That is no limit.", f"The worst case has to hold {SAFETY:g} times the first, {need:.1f} N m. A robot that tips over is NOT covered.", "",
           "IDEAS                                                       worst case holds   opens at   N m"]
    out += [f"  {name:58}{holds:12.1f}{'' if gap is None else f'{gap:13.1f}':13}   {why}" for name, holds, gap, why in ideas()]
    out += ["", f"THE JOINT, N m. Worst case: {show(now)}. So {least:.1f}, {least / load:.1f} times the load of a robot that never tips over, and {least / over:.2f} times that of one that does: "
            f"it can break the palm. Data sheets and a screw that stretches: {show(top)}.",
            f"With a plate of 6061-T6 the worst case is {min(allowed('6061-T6').values()):.1f}. At {load:.1f} N m the hand leans by {PER_NM['tilt'] * load:.0f} mrad, "
            f"{1e-3 * PER_NM['tilt'] * load * (P.TIP - P.AXLE_SEAT):.1f} mm at the toes.",
            f"THE M6 keeps the joint closed up to {opens(shut):.1f} N m in the worst case, {opens(tension()):.1f} with the tension that {TORQUE:g} N m should give. At {load:.1f} N m {lifted(load, shut):.0%} of the "
            f"axle's end has lifted off in the worst case, and the screw is stretched from {stretches(shut):.0f} N m on. Runs that deliver stay below: {clean:.1f}. So in these runs it opens in a crash and not in every cycle.", ""]
    for hit in HITS:
        force, bend = fall(hit)
        out.append(f"FALL of {FALL:.0f} mm on the {hit}: {force:.0f} N, {bend:.0f} N m. Worst case holds {survives(hit, least):.0f} mm, data sheets {survives(hit, min(top.values())):.0f} mm. "
                   f"The old joint: {survives(hit, floor(P.BEND[0], True)):.1f} mm at best.")
    out += ["", f"WEAK POINT. It has to hold {need:.1f} N m in its worst case and let go before anything else gives way, below {least:.1f}. Four nylon screws let go somewhere between {low:.0f} and {high:.0f} N m, "
            f"so nobody can say what breaks first. And whatever lets go at {low:.0f} N m does so in a drop of {survives('frame', low):.0f} mm on the frame. DROPPED: the cheap part that breaks is the printed palm.",
            "", f"COUPON. {PASS:g} kg on the shaft, {LEVER:.0f} mm from the printed back, is {pull():.1f} N m: {pull() / load:.1f} times the load of a robot that never tips over, less than the {over:.1f} of one "
            f"that does, and {pull() / least:.0%} of what the palm holds in the worst case. The foot holds {foot(WORST[1]):.0f} N m."]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.joint", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--solid", action="store_true")
    ap.add_argument("--size", type=float, default=4., help="largest edge of an element, mm")
    a = ap.parse_args()
    print(text())
    show = lambda v: [show(x) for x in v] if isinstance(v, list) else round(float(v), 2) if isinstance(v, (float, np.floating)) else v
    for hand in P.HANDS if a.solid else ():
        for r in solid(hand, size=a.size):
            print(hand, {k: show(v) for k, v in r.items()}, flush=True)


if __name__ == "__main__":
    main()