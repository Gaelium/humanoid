"""The joint between the printed palm and the 12 mm axle of the wrist: ideas compared, strength, fall, coupon. All calculated, nothing measured.

  python -m hardware.hand.joint             the ideas, the strength of the one that was drawn, a fall, the coupon
  python -m hardware.hand.joint --solid     the printed palm and its coupon once more in solid elements, four at a time (about a minute)

THE JOINT. A metal plate, params.METAL, lies in a pocket of the palm, on the web behind it. Four M5x12 countersunk screws come from behind through the web and
the plate into nuts. One M6x12 pulls the end of the axle against the plate, metal on metal. A moment presses one rim of the plate on the web, on the other
side the heads of the screws press the web on the plate: nowhere does a screw pull on a thread in plastic or the layers apart, and no plastic lies in the grip of
the M6, so creep can't loosen it. The palm turns with the axle and the roll gears carry the twist, so nothing here has to.
LOADS. The largest of the simulated runs, wrist.TOP. They were read 2.4 mm further out than the present seat: seat_load() adds that lever in full.
STRENGTH OF THE PLASTIC, MPa, across the layers and along them. Every calculation takes the lower of the two spools that the page allows, PETG HF:
  SHEET    tension by its data sheet, 23 and 34 (store.bblcdn.com/ce12d65176a94f1086e6aefa238e62e2.pdf, ISO 527, printed with 100 % infill and dried)
  P.BEND   bending by the same sheet, 48 and 64 (ISO 178). Higher, because plastic yields at the surface before it breaks
  WORST    15 and 30: along the layers the sheet's 34 less its spread of 4. Across them half of that, because one study found 15.3 MPa standing against
           31.3 lying, 51 % less (PrimaSelect PETG, 100 % infill, cited in doi.org/10.3390/polym19010035, table 6). Used against tension, shear and pressure
  The palm has to be printed with 100 % infill for any of them, order.SOLID. No fatigue, no heat: PETG gets soft from about 60 C.
METAL. 7075-T6 yields at 503 MPa and 6061-T6 at 276 (sendcutsend.com/materials, 73,000 and 40,000 psi). Screws 10.9.
WORST CASE of the M6: 30 % less tension than the torque should give, and the tension doesn't grow when the joint opens. In truth it does, up to the strength of the screw.
IN SOLID ELEMENTS. 20-node bricks of half the palm, the plate on the web only where they press, the screws as ties between plate and web, the palm held at the four
bars where the frame sits. PER_NM is what one newton metre does, the worst of all directions, 5 mm around a screw left out: there the pressure of the heads counts.
THE FALL. The arm goes limp and the hand comes down on the edge of a table. ``MOVING`` kg move with it, everything gives like one spring, no damping: the force
is speed * sqrt(stiffness * mass). It hits either the tip of a finger, which is soft, or the front corner of the frame, which is hard.
"""
import argparse
from functools import lru_cache
from math import pi, sqrt

import numpy as np

from . import params as P, wrist

SHEET, WORST = (23., 34.), (15., 30.)
YIELD = {"7075-T6": 503., "6061-T6": 276.}
SAFETY = 1.5                # times the largest load of the runs that the worst case has to hold
TORQUE = 6.                 # N m on the M6: a 4 mm key with the whole hand. Nothing here counts on the tension of the M5
NUT_FACTOR = .2             # tension = torque / (factor * diameter), the usual estimate for dry steel, +-30 %
PROOF = .8 * 20.1 * 830.    # N, M6 10.9 with a countersunk head: 80 % of the proof load
PER_NM = dict(along=1.2, across=.8, bolt=42., tilt=1.5)      # solid(): MPa in the printed palm, N on one M5, mrad between axle and frame. test_hand.py calculates them again
CREEP = .5                  # share of its tension that a screw through plastic is taken to keep
MOVING = 1.                 # kg: the hand, .6, and part of the forearm. Assumed
FALL = 50.                  # mm the hand drops freely before it hits. Assumed
HITS = dict(tip=(P.TIP, 50.), frame=(P.FRONT, 500.))       # x of the blow, mm, and stiffness, N/mm: params.K_DRIVE for the finger, a guess for the frame
LEVER, PASS = 180., 5.      # the coupon: mm from the printed back to the hook, kg on the luggage scale
GIVES = 3.6                 # mrad by which its shaft tilts for each N m, solid(). A guess at best, like the stiffness of the plastic


def ring(inner, outer, n=60, m=180):
    """(lever, area) of the pieces of a flat ring."""
    r, angle = inner + (np.arange(n) + .5) * (outer - inner) / n, (np.arange(m) + .5) * 2. * pi / m
    r, angle = (v.ravel() for v in np.meshgrid(r, angle))
    return r * np.cos(angle), r * (outer - inner) / n * 2. * pi / m


def seat_load():
    """N m of bending at the end of the axle: the largest of the simulated runs, with the lever between the place where it was read and this one."""
    return max(r["bend"] + 1e-3 * r["side"] * (r["at"] - P.AXLE_SEAT) for r in wrist.TOP)


# --- the metal: axle, M6 and plate -----------------------------------------------------------------------------------------
def tension(share=1., torque=TORQUE, d=6.):
    return share * 1e3 * torque / (NUT_FACTOR * d)


def opens(n, hole=3.2):
    """N m at which one edge of the axle's end lifts off, for a screw tension of ``n`` newtons and a hole of this radius."""
    r = P.AXLE
    return 1e-3 * n * (r**2 + hole**2) / (4. * r)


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


def palm(limits):
    """N m at which the printed palm reaches these strengths (across, along)."""
    return min(limits[0] / PER_NM["across"], limits[1] / PER_NM["along"], heads(limits[1]))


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
        ("large steel washers on both sides of the floor, one M6", tips(soft), opens(soft), "cheapest. Holds, but opens below the loads of the runs, because the plastic in its grip creeps"),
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


def pull(kg=PASS, mm=LEVER):
    """N m at the seat with a luggage scale at ``kg`` on the shaft, ``mm`` from the printed back."""
    return 9.81e-3 * kg * (mm + P.WEB)


# --- the palm in solid elements ----------------------------------------------------------------------------------------------
FOOT, SIDE, WALL, DEPTH, REACH, CLAMP = (P.WRIST_COUPON[k] for k in ("foot", "side", "wall", "depth", "reach", "clamp"))


def printed(x, y, z, coupon=False):
    """Is there plastic at this place of the palm, y >= 0? As cad.palm, without the screw holes and the slopes of the bars."""
    (x0, x1, x2, _), (lo, hi) = P.PALM, P.PALM_Z
    if coupon and (x > DEPTH or z < lo or y > SIDE):
        return x < DEPTH and lo - FOOT < z < lo
    if not lo < z < hi:
        return False
    if x < x1:
        return not (x > P.AXLE_SEAT and y < P.METAL[0] + P.ROOM and abs(z) < P.METAL[1] + P.ROOM or x < P.AXLE_SEAT and y * y + z * z < 6.2**2
                    or (y - P.ROLL_Y)**2 + z * z < .25 * P.HORN_HOLE**2 or x > P.ROLL_FACE and P.ROLL_Y - 10.36 < y < P.ROLL_Y + 35.37 and abs(z) < 12.62)
    outer = z > hi - 3. or z < lo + 3.
    if coupon:
        return outer or y > SIDE - WALL
    if x < x2 and outer:
        return not (57. < x < 79. and (P.AXLE_CLEAR < y < 32. or 40. < y < 67.))
    if x < x2 and y > P.PALM_Y - P.PALM_WALL:
        return not (57. < x < 79. and abs(z) < 11.)
    return x > 84. and y < 70. and abs(z) > 17.


def lines(marks, size):
    """Every mark, unless it lies closer than .45 mm to the one before, and lines between them."""
    from .spring import cut
    marks, out = sorted(marks), [min(marks)]
    out += [b for a, b in zip(marks, marks[1:]) if b - a > .45]
    return cut((*out[:-1], marks[-1]), size)


def solid(axis, lever=130., coupon=False, size=3.2, e=1500., nu=.38):
    """[what one N m does] for a moment about y or z and its force, ``lever`` mm in front of the seat, both ways round: along and across, the largest tension in
    the layers and the largest pull and shear between them, MPa; where; bolt, N; metal, MPa in the plate; tilt, mrad."""
    import scipy.sparse as sp
    from scipy.sparse.linalg import splu
    from .spring import CORNERS, slopes
    (x0, x1, x2, x3), (lo, hi), (wide, high, thick), (sy, sz) = P.PALM, P.PALM_Z, P.METAL, P.BOLTS
    top, front = P.AXLE_SEAT, P.METAL_FRONT
    xs = lines([x0, .5 * (x0 + top), top, P.ROLL_FACE, front, 57., *((65., DEPTH) if coupon else (79., 84., x2, x3))], 1.25 * size)
    ys = lines([0., 6., P.AXLE_CLEAR, sy - 3., sy + 3., wide, 28.6, 32., *((SIDE - WALL, SIDE, CLAMP, REACH) if coupon else (40., 50.5, 67., 70., 75.5, P.PALM_Y))], size)
    zs = lines([*((lo - FOOT,) if coupon else ()), lo, lo + 3., -high, -sz - 3., 3. - sz, -6., 0., 6., sz - 3., sz + 3., high, hi - 3., hi], size)
    at, nodes, elements, metal = lambda v, i: .5 * (v[i // 2] + v[(i + 1) // 2]), {}, [], []
    for i in range(1, 2 * len(xs) - 2, 2):
        for j in range(1, 2 * len(ys) - 2, 2):
            for k in range(1, 2 * len(zs) - 2, 2):
                x, y, z = at(xs, i), at(ys, j), at(zs, k)
                inside = top < x < front and y < wide and abs(z) < high
                if inside or printed(x, y, z, coupon):          # plate and web have nodes of their own where they touch
                    elements.append([nodes.setdefault((inside, *(round(at(v, n + int(c)), 5) for v, n, c in zip((xs, ys, zs), (i, j, k), corner))), len(nodes)) for corner in CORNERS])
                    metal.append(inside)
    X, of_metal = np.array([n[1:] for n in nodes]), np.array([n[0] for n in nodes])
    con, metal, n, m = np.array(elements), np.array(metal), len(nodes), len(elements)
    dof = (3 * con[:, :, None] + np.arange(3)).reshape(m, 60)
    D = []
    for young, poisson in ((e, nu), (71000., .33)):
        d = np.diag([2.] * 3 + [1.] * 3) * young / (2. + 2. * poisson)
        d[:3, :3] += young * poisson / (1. + poisson) / (1. - 2. * poisson)
        D.append(d)
    D, k, B, place = np.array(D)[metal.astype(int)], 0., [], X[con[:, :8]].mean(1)
    for p in np.array(np.meshgrid(*[(-3.**-.5, 3.**-.5)] * 3)).reshape(3, 8).T:
        d = slopes(p)
        jac = np.einsum("ak,eab->ekb", d, X[con])
        g, b = np.einsum("ekj,aj->eka", np.linalg.inv(jac), d), np.zeros((m, 6, 60))
        for r, (i, j) in enumerate(((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2))):
            b[:, r, i::3] += g[:, j]
            if i != j:
                b[:, r, j::3] += g[:, i]
        k = k + np.matmul((b * np.linalg.det(jac)[:, None, None]).transpose(0, 2, 1), np.matmul(D, b))
        B.append(b)
    on = lambda c, v: np.abs(X[:, c] - v) < 1e-6
    base = np.flatnonzero((X[:, 1] > CLAMP - .1) & (X[:, 2] < lo) if coupon else on(0, x3) & ~of_metal)
    middle, about_y = np.flatnonzero(on(1, 0.)), axis == "y"
    held = np.concatenate([3 * base, 3 * base + 1, 3 * base + 2, *([3 * middle + 1] if about_y else [3 * middle, 3 * middle + 2])])
    free, ties = np.setdiff1d(np.arange(3 * n), held), []
    for z in (sz, -sz):
        near = np.hypot(X[:, 1] - sy, X[:, 2] - z) < 4.7
        for c in range(3):
            row = np.zeros(3 * n)
            for sign, group in ((1., near & ~of_metal & (X[:, 0] < top - .01)), (-1., near & of_metal)):
                row[3 * np.flatnonzero(group) + c] = sign / group.sum()
            ties.append(row)
    ties, stiff = sp.csc_matrix(np.array(ties)), 3e5                                    # N/mm, about 6 mm of an M5
    K = sp.csc_matrix((k.ravel(), (np.repeat(dof, 60, 1).ravel(), np.tile(dof, (1, 60)).ravel())), (3 * n, 3 * n)) + stiff * (ties.T @ ties)
    lu = splu(K[free][:, free].tocsc(), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0., options=dict(SymmetricMode=True))
    web = {tuple(X[i]): i for i in np.flatnonzero(on(0, top) & ~of_metal)}
    pairs = np.array([(web[tuple(X[j])], j) for j in np.flatnonzero(on(0, top) & of_metal) if tuple(X[j]) in web])
    count = len(pairs)
    right = np.zeros((3 * n, count + 2))
    right[3 * pairs[:, 1], np.arange(count)], right[3 * pairs[:, 0], np.arange(count)] = 1., -1.
    end = np.flatnonzero(of_metal & on(0, top) & (np.hypot(X[:, 1], X[:, 2]) < P.AXLE + .01))
    arm, share = X[end, 2 if about_y else 1], np.where(X[end, 1] < 1e-6, .5, 1.)
    right[3 * end, count] = 500. * arm * share / (arm**2 * share).sum()                 # the half with y >= 0 takes half of it
    right[3 * end + (2 if about_y else 1), count + 1] = -500. * share / share.sum() / lever
    moved = np.zeros_like(right)
    moved[free] = lu.solve(right[free])
    give, out = right[:, :count].T @ moved[:, :count], []
    for sign in (1., -1.) if about_y else (1.,):                                        # about z both ways are mirror images
        u, force = sign * moved[:, count:].sum(1), np.zeros(count)
        gap = right[:, :count].T @ u
        touch = gap < 0.
        for turn in range(300):                                                         # plate and web press on each other or part
            force[:] = 0.
            force[touch] = np.linalg.solve(give[np.ix_(touch, touch)], -gap[touch])
            wrong = np.where(touch, force < 0., gap + give @ force < -1e-12)
            if not wrong.any():
                break
            if turn < 30:
                touch = touch ^ wrong
            else:
                touch[np.flatnonzero(wrong)[-1]] ^= True
        else:
            raise ValueError("No balance between plate and web")
        u = u + moved[:, :count] @ force
        s = np.array([np.einsum("eij,ejk,ek->ei", D, b, u[dof]) for b in B])
        far = ~metal & (np.hypot(place[:, 1] - sy, np.abs(place[:, 2]) - sz) > 5.) & (place[:, 2] > lo)       # and not the foot of the coupon
        layers = .5 * (s[..., 1] + s[..., 2]) + np.hypot(.5 * (s[..., 1] - s[..., 2]), s[..., 4])
        between = np.sqrt(np.maximum(s[..., 0], 0.)**2 + s[..., 3]**2 + s[..., 5]**2)
        mises = np.sqrt(s[..., 1]**2 + s[..., 2]**2 - s[..., 1] * s[..., 2] + 3. * s[..., 4]**2)
        worst = [int(np.where(far, v.max(0), 0.).argmax()) for v in (layers, between)]
        out.append(dict(along=float(layers[:, worst[0]].max()), across=float(between[:, worst[1]].max()), where=[place[i].round(1).tolist() for i in worst],
                        bolt=float(stiff * np.abs(ties @ u)[[0, 3]].max()), metal=float(mises[:, metal].max()), tilt=float(1e3 * abs((arm * share * u[3 * end]).sum() / (arm**2 * share).sum()))))
    return out


def text():
    need, now, top = SAFETY * seat_load(), allowed(), best()
    low, high = nylon(NYLON[0])[0], nylon(NYLON[1])[1]
    show = lambda d: ", ".join(f"{dict(m6='axle on plate', plate='plate', palm='printed palm')[k]} {v:.0f}" for k, v in d.items())
    out = [f"Largest bending in the simulated runs, at this seat: {seat_load():.2f} N m. The worst case has to hold {SAFETY:g} times that, {need:.1f} N m.", "",
           "IDEAS                                                       worst case holds   opens at   N m"]
    out += [f"  {name:58}{holds:12.1f}{'' if gap is None else f'{gap:13.1f}':13}   {why}" for name, holds, gap, why in ideas()]
    out += ["", f"THE JOINT, N m. Worst case: {show(now)}. So {min(now.values()):.0f}, {min(now.values()) / seat_load():.1f} times the largest load. Data sheets and a screw that stretches: {show(top)}.",
            f"With a plate of 6061-T6 the worst case is {min(allowed('6061-T6').values()):.0f}. The M6 closes the joint up to {opens(tension(.7)):.1f} N m, above every load of the runs. "
            f"At {seat_load():.1f} N m the hand tilts by {PER_NM['tilt'] * seat_load():.0f} mrad, {1e-3 * PER_NM['tilt'] * seat_load() * (P.TIP - P.AXLE_SEAT):.1f} mm at the toes.", ""]
    for hit in HITS:
        force, bend = fall(hit)
        out.append(f"FALL of {FALL:.0f} mm on the {hit}: {force:.0f} N, {bend:.0f} N m. Worst case holds {survives(hit, min(now.values())):.0f} mm, data sheets {survives(hit, min(top.values())):.0f} mm. "
                   f"The old joint: {survives(hit, floor(P.BEND[0], True)):.1f} mm at best.")
    out += ["", f"WEAK POINT. It has to hold {need:.1f} N m in its worst case and let go before anything else bends, below {min(now.values()):.0f}. Four nylon screws let go somewhere between {low:.0f} and {high:.0f} N m, "
            f"so nobody can say what breaks first. And whatever lets go at {low:.0f} N m does so in a drop of {survives('frame', low):.0f} mm on the frame. DROPPED: the cheap part that breaks is the printed palm.",
            "", f"COUPON. {PASS:g} kg on the shaft, {LEVER:.0f} mm from the printed back, is {pull():.1f} N m, {pull() / seat_load():.2f} times the largest load."]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.joint", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--solid", action="store_true")
    ap.add_argument("--size", type=float, default=3.2, help="largest edge of an element, mm")
    a = ap.parse_args()
    print(text())
    for coupon in (False, True) if a.solid else ():
        for axis in "yz":
            for lever in (LEVER,) if coupon else (130., 70.):
                for r in solid(axis, lever, coupon, a.size):
                    print("coupon" if coupon else "palm  ", f"about {axis}, force {lever:.0f} mm in front:", {k: round(v, 2) if isinstance(v, float) else v for k, v in r.items()}, flush=True)


if __name__ == "__main__":
    main()
