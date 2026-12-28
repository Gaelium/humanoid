"""Force sensor in the wrist: what it feels, what passes it by, what the parts of the unit around it hold. Drawn in wristcad.py. A CONCEPT, all calculated, nothing measured.

  python -m hardware.hand.cell              the reading, then the parts of the unit with load and limit, then the bench trials and what is not calculated

THE UNIT. The foot with the bearings of the palm hangs on the hub by two leaves of spring steel, one in front and one behind. They are soft along the axle only: bending, side force and twist
go through them. Behind the unit hangs the cell, a 50 kg bar. An M5 holds its lower end to the bracket of the foot, with two flat pads between, an M3 ties its upper end to the tongue of the hub. A push goes
from the foot through the bar into the hub: the bar takes share() of it, the leaves the rest.
WHY THIS ONE. A bar of 50 kg needs no end stops: the largest push of all simulated crashes, 343 N, asks two thirds of what it is rated for. So the four holes, the pins and the
adapter of the concept of 26 December are gone, and the reading never stands still, however hard the push is. Price: twice the noise and drift of a 20 kg bar, .02 to .05 N and .05 N per degree C.
Compared by numbers (27 December 2026, calculated): a 130 mm bar alone stands 65 mm out to both sides and weighs 540 g with its plates; an S-shaped cell has no data for loads across it; two leaves
with hand-made blocks weigh 433 g and need hand-made fits. This one: 332 g with axle, wheels and pinions. Its sheets are cut by a laser, and what is left to do by hand stands on the page, wristcad.BY_HAND.
PRICE OF TWO UNITS, parts.csv, mostly guesses: 293 dollars, against 196 for two of the concept of 26 December. 27 of that are toothed wheels, which the old sum did not have: 266 against 196 for the same things.
So it is lighter and simpler, not cheaper.
NO STOP PROTECTS IT. Beyond most() on the hand the bar passes the overload that its maker allows, 588 N. That is 1.8 times the largest push of the simulated runs.
THE M3 STANDS AT PULL_Z, the middle height of the leaves. Under bending the foot turns about that height, so bending moves the end of the bar hardly at all: leak(). Its head and a nut clamp the bar between
two washers, a second nut locks its thread in the tongue, so no thread with play lies in the way of the force. Between the nuts free() mm of it can bend, and that keeps side loads small.
ZERO. Turn the M3 into the tongue until its head just touches the bar, tighten the nut at the bar, then the one at the tongue, with nothing on the hand. What strain is left is read as zero and
taken off by the program: a tenth of a turn too far is 90 N. The scale comes from a weight hung on the hand.
THE HEAD OF THE LOWER M5 lies in a counterbore of the bracket, W.HEAD_SINK, and stands 1.65 mm out of it instead of 5. Screw, torque, pads and both faces of the seat are the same as before, so the bar sits as it sat. New are the 3 mm of
sheet that carry the head, three rows, and a screw that uses all of the thread in the bar. A countersunk screw would lie flush and was not taken: on a cone the same torque pulls a fifth less, flat_head(). At 1.5 times the largest load
of the runs the bar would then turn on its pads, 3.9 N m against 3.4, where it holds now with 4.2, and with the 6.1 N m that two tables give for such an M5 of class 12.9 (others 8 to 10) at the largest load itself.
CLAMPS. Leaves and sheets are held by friction, clean and dry. What counts is what has to pass one face: a sheet on the outside of the stack holds nothing, it hangs on the screws itself. 10 N m on an
M5 of class 12.9 are 73 % of its proof load. If a face slips after all, the screws bear in their holes, .2 to .3 mm later, and the zero moves.
MODEL. Beams in space with shear. The bar is a stiffness of 6 x 6 from its own finite element model, bricks of 8 nodes with extra shapes, clamped at both ends: KC and STRAINS. Hub, foot and
the clamped ends of the bar are rigid. tests/test_hand.py checks beams and frame against the textbook. Nobody has checked the bar's model but by its rated output: it gives 1.08 mV/V, its page 1.0.
LOADS. wrist.TOP at the seat of the axle times joint.SAFETY, and all that the printed palm holds, each with TWIST and PUSH times the same factor, in the worst directions together. In the runs they
never came together. PUSH is the largest reading of the simulated sensor in crashes (a study's number, not read a second time). Until 27 December it stood here without a factor.
HELP OF THE BAR. In this model the bar carries a part of the bending around it. If it gave none, the friction of the leaves' clamps would be asked for 1,045 to 1,149 N where they hold 1,050, at all that the palm
holds: a separate reader's number for a push without a factor. Then a leaf may slide by the .2 mm of its holes and the zero moves. At 1.5 times the largest load of the runs it holds without help.
A robot that tips over is not covered, like at the palm.
AFTER A CRASH read the zero again. Above the largest load of the simulated runs the bar may turn on its pad by a fraction of a degree: slips().
WHAT THE SIMULATION KNOWS. rig/g7.py CELLS has an "honest" sensor: leak, scale, drift, delay and the weight that hangs on it, and robot/package.py UNITS the weight and the size as "drawn". Both are off by
default. Their numbers are those of this unit, the errors half as large again: tests/test_wrist_unit.py compares them.
The first 60 requests of dev150 with both on (pkg5-unit60, controller known, firstbuild, simulated, not checked by anybody else): 53 delivered with touch, 55 without a wrist, 54 with the old concept. The two
that are lost, plate 3 and sink 57, hit something with the lower end of the bar, 45 mm below the pitch axis: the planner does not know that it is there. Told by hand it finds other programs for both, and one for each of the 56 that had one: planned, not run.
"""
from functools import lru_cache
import itertools
import json
from math import cos, hypot, pi, radians, sin, sqrt
from pathlib import Path

import numpy as np

from . import joint, params as P, wrist, wristparams as W

G = 9.81
STEEL, ALU = 205000., 71700.                    # MPa, stiffness of spring steel and screws, and of 7075
TWIST, PULL, PUSH = 2.81, 28.9, 343.            # N m, N, N: see LOADS
YIELD = dict(joint.YIELD, spring=1448., screw=940., screw8=640., bar=276.)          # MPa. 1075 blue temper: 210,000 psi, sendcutsend.com, read 27 December 2026. Screws 10.9. The bar is LY12CZ, phidgets.com/?prodid=226, an alloy like 2024-T4 that yields later: the 276 of 6061-T6 stay here as the careful value
CORE = {3.: 2.39, 4.: 3.14, 5.: 4.02, 6.: 4.77}                        # mm, core of a coarse thread
CLAMP = dict(bar_top=(3., 1.2), spacers=(4., 3.4), bar_low=(5., 8.), stack=(5., 10.), axis=(6., 7.))          # thread and N m with a key. The six of the stack 12.9, the others 10.9, wristcad.CLASSES. The M4 are countersunk: a table gives 3.4 for a
                            # flat head of 10.9, 80 % of a cylinder head, engineersedge.com, a search result of 27 December 2026
HEAD5 = 4.25                                                           # mm, radius of the head of an M5, ISO 4762
WEAK = .7                                                              # a screw may have 30 % less tension than its torque should give
RUB = .15                                                              # friction of clean dry metal, assumed
SKEW, BURR = .1, .05        # degrees by which the leaves are out of parallel, and mm by which foot and hub may be stacked differently. Guesses: all three layers of both come from one sheet,
                            # so what is left is burr and dirt. .03 mm over 18 mm are .1 degrees
GIVE = .25                  # mm by which a leaf may be free behind the edge of a clamp. A guess
KC = np.diag([19057., 43587., 282000., 3840190., 5321426., 1947034.])  # N/mm and N mm/rad between the clamped ends of the bar, from its finite elements, x across it, z along it
STRAINS = np.array([.125, .0462, .0231, 8.71e-3, 3.29e-3, 11.42e-3])   # MPa at the worst point of the bar for one N or one N mm of each, same model. Their sum is more than can come together
BRIDGE = dict(volt=3.3, gain=1e-3, noise=(.15e-6, .30e-6), rate=(80, 320))        # supply, rated output per volt (phidgets.com/?prodid=226), noise in V at these readings per second: the first by
                            # the data sheet of the NAU7802 at a gain of 128 as a study read it, the second if the noise grows as it does from 10 to 80 readings
DRIFT = 5e-3 * G            # N per degree C at the cell, its page: 5 g. Creep: 50 g in an hour under full load
SIMULATED = 92.             # g of the simulated robot in the same place: spindle 46, trunnion 14, two wheels of 16. robot/package.py


# --- beams and rigid bodies -------------------------------------------------------------------------------------------------
def bar(a, b, wide, thick, flat=(1., 0., 0.), e=STEEL):
    """Stiffness of a straight beam between two points in space, 12 x 12, N and mm. ``flat`` is the way in which it is thin. wide = 0: a round rod of this thickness."""
    g, L = e / 2.6, float(np.linalg.norm(np.subtract(b, a)))
    x = np.subtract(b, a) / L
    y = np.array(flat) - x * (x @ np.array(flat))
    y /= np.linalg.norm(y)
    if wide:
        area, iz, iy, j, k = wide * thick, wide * thick**3 / 12., thick * wide**3 / 12., wide * thick**3 / 3. * (1. - .63 * thick / wide), 5. / 6.
    else:
        area, iz = pi * thick**2 / 4., pi * thick**4 / 64.
        iy, j, k = iz, 2. * iz, .9
    K = np.zeros((12, 12))
    for c, v in ((0, e * area / L), (3, g * j / L)):
        K[np.ix_((c, c + 6), (c, c + 6))] += v * np.array([[1., -1.], [-1., 1.]])
    for i, (u, r, s) in ((iz, (1, 5, 1.)), (iy, (2, 4, -1.))):
        f = 12. * e * i / (k * g * area * L * L)
        m = e * i / (L**3 * (1. + f)) * np.array([[12., 6. * L, -12., 6. * L], [6. * L, (4. + f) * L * L, -6. * L, (2. - f) * L * L], [-12., -6. * L, 12., -6. * L], [6. * L, (2. - f) * L * L, -6. * L, (4. + f) * L * L]])
        d = np.array([1., s, 1., s])
        K[np.ix_((u, r, u + 6, r + 6), (u, r, u + 6, r + 6))] += m * np.outer(d, d)
    T = np.kron(np.eye(4), np.stack([x, y, np.cross(x, y)]))
    return T.T @ K @ T, T


def shift(d):
    """Motion of a point ``d`` away from the middle of a rigid body, from the motion of the body."""
    (x, y, z), T = d, np.eye(6)
    T[:3, 3:] = [[0., z, -y], [-z, 0., x], [y, -x, 0.]]
    return T


class Frame:
    """Rigid bodies joined by beams and by the bar. Loads act on one body at its middle, one body stands still."""

    def __init__(self):
        self.ref, self.nodes, self.rows = {}, [], []

    def body(self, name, at=(0., 0., 0.)):
        self.ref[name] = np.array(at, float)

    def node(self, at, body=None):
        if body is None:
            body = f"node{len(self.nodes)}"
            self.body(body, at)
        self.nodes.append((body, np.array(at, float)))
        return len(self.nodes) - 1

    def beam(self, tag, a, b, wide, thick, cuts, flat=(1., 0., 0.), e=STEEL):
        p, q = self.nodes[a][1], self.nodes[b][1]
        ids = [a] + [self.node(p + (q - p) * i / cuts) for i in range(1, cuts)] + [b]
        for i, j in zip(ids, ids[1:]):
            k, t = bar(self.nodes[i][1], self.nodes[j][1], wide, thick, flat, e)
            self.rows.append((tag, i, j, k, t))

    def spring(self, tag, a, b, stiff):
        """``stiff`` 6 x 6 at the middle between two nodes. Read as the load that b's side puts on a's side."""
        p, q = self.nodes[a][1], self.nodes[b][1]
        B = np.hstack([-shift(.5 * (q - p)), shift(.5 * (p - q))])
        self.rows.append((tag, a, b, B.T @ stiff @ B, stiff @ B))

    def solve(self, still, loaded):
        """{tag: [6 or 12 x 6 matrices: what each piece carries for a unit load of each kind]} and the motion of the loaded body. Beams: (in space, in their own axes)."""
        names = [n for n in self.ref if n != still]
        at = {n: 6 * i for i, n in enumerate(names)}
        K, maps = np.zeros((6 * len(names),) * 2), []
        for tag, i, j, k, _ in self.rows:
            R = np.zeros((12, len(K)))
            for r, n in ((0, i), (6, j)):
                body, x = self.nodes[n]
                if body in at:
                    R[r:r + 6, at[body]:at[body] + 6] = shift(x - self.ref[body])
            K += R.T @ k @ R
            maps.append(R)
        f = np.zeros((len(K), 6))
        f[at[loaded]:at[loaded] + 6] = np.eye(6)
        u, out = np.linalg.solve(K, f), {}
        for (tag, _, _, k, t), R in zip(self.rows, maps):
            out.setdefault(tag, []).append((k @ R @ u, t @ k @ R @ u) if len(t) == 12 else (t @ R @ u,) * 2)
        return u[at[loaded]:at[loaded] + 6], out


def pad():
    """Width and height in mm of the face between bracket, pads and bar."""
    return W.CELL["square"], W.PAD[1] - (W.PULL_Z + 7.5 - W.CELL["long"])


@lru_cache(maxsize=None)
def unit(sensor=True, skew=0., burr=0., sheet=0., give=0.):
    """(motion of the foot at the pitch axis, what every piece carries) for unit loads on the foot there. ``sheet``: mm by which the leaves are thicker, ``give``: see GIVE."""
    f, t, (low, high) = Frame(), W.LEAF["t"] + sheet, W.LEAF["z"]
    f.body("hub")
    f.body("foot")
    for tag, s in (("front", 1.), ("rear", -1.)):
        x, off = s * (W.HALF + t / 2.), s * (burr / 2. + (high - low) * sin(radians(skew) / 2.))
        f.beam(tag, f.node((x, 0., high + give), "hub"), f.node((x + off, 0., low - give), "foot"), W.LEAF["wide"], t, 6)
    if sensor:
        z0, z1 = W.PULL_Z - W.CELL["holes"], W.PULL_Z
        b, (x0, x1), tongue = -sum(W.BRACKET) / 2., W.cell_x(), -sum(W.TONGUE) / 2.
        x = .5 * (x0 + x1)
        f.body("low", (b, 0., z0))
        f.beam("bracket", f.node((b, 0., W.FOOT_M5[0][1] - 3.5), "foot"), f.node((b, 0., z0), "low"), 29., W.SHEET4, 4, e=ALU)
        f.body("end", (x0, 0., z0))
        f.beam("pad", f.node((-W.BRACKET[1], 0., z0), "low"), f.node((x0, 0., z0), "end"), 2. * W.PAD[0], pad()[1], 1, (0., 0., 1.), ALU)
        f.body("top", (x, 0., z1))
        f.spring("cell", f.node((x, 0., z0), "end"), f.node((x, 0., z1), "top"), KC)
        f.body("tip", (tongue, 0., z1))
        f.beam("tongue", f.node((tongue, 0., high), "hub"), f.node((tongue, 0., z1), "tip"), 13., W.SHEET19, 3, e=ALU)
        near = -W.TONGUE[1] - W.NUT3
        f.beam("rod", f.node((near, 0., z1), "tip"), f.node((near - W.free(), 0., z1), "top"), 0., CORE[3.], 6, (0., 0., 1.))
    return f.solve("hub", "foot")


def at_axis(fx=0., side=0., bend=0., twist=0., way=0., lean=0.):
    """A load read at the seat of the axle, moved to the pitch axis: N, N m; ``way`` of the side force and ``lean`` of the bending in degrees around x."""
    F = np.array([fx, side * cos(radians(way)), side * sin(radians(way))])
    M = 1e3 * np.array([twist, bend * cos(radians(lean)), bend * sin(radians(lean))])
    return np.r_[F, M + np.cross([P.AXLE_SEAT, 0., 0.], F)]


# --- the reading ------------------------------------------------------------------------------------------------------------
def share(**how):
    """Part of a push along the axle that the bar feels."""
    return abs(float(unit(**how)[1]["cell"][0][0][0, 0]))


def stiff(sensor=True):
    """N/mm of the whole unit along the axle."""
    return 1. / float(unit(sensor)[0][0, 0])


def most():
    """N along the axle at which the bar gets the overload that its maker allows."""
    return W.CELL["most"] / share()


def leak(**how):
    """N that a reading, calibrated along the axle, is wrong by: for 1 N m of bending in the worst direction, for 1 N across, for 1 N m of twist."""
    row = unit(**how)[1]["cell"][0][0][0]
    got = [float(row @ v) / row[0] for v in (at_axis(bend=1., lean=0.), at_axis(bend=1., lean=90.), at_axis(side=1., way=0.), at_axis(side=1., way=90.), at_axis(twist=1.))]
    return hypot(*got[:2]), hypot(*got[2:4]), abs(got[4])


def crooked():
    """leak() with leaves and sheets as badly out of place as SKEW and BURR allow, the worse of both ways."""
    return tuple(max(v) for v in zip(leak(skew=SKEW, burr=BURR), leak(skew=-SKEW, burr=-BURR), leak(skew=SKEW, burr=-BURR)))


def noise():
    """{readings per second: N of noise in the force on the hand}"""
    per_N = BRIDGE["volt"] * BRIDGE["gain"] / W.CELL["rated"]
    return {r: n / per_N / share() for r, n in zip(BRIDGE["rate"], BRIDGE["noise"])}


def built():
    """What the manifest says about the wrist."""
    return json.loads(Path(__file__).with_name("manifest.json").read_text())["wrist"]


def hangs():
    """kg that the sensor weighs beside the hand: axle, foot, half of the leaves and of the bar. From the solids."""
    b = built()
    return 1e-3 * (b["grams"]["palm"] + b["grams"]["foot"] + .5 * b["grams"]["leaf"] - .5 * b["parts"]["cell"]["g"])


def ring(hand):
    """Hz at which a hand of this many kg swings on the unit, the arm behind it taken as rigid."""
    return sqrt(1e3 * stiff() / (hand + hangs())) / 2. / pi


def moves(name="palm"):
    """mm by which any corner of the foot moves against the hub at most. The gaps in the manifest have to be larger."""
    q, u = directions(name), unit()[0]
    corners = [(x, y, z) for x in (W.cell_x()[1], W.PLATE_X[1]) for y in (W.WIDE, -W.WIDE) for z in (W.LOW, 13.1)]
    return max(float(np.linalg.norm((shift(p) @ u @ q)[:3], axis=0).max()) for p in corners)


# --- strength ------------------------------------------------------------------------------------------------------------------
def cases():
    """{name: loads at the seat of the axle}"""
    top = max((r for r in wrist.TOP if r["tips"] is None), key=lambda r: r["bend"])
    s = joint.SAFETY
    return {"largest": dict(side=top["side"], bend=top["bend"], twist=TWIST, push=PUSH), "x 1.5": dict(side=s * top["side"], bend=s * top["bend"], twist=s * TWIST, push=s * PUSH),
            "palm": dict(side=131.5, bend=min(joint.allowed().values()), twist=s * TWIST, push=s * PUSH)}


CASES = {"x 1.5": "1.5 times the largest load of a robot that never tips over, 1.5 times the push of 343 N with it", "palm": "all that the printed palm holds, with 1.5 times the push of 343 N"}


def stress(e, wide, thick):
    """MPa at the worst corner of a flat beam for loads (6 x n) in its own axes: pull, bending both ways, shear and twist."""
    bend = abs(e[0]) / (wide * thick) + 6. * abs(e[5]) / (wide * thick**2) + 6. * abs(e[4]) / (thick * wide**2)
    slip = 1.5 * np.hypot(e[1], e[2]) / (wide * thick) + 3. * abs(e[3]) / (wide * thick**2)
    return np.sqrt(bend**2 + 3. * slip**2)


def round_stress(e, d):
    """MPa at the skin of a round rod: pull and bending."""
    return abs(e[0]) / (pi / 4. * d**2) + 32. * np.hypot(e[4], e[5]) / (pi * d**3)


def on_screws(at, force, couple):
    """N on the most loaded of the screws at these (y, z). ``force`` (y, z) and ``couple`` around x, both at y = z = 0, one column for each load."""
    at = np.array(at)
    mid = at.mean(0)
    arm = at - mid
    turn = couple - (mid[0] * force[1] - mid[1] * force[0])
    return np.max([np.hypot(force[0] / len(at) - turn * a[1] / (arm**2).sum(), force[1] / len(at) + turn * a[0] / (arm**2).sum()) for a in arm], 0)


def preload(which, share_=WEAK):
    """N of tension in a screw tightened by CLAMP, in the worst case."""
    d, torque = CLAMP[which]
    return joint.tension(share_, torque, d)


def flat_head(torque=CLAMP["bar_low"][1], share_=WEAK):
    """The same for the lower M5 of the bar if it had a countersunk head: as much friction as joint.NUT_FACTOR means below a cylinder head, 8.5 mm outside on a hole of 5.3, but on a cone of 90 degrees that reaches to 9.4."""
    thread, d2, hole = .8 / 2. / pi, 4.48 / 2. / cos(radians(30.)), W.HOLES[5.][0] / 2.
    rub = (joint.NUT_FACTOR * 5. - thread) / (d2 + .5 * (HEAD5 + hole))
    return share_ * 1e3 * torque / (thread + rub * (d2 + .5 * (4.7 + hole) / sin(radians(45.))))


def gapes(force, outer, inner):
    """N mm at which a ring that is pressed on with ``force`` begins to lift at one side."""
    return force * (outer**2 + inner**2) / (8. * outer)


@lru_cache(maxsize=None)
def directions(name, step=15):
    """Loads at the pitch axis of one case, 6 x n: every direction of side force and bending, both ways of twist and push."""
    c = cases()[name]
    push = c["push"]
    return np.array([at_axis(p, c["side"], c["bend"], s * c["twist"], way, lean) for way in range(0, 360, step) for lean in range(0, 360, step) for s in (1., -1.) for p in (push, -push)]).T


@lru_cache(maxsize=None)
def strength(name, sheet=0.):
    """The worst of all directions for everything between hub and foot, by the frame."""
    q = directions(name)
    got = unit(True, 0., 0., sheet)[1]
    t, out = W.LEAF["t"] + sheet, dict(leaf=0., leaf_N=0., faces={})
    for tag in ("front", "rear"):
        for e in (r[1] @ q for r in got[tag]):
            out["leaf"] = max(out["leaf"], *(float(stress(v, W.LEAF["wide"], t).max()) for v in (e[:6], e[6:])))
            out["leaf_N"] = max(out["leaf_N"], float(abs(e[0]).max()))
    (high, low), root = W.LEAF["z"][::-1], W.FOOT_M5[0][1] - 3.5
    top, low_ = {k: (got[k][0][0][:6] @ q, high) for k in ("front", "rear", "tongue")}, {"rear": (got["rear"][-1][0][6:] @ q, low), "bracket": (got["bracket"][0][0][:6] @ q, root)}
    for text, at, rows in (("front leaf on the hub", W.HUB_M5, [top["front"]]), ("rear leaf and tongue on the hub", W.HUB_M5, [top["rear"], top["tongue"]]), ("rear leaf and bracket on the foot", W.FOOT_M5, list(low_.values()))):
        out["faces"][text] = float(on_screws(at, sum(v[1:3] for v, _ in rows), sum(v[3] - z * v[1] for v, z in rows)).max())
    out["rod"] = max(float(round_stress(v, CORE[3.]).max()) for r in got["rod"] for e in (r[1] @ q,) for v in (e[:6], e[6:]))
    out["rod_Nm"] = max(1e-3 * float(np.hypot(v[4], v[5]).max()) for r in (got["rod"][0], got["rod"][-1]) for e in (r[1] @ q,) for v in (e[:6], e[6:]))
    out["bracket"] = max(float(stress(v, 29., W.SHEET4).max()) for r in got["bracket"] for e in (r[1] @ q,) for v in (e[:6], e[6:]))
    out["tongue"] = max(float(stress(v, 13., W.SHEET19).max()) for r in got["tongue"] for e in (r[1] @ q,) for v in (e[:6], e[6:]))
    c = got["cell"][0][0] @ q
    out["cell"], out["cell_MPa"] = float(abs(c[0]).max()), float((STRAINS @ abs(c)).max())
    e = np.concatenate([v for r in got["pad"] for u in (r[0] @ q,) for v in (u[:6], u[6:])], 1)      # in space: around x the bar turns on its pad, around y and z it tips
    out["pad_tip"], out["pad_turn"] = float((abs(e[4]) + abs(e[5]) * pad()[1] / pad()[0]).max()), float(abs(e[3]).max())
    out["pry"] = float(abs(got["bracket"][0][0][4] @ q).max())
    return out


def bearings(name):
    """N on the front and on the rear bearing 6801 of the axle."""
    c, half = cases()[name], W.RACE[2] / 2.
    rear, front = W.REAR + half, W.FORE + half
    m = 1e3 * c["bend"] + c["side"] * (P.AXLE_SEAT - front)
    return m / (front - rear) + c["side"], m / (front - rear)


def buckles(sheet=0.):
    """N at which a leaf, clamped at both ends, gives way sideways."""
    return 4. * pi**2 * STEEL * W.LEAF["wide"] * (W.LEAF["t"] + sheet)**3 / 12. / (W.LEAF["z"][1] - W.LEAF["z"][0] + 2. * GIVE)**2


def fit():
    """MPa that leaves carry before anything pulls, because the clamps are out of line by SKEW and BURR."""
    L, t = W.LEAF["z"][1] - W.LEAF["z"][0], W.LEAF["t"]
    return 3. * STEEL * t * BURR / L**2 + 2. * STEEL * t * radians(SKEW) / L


def slips(name):
    """(N mm that try to turn the bar around its M5, N mm of friction there in the worst case, degrees by which it turns if friction gave nothing at all). That breaks nothing: the bar
    follows the foot and the reading gets a new zero."""
    q, z = directions(name), W.PULL_Z
    u = unit()[0] @ q
    off = abs(u[1] + u[5] * W.cell_x()[1] - u[3] * z).max()
    return strength(name)["pad_turn"], RUB * preload("bar_low") * pad()[1] / 2.7, float(np.degrees(off / W.CELL["holes"]))


def margins(name="palm"):
    """The parts of the unit that have a formula: (part, what is asked, value, limit, unit). A value above its limit is a fault. The case is in the value, no other factor. main() names what is not calculated."""
    r = [strength(name, s) for s in (0., W.LEAF_TOL, -W.LEAF_TOL)]            # as drawn and with the thickest and thinnest leaf that the shop allows
    top = lambda k: max(x[k] for x in r)
    c, m4, m5, m6, low = cases()[name], preload("spacers"), preload("stack"), preload("axis"), preload("bar_low")
    front, rear = bearings(name)
    moment = lambda x: 1e3 * c["bend"] + c["side"] * (P.AXLE_SEAT - x)          # N mm across the axle at x
    a7 = YIELD["7075-T6"]
    tight, left = preload("bar_low", 1.3), W.SHEET4 - W.HEAD_SINK[1]                 # the head of the lower M5 of the bar in its counterbore: its rim takes N on each mm
    rim = tight / (2. * pi * HEAD5) + top("pad_tip") / (pi * HEAD5**2)
    (y0, z0), (y1, z1) = W.BRACKET_LOW
    beside = y0 + (y1 - y0) * (W.PULL_Z - W.CELL["holes"] - z0) / (z1 - z0)     # half width of the bracket there
    rows = [("leaves", "stress with the stress of a crooked fit", top("leaf") + fit(), YIELD["spring"], "MPa"),
            ("leaves", "push along one leaf, buckling", top("leaf_N"), buckles(-W.LEAF_TOL), "N")]
    rows += [("M5 of the stack", "friction, " + k, max(x["faces"][k] for x in r), RUB * m5, "N") for k in r[0]["faces"]]
    rows += [("M3 of the bar", "stress between its nuts", top("rod"), YIELD["screw"], "MPa"),
             ("M3 of the bar", "bending at its washers, lift-off", 1e3 * top("rod_Nm"), gapes(preload("bar_top"), 7., 5.), "N mm"),
             ("bar", "along its measuring axis, largest overload of its page", top("cell"), W.CELL["most"], "N"),
             ("bar", "stress from all six loads, added up", top("cell_MPa"), YIELD["bar"], "MPa"),
             ("M5 of the bar", "tips on its pad, which stands on an edge then", top("pad_tip"), low * (pad()[1] - 7.5), "N mm"),
             ("bracket", "stress", top("bracket"), a7, "MPa"),
             ("bracket", "sheared below the head in its counterbore, 30 % too tight, all that tips the bar on one side", rim / left, .577 * a7, "MPa"),
             ("bracket", "bent there, from the rim of the head to that of the counterbore", 6. * rim * (W.HEAD_SINK[0] / 2. - HEAD5) / left**2, a7, "MPa"),
             ("bracket", "bent across the counterbore, one half of the pad presses", (tight * pad()[1] / 8. + top("pad_tip") / 2.) / ((2. * beside - W.HEAD_SINK[0]) * W.SHEET4**2 / 6.), a7, "MPa"),
             ("bar", "thread of the lower M5, 30 % too tight", tight / (.5 * pi * 5. * W.CELL["square"]), .577 * YIELD["bar"], "MPa"),
             ("tongue", "stress", top("tongue"), a7, "MPa"),
             ("M5 of the stack", "the bracket pries at them", top("pry") / (3. * 5.4), m5, "N"),
             ("M5 of the stack", "threads in a .250 sheet, 30 % too tight", preload("stack", 1.3) / (.5 * pi * 5. * W.SHEET4), .577 * a7, "MPa")]
    # bearing plate on the foot: three M5 press a face of 15.4 x 34.8 mm. Below the bearing the plate is 34.8 mm wide less two windows
    lean = moment(W.PLATE_X[0]) + c["push"] * -W.FOOT_M5[0][1]
    high = W.LEAF["z"][0] - W.LOW
    turn = 1e3 * c["twist"] + c["side"] * -W.FOOT_M5[0][1]
    rows += [("bearing plate", "lifts off the foot", lean, 3. * m5 * high / 6., "N mm"),
             ("bearing plate", "bending below the bearing", 6. * lean / ((2. * W.WIDE - 2. * (W.WINDOWS[1][1] - W.WINDOWS[1][0])) * W.SHEET4**2), a7, "MPa"),
             ("bearing plate", "slides on the foot, one screw", c["side"] / 3. + turn / (2. * W.FOOT_M5[0][0]), RUB * m5, "N"),
             ("spacers", "pull of the pair on one side", front * (W.POST[0] + W.SHEET19 / 2.) / (2. * (W.POSTS[0][1] - W.POSTS[2][1])), m4, "N"),
             ("spacers", "their ends lift off", front / 4. * W.POST[0] / 2., gapes(m4, W.POST[1], W.POST[2]), "N mm"),
             ("axle", "bending at the front bearing", 32. * moment(W.FORE + W.RACE[2]) / (pi * W.RACE[0]**3), 300., "MPa"),
             ("bearings 6801", "front one, standing still", front, 1040., "N"),
             ("bearings 6801", "glue between axle and inner rings, a push", c["push"] / (2. * pi * W.RACE[0] * W.RACE[2]), 5., "MPa")]
    # hub: the legs hold the M6 of the pitch axis at |y| 12.55 to 18, the ball bearings stand 57.7 mm apart
    arm = W.ARM[0] + W.BALL[2] / 2.
    radial = hypot(c["side"] / 2. + moment(0.) / (2. * arm), c["push"] / 2.)
    leg, tall = W.HUB_WIDE - W.LEGS[0], W.LEAF["z"][1]
    rows += [("legs of the hub", "bending, one side takes half of the push", 6. * (radial / 2. * tall) / (leg * W.SHEET4**2) + 6. * (c["side"] / 2. * tall) / (W.SHEET4 * leg**2), a7, "MPa"),
             ("M6 of the pitch axis", "seat of a bearing slides, one side", radial, RUB * m6, "N"),
             ("M6 of the pitch axis", "inner ring lifts off", radial * (arm - W.GEAR_Y[1]), gapes(m6, W.RING[1], W.RING[0]), "N mm"),
             ("pitch wheels", "pressure below the inner rings", preload("axis", 1.3) / (pi / 4. * (W.RING[1]**2 - W.RING[0]**2)), a7, "MPa"),
             ("pitch wheels", "pressure at the tabs, servo at stall", 1e3 * W.STALL_NM * W.TEETH["pitch"][0] / W.TEETH["pitch"][1] / (2. * 9.7) / ((W.TAB[1] - W.TAB[0]) * W.SHEET4), a7, "MPa")]
    return rows


TRIALS = """BENCH TRIALS, before any palm goes on the axle. The hub is held by its M6 in a vice, a kitchen scale and water bottles are the weights:
  SCALE  Hang 1, 2, 3, 4 and 5 kg on the end of the axle with the axle pointing down, then the same with it pointing up. The reading follows in proportion both ways, within 2 % after one common
         factor. Every step of 100 g from -500 to +500 g changes it: else something in the way of the force is loose.
  BEND   Axle level, 2 kg at its end: about 1 N m. Turn the unit by 90 degrees four times. After the weight itself is taken off, the reading stays within {bend:.1f} N.
  ZERO   Push with 30 kg on a bathroom scale ten times. The zero comes back within .5 N. Then one hour with 5 kg: creep below .3 N."""


def show(rows):
    for part, what, value, limit, unit_ in rows:
        print(f"  {part:22} {what:55} {value:8.0f} of {limit:6.0f} {unit_:5} {value / limit:4.0%}" if limit >= 10. else f"  {part:22} {what:55} {value:8.2f} of {limit:6.2f} {unit_:5} {value / limit:4.0%}")


def main():
    print("CONCEPT of the wrist with a force sensor. Calculated, nothing built or measured.\n")
    print(f"Along the axle {stiff():.0f} N/mm, the two leaves alone {stiff(False):.0f}. The bar feels {share():.1%} of a push. It gets its rated {W.CELL['rated']:.0f} N at {W.CELL['rated'] / share():.0f} N on the hand, "
          f"the {W.CELL['most']:.0f} N that its maker allows at {most():.0f} N. No stop protects it beyond that.")
    for text, v in (("as drawn", leak()), (f"leaves {SKEW} degrees out of parallel and sheets {BURR} mm out", crooked())):
        print(f"Wrong by {v[0]:.3f} N for each N m of bending, {v[1]:.4f} N for each N across, {v[2]:.3f} N for each N m of twist: {text}.")
    print("Noise " + ", ".join(f"{n:.3f} N at {r} readings a second" for r, n in noise().items()) + f". {DRIFT / share():.3f} N for each degree C. A hand of .6 kg rings at {ring(.6):.0f} Hz with {hangs():.2f} kg of the wrist beside it.")
    data = built()
    print(f"By its solids the part that pitches weighs {data['pitching']['g']:.0f} g, {data['pitching']['mm'][0]:.0f} mm in front of the pitch axis. The simulated robot has {SIMULATED:.0f} g there.")
    for name, text in CASES.items():
        print(f"\n{text}")
        show(margins(name))
        m, held, angle = slips(name)
        print(f"  The bar {'stays where it is: ' if m < held else 'slips a little around its M5: '}{m / 1e3:.1f} N m ask for it, friction holds {held / 1e3:.1f}." + ("" if m < held else f" It turns by at most {angle:.2f} degrees, nothing breaks. Read the zero again, try the M5."))
    print("\n" + TRIALS.format(bend=crooked()[0] + .1))
    print("NOT calculated: fatigue, a blow shorter than 5 ms, the glue of the inner rings when it is cold or greasy, the wire of the bar. Arms, drives and yaw joint: python -m hardware.hand.yoke")


if __name__ == "__main__":
    main()