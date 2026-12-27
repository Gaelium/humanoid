"""Force sensor in the wrist: what it feels, what passes it by, what the leaves around it hold. The unit is drawn in wristcad.py. A CONCEPT, all calculated, nothing measured.

  python -m hardware.hand.cell

ORDER. A load that a robot asks for that never tips over must not go through the cell, and a crash must not break it.
HOW. The carriage hangs on the hub by two leaves of spring steel, 39 mm apart. They are soft along x only. The cell sits beside them behind a strip of the same sheet and an M3 screw,
which are soft too: strip and cell take share() of a push, the leaves the rest. After W.STOP mm the two pins touch, at stops(), and every further newton goes through them.
So the cell never gets more than most(), however hard the blow is. Bending, side force and twist go through the leaves, but for a few newtons that the M3 screw passes on.
THE STOPS HAVE TO COME LATE ENOUGH. Once a pin touches, the reading stands still. The guard of the controller stops at 46.6 N beyond the weight of the hand, and hand and carriage pull
with some 8 N themselves: NEED. If the pins touched before that, the cell part of the guard would never trip. touches() counts with a sheet that is SHEET thinner, with clamps that
give and with SLACK less play. TRY IT on the bench: hang 5.6 kg on the hand, then turn it over and press with as much. The reading has to follow in proportion both ways. If it stops
early on one side, the carriage doesn't stand in the middle: a shim of .1 mm between a leaf and its block moves it. The holes need not be trusted for that.
THREADS. The adapter in the cell has an M5 outside and an M3 inside. Loose, they have loose() mm of play, by the usual limits 6H and 6g, and then the leaves alone hold the hand: a force
of 4 to 40 N changes nothing in the reading, and this dead zone lies around zero, where the controllers feel for 1 to 2 N. So the M3 screw comes from behind. Its head presses a washer
on the back of the cell and pulls the adapter against it, which takes the play out of both threads at once, with tight() newtons, many times most(). The adapter lies .3 mm deep, so
that the washer can't rest on it. A drop of thread locker on both threads. In front the strip sits between two nuts that are tightened against each other. No other thread lies in the
way of the force. Every number for the noise of the reading holds only for a tight screw. TRY IT: load the hand through zero in steps of 100 g. Every step has to change the reading.
ZERO AND SCALE. With the screw tight in the cell the two nuts are run up to the strip by hand, without bending it, while nothing pushes on the hand, and then tightened. What is left is
read and taken off by the program. The scale is found with a weight hung on the hand: then share() need not be known.
CLAMPS. A leaf is held by friction. Its bending in its own plane asks more of the screws than the pull along it: clamps() adds both for each screw. Clean and dry, not greased.
MODEL. A frame of beams in space with shear and with the stiffening that a pull along a leaf gives it. Hub, carriage and cell are rigid in it. test_hand.py checks it
against the textbook formula of a guided leaf. A separate reader made a plane model of the cell: about 3,800 N/mm, which would take another 2 % from the strip's part.
LOADS. wrist.TOP at the seat of the axle, times joint.SAFETY, in the worst directions. TWIST and PULL are the largest of the 106 metered runs in which the robot never tips over, whatever the
request: they came at other moments than the largest bending. A push was not metered. With the reading of the simulated sensor in the same lists, up to 343 N were pushed in
crashes (a study's number, not read a second time). The cell and the strip don't feel it, because beyond stops() the pins carry it. The leaves do a little if one hole of the four touches
before the others: one_hole().
WHAT THE SIMULATION DOESN'T KNOW. rig/g7.py has an ideal axial force with noise .21 N. Here come in: leak(), because the leaves are never quite parallel, gain(), because a side force
stiffens them, a ringing at ring() Hz, which nobody has simulated, the drift of the cell with its temperature, and the dead zone of a screw that has come loose.
"""
from functools import lru_cache
from itertools import product
import json
from math import cos, hypot, pi, radians, sin, sqrt, tan
from pathlib import Path

import numpy as np

from . import joint, params as P, wrist, wristparams as W

G = 9.81
PULL, TWIST = 28.9, 2.81    # N and N m, see LOADS. The pull stands here for the record: strength() takes more
NEED = 46.6 + 8.4           # N along the axle that must not reach the pins: the stop of control/guard.py, 2 x 23.3 beyond the weight, read 26 December 2026; and the weight of the broad hand, .59 kg, and of
                            # what else hangs on the leaves, .26 kg. The other controllers ask for less: a held object pulls with some 21 N
SKEW = .3                   # degrees by which the two leaves are out of parallel. A guess: .1 mm over the 24 mm between their clamps
SLACK = .15                 # mm by which the play of the pins may miss W.STOP on one side. A guess: about .13 on the diameter of a laser-cut hole, and the blocks are drilled by hand through the plates.
                            # A unit that misses by more fails the trial with 5.6 kg, see above
GIVE = .25                  # mm by which a leaf may be free behind the edge of a real clamp. A guess of the separate reader
THREADS = dict(M5=((4.480, 4.605), (4.361, 4.456)), M3=((2.675, 2.775), (2.580, 2.655)))      # mm, least and most pitch diameter of nut 6H and screw 6g, ISO 965, from memory
SHEAR = W.E_STEEL / 2.6
CORE3 = 2.39                # mm, core of an M3
BRIDGE = dict(volt=3.3, gain=1e-3, noise=(.15e-6, .30e-6), rate=(80, 320))        # supply, rated output per volt (Phidgets 3134), noise in V at these readings per second:
                            # the first by the data sheet of the NAU7802 at a gain of 128 as the study read it, the second if the noise grows as it does from 10 to 80 readings
DRIFT = 2e-3 * G            # N per degree C at the cell, its page: 2 g
AREA = {3.: 5.03, 4.: 8.78, 5.: 14.2}        # mm2, stress area of a screw
TENSION = .7 * 580.         # MPa in the screws of the clamps: 8.8 at 70 % of the proof load. 2.9 N m on an M4, 5.8 on an M5
RUB = .15                   # friction of metal on metal, assumed
SIMULATED = 92.             # g of the simulated robot in the same place: spindle 46, trunnion 14, two wheels of 16. robot/package.py
RACE_N = 1423.              # N that a 6901 carries standing still: 320 lbf, bearingsdirect.com/6901-2rs-ball-bearing-12x24x6mm-sealed, read 26 December 2026


def bar(a, b, wide, thick, push=0., flat=(1., 0., 0.)):
    """Stiffness of a straight beam between two points in space, 12 x 12, N and mm. ``flat`` is the way in which it is thin; ``push`` the force along it, + if it is pulled.
    wide = 0: a round rod of this thickness."""
    e, g, L = W.E_STEEL, SHEAR, float(np.linalg.norm(np.subtract(b, a)))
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
        q = e * i / (L**3 * (1. + f))
        m = q * np.array([[12., 6. * L, -12., 6. * L], [6. * L, (4. + f) * L * L, -6. * L, (2. - f) * L * L], [-12., -6. * L, 12., -6. * L], [6. * L, (2. - f) * L * L, -6. * L, (4. + f) * L * L]])
        m += push / (30. * L) * np.array([[36., 3. * L, -36., 3. * L], [3. * L, 4. * L * L, -3. * L, -L * L], [-36., -3. * L, 36., -3. * L], [3. * L, -L * L, -3. * L, 4. * L * L]])
        d = np.array([1., s, 1., s])
        K[np.ix_((u, r, u + 6, r + 6), (u, r, u + 6, r + 6))] += m * np.outer(d, d)
    T = np.kron(np.eye(4), np.stack([x, y, np.cross(x, y)]))
    return T.T @ K @ T, T


class Unit:
    """Leaves, strip and M3 screw between hub (fixed), carriage (node 0, rigid, at the pitch axis) and cell (fixed)."""

    def __init__(self, sensor=True, skew=0., sheet=0., give=0., cuts=8):
        """``sheet``: mm that the sheet is thicker, ``give``: mm that every leaf is free behind the edge of its clamps"""
        n = dict(W.LEAVES, t=W.LEAVES["t"] + sheet, z=(W.LEAVES["z"][0] - give, W.LEAVES["z"][1] + give))
        self.parts, self.xyz, self.sensor, self.leaf, self.strip = [], [np.zeros(3)], sensor, n["t"], W.STRIP["t"] + sheet
        (low, high), tip = n["z"], radians(skew) / 2.
        for name, x, s in zip(("rear", "front"), n["x"], (1., -1.)):
            top = np.array([x, 0., high])
            foot = top + (high - low) * np.array([s * sin(tip), 0., -cos(tip)])
            self.row(name, top, foot, n["wide"], n["t"], cuts, "hub", "carriage")
        if sensor:
            s, (z0, z1) = W.STRIP, W.STRIP["z"]
            head = np.array([s["x"], 0., z0])
            end = self.row("strip", np.array([s["x"], 0., z1 + give]), head, s["wide"], self.strip, cuts, "carriage", None)
            self.row("rod", head, head - [s["t"] / 2. + W.NUTS[0] + W.free(), 0., 0.], 0., CORE3, cuts, end, "cell")
        self.links()

    def row(self, name, a, b, wide, thick, cuts, first, last):
        """A beam in pieces. Its ends are clamped to a body by name, or joined to a node by number, or free for the next one."""
        ids = []
        for i in range(cuts + 1):
            if i == 0 and isinstance(first, int):
                ids.append(first)
                continue
            self.xyz.append(a + (b - a) * i / cuts)
            ids.append(len(self.xyz) - 1)
        self.parts.append(dict(name=name, ids=ids, wide=wide, thick=thick, flat=(0., 0., 1.) if name == "rod" else (1., 0., 0.), ends=(first, last)))
        return ids[-1]

    def links(self):
        """All displacements from the free ones: a clamped node follows its body."""
        fixed, tied = set(), set()
        for p in self.parts:
            for node, body in zip((p["ids"][0], p["ids"][-1]), p["ends"]):
                (tied if body == "carriage" else fixed if body in ("hub", "cell") else set()).add(node)
        free = [0] + [i for i in range(1, len(self.xyz)) if i not in fixed | tied]
        self.T = np.zeros((6 * len(self.xyz), 6 * len(free)))
        for c, i in enumerate(free):
            self.T[6 * i:6 * i + 6, 6 * c:6 * c + 6] = np.eye(6)
        for i in tied:
            x, y, z = self.xyz[i]
            self.T[6 * i:6 * i + 6, :6] = np.eye(6)
            self.T[6 * i:6 * i + 3, 3:6] = [[0., z, -y], [-z, 0., x], [y, -x, 0.]]

    def solve(self, load, second=False):
        """``load`` (Fx, Fy, Fz, Mx, My, Mz) on the carriage at the pitch axis, N and N mm. second: the pull along each piece changes how stiff it is."""
        push = {}
        for _ in range(6 if second else 1):
            K, keep = np.zeros((6 * len(self.xyz),) * 2), []
            for p in self.parts:
                for k, (i, j) in enumerate(zip(p["ids"], p["ids"][1:])):
                    k_, t = bar(self.xyz[i], self.xyz[j], p["wide"], p["thick"], push.get((p["name"], k), 0.), p["flat"])
                    d = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
                    K[np.ix_(d, d)] += k_
                    keep.append((p["name"], k, d, k_, t))
            f = np.zeros(self.T.shape[1])
            f[:6] = load
            u = self.T @ np.linalg.solve(self.T.T @ K @ self.T, f)
            ends = {}
            for name, k, d, k_, t in keep:
                e = k_ @ u[d]
                push[name, k] = float((t @ e)[6])
                ends.setdefault(name, []).append((e, t @ e))
        return u[:6], ends

    def cell(self, ends):
        """Force and couple that the M3 screw puts on the cell, N and N mm."""
        return -ends["rod"][-1][0][6:] if self.sensor else np.zeros(6)


def stress(rows, wide, thick):
    """MPa at the worst corner of a leaf or strip: pull, bending both ways, shear and twist."""
    worst = 0.
    for _, e in rows:
        for v in (e[:6], e[6:]):
            bend = abs(v[0]) / (wide * thick) + 6. * abs(v[5]) / (wide * thick**2) + 6. * abs(v[4]) / (thick * wide**2)
            slip = 1.5 * hypot(v[1], v[2]) / (wide * thick) + 3. * abs(v[3]) / (wide * thick**2)
            worst = max(worst, sqrt(bend**2 + 3. * slip**2))
    return worst


def at_axis(fx=0., side=0., bend=0., twist=0., way=0., lean=0.):
    """A load read at the seat of the axle, moved to the pitch axis: N, N m; ``way`` of the side force and ``lean`` of the bending in degrees around x."""
    F = np.array([fx, side * cos(radians(way)), side * sin(radians(way))])
    M = 1e3 * np.array([twist, bend * cos(radians(lean)), bend * sin(radians(lean))])
    return np.r_[F, M + np.cross([P.AXLE_SEAT, 0., 0.], F)]


@lru_cache(maxsize=None)
def unit(sensor=True, skew=0., sheet=0., give=0.):
    return Unit(sensor, skew, sheet, give)


@lru_cache(maxsize=None)
def along(sensor=True, sheet=0., give=0.):
    """(N/mm of the whole unit along x, share of a push that the cell feels)"""
    u, ends = unit(sensor, 0., sheet, give).solve(np.r_[1., np.zeros(5)])
    return 1. / u[0], float(unit(sensor, 0., sheet, give).cell(ends)[0])


def share():
    return along()[1]


def stops(play=None, sheet=0., give=0.):
    """N along the axle at which the pins touch."""
    return along(True, sheet, give)[0] * (W.STOP if play is None else play)


def touches():
    """(least, drawn, most) of it: a thin sheet, soft clamps and little play, and a thick sheet with much play."""
    return stops(W.STOP - SLACK, -W.SHEET, GIVE), stops(), stops(W.STOP + SLACK, W.SHEET)


def most(play=None, sheet=W.SHEET):
    """N that the cell can get along the axle, whatever the blow: at the stops, with the most play and the thickest sheet."""
    return along(True, sheet)[1] * stops(W.STOP + SLACK if play is None else play, sheet)


def held(fx, play=None, sheet=0.):
    """(N on the cell, N on the pins) for a push or a pull of fx N."""
    free = min(abs(fx), stops(play, sheet))
    return along(True, sheet)[1] * free, abs(fx) - free


def loose():
    """(least, most) (mm of play along the two threads of the adapter if nothing pulls them tight, N on the hand that change nothing in the reading then)."""
    out = [sum(nut[i] - screw[1 - i] for nut, screw in THREADS.values()) * tan(radians(30.)) for i in (0, 1)]
    return [(mm, mm * along(False)[0]) for mm in out]


def tight(torque=.5):
    """N with which the M3 screw presses its head on the cell and pulls the adapter against it, at least: 30 % less than the usual estimate."""
    return joint.tension(.7, torque, 3.)


def cases(sheet=0.):
    """{name: loads at the seat of the axle}. The first two times joint.SAFETY. fx: a push was not metered, so but for the delivered runs the carriage lies on the pins."""
    top = max((r for r in wrist.TOP if r["tips"] is None), key=lambda r: r["bend"])
    s, pushed = joint.SAFETY, stops(W.STOP + SLACK, sheet)
    return {"never tips over, x 1.5": dict(side=s * top["side"], bend=s * top["bend"], twist=s * TWIST, fx=pushed),
            "delivered, x 1.5": dict(side=s * 15.2, bend=s * joint.seat_load("delivered"), twist=s * 1.51, fx=s * 10.5),
            "all that the palm holds": dict(side=131.5, bend=min(joint.allowed().values()), twist=s * TWIST, fx=pushed)}


def on_screws(name, force, couple):
    """N on the most loaded screw of the clamp ``name``. ``force`` and ``couple`` that the leaf puts on it at x = 0, y = 0, z = 0, in the plane of the leaf: (y, z) and around x."""
    at = np.array(W.HOLD[name][1:])
    mid = at.mean(0)
    arm = at - mid
    turn = couple - (mid[0] * force[1] - mid[1] * force[0])
    each = force / len(at) + turn / (arm**2).sum() * np.c_[-arm[:, 1], arm[:, 0]]
    return float(np.hypot(*each.T).max())


def holds(name):
    """N that friction holds at one screw of a clamp, on both faces of the leaf. The countersunk head keeps the steel strip in its place."""
    return 2. * RUB * TENSION * AREA[W.HOLD[name][0]]


@lru_cache(maxsize=None)
def strength(name, sensor=True, sheet=0., push=0., step=15):
    """The worst of all directions of side force and bending. MPa in the leaves, in the strip and in the M3 screw, N across the cell, N along the most loaded leaf, share of what holds()
    says that the most loaded screw of each clamp needs. ``push``: N beyond the stops that land on one hole of the four, the worst, instead of on all."""
    c, out = cases(sheet)[name], dict(leaf=0., strip=0., rod=0., across=0., leaf_N=0., cell=0., clamps={n: 0. for n in W.HOLD})
    unit_ = unit(sensor, 0., sheet)
    singles = [unit_.solve(v)[1] for v in np.eye(6)]                # without the sensor the lock screws take the push
    holes = [(x, s * sum(W.WRIST_Y[:2]) / 2., z) for x, z in W.STOPS for s in (1., -1.)] if push else [None]
    for way in range(0, 360, step):
        for lean in range(0, 360, step):
            for sign, hole in product((1., -1.), holes):
                f = at_axis(sign * c["fx"] if sensor else 0., c["side"], c["bend"], sign * c["twist"], way, lean)
                if hole:
                    f = f + np.r_[np.zeros(3), np.cross(hole, [-sign * push, 0., 0.])]
                ends = {n: [(sum(w * s[n][i][0] for w, s in zip(f, singles)), sum(w * s[n][i][1] for w, s in zip(f, singles))) for i in range(len(singles[0][n]))] for n in singles[0]}
                for n in ("front", "rear"):
                    out["leaf"] = max(out["leaf"], stress(ends[n], W.LEAVES["wide"], unit_.leaf))
                    out["leaf_N"] = max(out["leaf_N"], abs(ends[n][0][1][0]))
                    for place, e, z in (("top", ends[n][0][0][:6], W.LEAVES["z"][1]), ("low", ends[n][-1][0][6:], W.LEAVES["z"][0])):
                        clamp = f"{n}_{place}"
                        out["clamps"][clamp] = max(out["clamps"][clamp], on_screws(clamp, e[1:3], e[3] - z * e[1]) / holds(clamp))
                if sensor:
                    c_ = unit_.cell(ends)
                    out["strip"], out["rod"] = max(out["strip"], stress(ends["strip"], W.STRIP["wide"], unit_.strip)), max(out["rod"], round_stress(ends["rod"], CORE3))
                    out["across"], out["cell"] = max(out["across"], hypot(c_[1], c_[2])), max(out["cell"], abs(c_[0]))
    return out


def round_stress(rows, d):
    """MPa at the skin of a round rod: pull and bending."""
    return max(abs(v[0]) / (pi / 4. * d**2) + 32. * hypot(v[4], v[5]) / (pi * d**3) for _, e in rows for v in (e[:6], e[6:]))


def worst(name, sensor=True):
    """strength() for the drawn sheet and for the thickest and the thinnest that the shop allows: the largest of each."""
    rows = [strength(name, sensor, s) for s in (0., W.SHEET, -W.SHEET)]
    return dict({k: max(r[k] for r in rows) for k in rows[0] if k != "clamps"}, clamps={n: max(r["clamps"][n] for r in rows) for n in W.HOLD})


def at_stop(play=None, sheet=0.):
    """MPa in leaves and strip when the carriage lies on the pins, and nothing else pulls."""
    u = unit(True, 0., sheet)
    _, ends = u.solve(np.r_[stops(W.STOP + SLACK if play is None else play, sheet), np.zeros(5)])
    return max(stress(ends[n], W.LEAVES["wide"], u.leaf) for n in ("front", "rear")), stress(ends["strip"], W.STRIP["wide"], u.strip)


def buckles(sheet=0.):
    """N at which a leaf, clamped at both ends, gives way sideways."""
    L, w, t = W.LEAVES["z"][1] - W.LEAVES["z"][0], W.LEAVES["wide"], W.LEAVES["t"] + sheet
    return 4. * pi**2 * W.E_STEEL * w * t**3 / 12. / L**2


def leak(skew=SKEW):
    """N that the reading, calibrated along the axle, is wrong by: for 1 N m of bending in the worst direction, and for 1 N across."""
    tilted, s = unit(True, skew), along()[1]
    got = [tilted.cell(tilted.solve(v)[1])[0] / s for v in (at_axis(bend=1., lean=0.), at_axis(bend=1., lean=90.), at_axis(side=1., way=0.), at_axis(side=1., way=90.))]
    return hypot(*got[:2]), hypot(*got[2:])


def gain(side):
    """Share by which the reading of 10 N changes when ``side`` N pull the hand across, along z, the worst way."""
    read = lambda f: unit().cell(unit().solve(f, True)[1])[0]
    return max(abs((read(at_axis(10., side, way=w)) - read(at_axis(0., side, way=w))) / read(at_axis(10.)) - 1.) for w in (90., 270.))


def noise():
    """{readings per second: N of noise in the force on the hand}. Only with a tight screw: see THREADS"""
    per_N = BRIDGE["volt"] * BRIDGE["gain"] / W.CELL["rated"]
    return {r: n / per_N / share() for r, n in zip(BRIDGE["rate"], BRIDGE["noise"])}


def hangs():
    """kg that swing on the leaves beside the hand: carriage, axle, collar, block of the strip and half of the leaves. From the solids."""
    g = built()["grams"]
    return 1e-3 * (g["palm"] + g["carriage"] + g["link"] + .5 * g["leaves"])


def built():
    """What the manifest says about the wrist."""
    return json.loads(Path(__file__).with_name("manifest.json").read_text())["wrist"]


def ring(hand):
    """Hz at which a hand of this many kg swings on the leaves with all that hangs there too, the arm behind taken as rigid."""
    return sqrt(1e3 * along()[0] / (hand + hangs())) / 2. / pi


def bearings(name):
    """N on the front and the rear bearing 6901."""
    c, wide = cases()[name], W.RACE[0][2]
    rear, front = (x + wide / 2. for x in W.RACE[1])
    m = 1e3 * c["bend"] + c["side"] * (P.AXLE_SEAT - front)
    return m / (front - rear) + c["side"], m / (front - rear)


def stub(name, arm=29.):
    """N m at the root of the more loaded stub axle, on the hub plate, if the arms carry it at |y| = ``arm``. Nobody has drawn these arms."""
    c = cases()[name]
    return 1e-3 * ((1e3 * c["bend"] + c["side"] * P.AXLE_SEAT) / (2. * arm) + .5 * hypot(c["side"], c["fx"])) * (arm - W.WRIST_Y[3])


def pins(push):
    """MPa between one pin and the holes of the two carriage plates if one pin alone takes all of it."""
    return push / (2. * W.STOP_PIN * (W.WRIST_Y[1] - W.WRIST_Y[0]))


def wheel(pull):
    """MPa of shear in the plastic around the four M3 of the roll wheel, whose lip holds the front bearing when something pulls on the hand. Half of the thread's surface counts."""
    return pull / (4. * .5 * pi * 3. * (W.WHEEL_SCREWS[0] - P.ROLL_GEAR[1] + P.ROLL_GEAR[0]))


def lock(push):
    """MPa on the thread of the two M4 of a hand without the sensor, which have only 2.2 mm of the carriage plate."""
    return push / (2. * 4. * (W.LOCK_SCREW - (W.WRIST_Y[3] - W.WRIST_Y[1])))


def main():
    k, s = along()
    low, drawn, high = touches()
    print("CONCEPT of the wrist with a force sensor. Calculated, nothing built or measured.\n")
    print(f"Along the axle {k:.0f} N/mm, without the cell {along(False)[0]:.0f}. The cell feels {s:.0%} of a push. The pins touch at {drawn:.0f} N, with the tolerances of sheet, play and clamps "
          f"at {low:.0f} to {high:.0f}. The guard needs {NEED:.0f}, so {low / NEED - 1.:.0%} are left in the worst case. With .05 mm less play again {stops(W.STOP - SLACK - .05, -W.SHEET, GIVE):.0f} N.")
    for f in (47., 100., 343., 1000.):
        c, p = held(f)
        print(f"  {f:5.0f} N push or pull: {c:3.0f} N on the cell, {f - c - p:3.0f} on the leaves, {p:4.0f} on the pins, {pins(p):3.0f} MPa in their holes")
    print(f"  The cell gets {most():.0f} N at most, {most() / W.CELL['rated']:.0%} of its rated {W.CELL['rated']:.0f}. At the stops the leaves have {at_stop(sheet=W.SHEET)[0]:.0f} MPa, the strip {at_stop(sheet=W.SHEET)[1]:.0f}, both yield at {W.LEAF_YIELD:.0f}.")
    (a, n), (b, m) = loose()
    print(f"  Threads of the adapter: pulled tight with {tight():.0f} N, {tight() / most():.0f} times what the cell gets. Loose they would have {a:.2f} to {b:.2f} mm of play, and {n:.0f} to {m:.0f} N on the hand without any reading.")
    print("\nWorst of three thicknesses of the sheet")
    print("load                       leaves MPa  strip MPa  M3 screw MPa  N across the cell  N on the cell  bearings N front, rear")
    for name in cases():
        r, b = worst(name), bearings(name)
        print(f"{name:26} {r['leaf']:9.0f}  {r['strip']:9.0f}  {r['rod']:12.0f}  {r['across']:17.0f}  {r['cell']:13.0f}  {b[0]:9.0f} {b[1]:5.0f}   without the cell {worst(name, False)['leaf']:.0f} MPa")
        print(" " * 27 + "clamps, share of what friction holds at the most loaded screw: " + ", ".join(f"{n.replace('_', ' ')} {v:.0%}" for n, v in r["clamps"].items()))
    beyond = 343. - drawn
    print(f"If a push of 343 N finds one hole of the four before the others: leaves {strength('never tips over, x 1.5', push=beyond)['leaf']:.0f} and {strength('all that the palm holds', push=beyond)['leaf']:.0f} MPa.")
    over = max(wrist.TOP, key=lambda r: r["bend"])                  # not covered, like the palm
    most_ = max(stress(ends[n], W.LEAVES["wide"], W.LEAVES["t"]) for way in (0., 90.) for lean in (0., 90., 180., 270.)
                for _, ends in [unit().solve(at_axis(stops(W.STOP + SLACK), over["side"], over["bend"], 0., way, lean))] for n in ("front", "rear"))
    print(f"NOT COVERED: a robot that tips over. With the largest bending of all runs, {over['bend']:.0f} N m, the leaves would have {most_:.0f} MPa, "
          f"the front bearing {(1e3 * over['bend'] + over['side'] * 9.1) / 21.7 + over['side']:.0f} N, and the palm holds half of it.")
    print(f"A leaf buckles at {buckles(-W.SHEET):.0f} N, the most along one is {max(worst(n)['leaf_N'] for n in cases()):.0f} N. A bearing carries {RACE_N:.0f} N standing still.")
    print(f"A pull of 343 N asks {wheel(343.):.1f} MPa of the plastic around the screws of the roll wheel, worst case {joint.WORST[0]:.0f}. Without the sensor a push of 343 N asks {lock(343.):.0f} MPa of the threads of the two M4.")
    print(f"A stub axle of the pitch bends its M6 joint with {stub('all that the palm holds'):.1f} N m, the same joint at the palm holds {joint.allowed()['m6']:.0f}. NOT calculated: the plates, the blocks, the housing, the teeth.")
    print(f"\nWrong by {leak()[0]:.2f} N for each N m of bending and {leak()[1]:.3f} N for each N across, if the leaves are {SKEW} degrees out of parallel. 20 N across change the scale by {gain(20.):.1%}.")
    print("Noise with a tight screw " + ", ".join(f"{n:.3f} N at {r} readings a second" for r, n in noise().items()) + f". {DRIFT / s:.3f} N for each degree C. A hand of .6 kg rings at {ring(.6):.0f} Hz, with {hangs():.2f} kg of wrist beside it.")
    data = built()
    print(f"By its solids the part that pitches weighs {data['pitching']['g']:.0f} g, {data['pitching']['mm'][0]:.0f} mm in front of the pitch axis. The simulated robot has {SIMULATED:.0f} g there.")


if __name__ == "__main__":
    main()
