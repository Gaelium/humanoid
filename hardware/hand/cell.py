"""Force sensor in the wrist: what it feels, what passes it by, what the leaves around it hold. The unit is drawn in wristcad.py. A CONCEPT, all calculated, nothing measured.

  python -m hardware.hand.cell

ORDER. A load that a robot asks for that never tips over must not go through the cell, and a crash must not break it.
HOW. The carriage hangs on the hub by two leaves of spring steel, 39 mm apart. They are soft along x only. The cell sits beside them behind a thin strip and an M3 screw of its
own, which are soft too: strip and cell take share() of a push, the leaves the rest. After P.STOP mm the two pins touch, at stops(), and every further newton goes through them.
So the cell never gets more than most(), however hard the blow is. Bending, side force and twist go through the leaves, but for a few newtons that the M3 screw passes on.
ZERO AND SCALE. The adapter in the cell is turned until the cell reads nothing. The scale is found with a weight hung on the hand: then share() need not be known.
MODEL. A frame of beams in space with shear and with the stiffening that a pull along a leaf gives it. Hub, carriage and cell are rigid in it. test_hand.py checks it
against the textbook formula of a guided leaf. Real clamps give a little, so the unit will be softer than this.
LOADS. wrist.TOP at the seat of the axle, times joint.SAFETY, in the worst directions. TWIST and PULL are the largest of the 106 metered runs in which the robot never tips over, whatever the
request: they came at other moments than the largest bending. A push was not metered. With the reading of the simulated sensor in the same lists, up to 343 N were pushed in
crashes (a study's number, not read a second time). It doesn't matter here: beyond stops() the pins carry it.
WHAT THE SIMULATION DOESN'T KNOW. rig/g7.py has an ideal axial force with noise .21 N. Here come in: leak(), because the leaves are never quite parallel, gain(), because a side force
stiffens them, a ringing at ring() Hz, which nobody has simulated, and the drift of the cell with its temperature.
"""
from functools import lru_cache
import json
from math import cos, hypot, pi, radians, sin, sqrt
from pathlib import Path

import numpy as np

from . import joint, params as P, wrist

G = 9.81
PULL, TWIST = 28.9, 2.81    # N and N m, see LOADS. The pull stands here for the record: strength() takes more
NEED = -21., 47.            # N along the axle that the controllers ask about: the pull of a held object, and the stop of control/guard.py. Read in control/, 26 December 2026
SKEW = .3                   # degrees by which the two leaves are out of parallel. A guess: .1 mm over the 24 mm between their clamps
SLACK = .15                 # mm by which the play of the pins may miss P.STOP. A guess for laser-cut holes, about .13 on the diameter, and the setting by hand
SHEAR = P.E_STEEL / 2.6
BRIDGE = dict(volt=3.3, gain=1e-3, noise=(.15e-6, .30e-6), rate=(80, 320))        # supply, rated output per volt (Phidgets 3134), noise in V at these readings per second:
                            # the first by the data sheet of the NAU7802 at a gain of 128 as the study read it, the second if the noise grows as it does from 10 to 80 readings
DRIFT = 2e-3 * G            # N per degree C at the cell, its page: 2 g
SCREW4 = .7 * 580. * 8.78   # N of tension in an M4 8.8 at 70 % of the proof load
RUB = .15                   # friction of metal on metal, assumed
SIMULATED = 92.             # g of the simulated robot in the same place: spindle 46, trunnion 14, two wheels of 16. robot/package.py
RACE_N = 1423.              # N that a 6901 carries standing still: 320 lbf, bearingsdirect.com/6901-2rs-ball-bearing-12x24x6mm-sealed, read 26 December 2026


def bar(a, b, wide, thick, push=0., flat=(1., 0., 0.)):
    """Stiffness of a straight beam between two points in space, 12 x 12, N and mm. ``flat`` is the way in which it is thin; ``push`` the force along it, + if it is pulled.
    wide = 0: a round rod of this thickness."""
    e, g, L = P.E_STEEL, SHEAR, float(np.linalg.norm(np.subtract(b, a)))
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

    def __init__(self, sensor=True, skew=0., cuts=8, **change):
        n = dict(P.LEAVES, stop=P.STOP, **change)
        self.parts, self.xyz, self.sensor = [], [np.zeros(3)], sensor
        (low, high), tip = n["z"], radians(skew) / 2.
        for name, x, s in zip(("rear", "front"), n["x"], (1., -1.)):
            top = np.array([x, 0., high])
            foot = top + (high - low) * np.array([s * sin(tip), 0., -cos(tip)])
            self.row(name, top, foot, n["wide"], n["t"], cuts, "hub", "carriage")
        if sensor:
            s, (z0, z1) = P.STRIP, P.STRIP["z"]
            head = np.array([s["x"], 0., z0])
            end = self.row("strip", np.array([s["x"], 0., z1]), head, s["wide"], s["t"], cuts, "carriage", None)
            self.row("rod", head, head - [s["t"] / 2. + 2.4 + P.CELL_SCREW[1], 0., 0.], 0., 2.39, cuts, end, "cell")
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
def unit(sensor=True, skew=0.):
    return Unit(sensor, skew)


@lru_cache(maxsize=None)
def along(sensor=True):
    """(N/mm of the whole unit along x, share of a push that the cell feels)"""
    u, ends = unit(sensor).solve(np.r_[1., np.zeros(5)])
    return 1. / u[0], float(unit(sensor).cell(ends)[0])


def share():
    return along()[1]


def stops(play=None):
    """N along the axle at which the pins touch."""
    return along()[0] * (P.STOP if play is None else play)


def most(play=None):
    """N that the cell can get along the axle, whatever the blow: at the stops, with the most play."""
    return share() * stops(P.STOP + SLACK if play is None else play)


def held(fx, play=None):
    """(N on the cell, N on the pins) for a push or a pull of fx N."""
    free = min(abs(fx), stops(play))
    return share() * free, abs(fx) - free


def cases():
    """{name: loads at the seat of the axle}. The first two times joint.SAFETY. fx: a push was not metered, so but for the delivered runs the carriage lies on the pins."""
    top = max((r for r in wrist.TOP if r["tips"] is None), key=lambda r: r["bend"])
    s, pushed = joint.SAFETY, stops(P.STOP + SLACK)
    return {"never tips over, x 1.5": dict(side=s * top["side"], bend=s * top["bend"], twist=s * TWIST, fx=pushed),
            "delivered, x 1.5": dict(side=s * 15.2, bend=s * joint.seat_load("delivered"), twist=s * 1.51, fx=s * 10.5),
            "all that the palm holds": dict(side=131.5, bend=min(joint.allowed().values()), twist=s * TWIST, fx=pushed)}


@lru_cache(maxsize=None)
def strength(name, sensor=True, step=30):
    """The worst of all directions of side force and bending. MPa in the leaves and in the strip, N across the cell, N along the most loaded leaf."""
    c, out = cases()[name], dict(leaf=0., strip=0., across=0., leaf_N=0., cell=0.)
    unit_ = unit(sensor)
    singles = [unit_.solve(v)[1] for v in np.eye(6)]                # without the sensor the lock screws take the push
    for way in range(0, 360, step):
        for lean in range(0, 360, step):
            for sign in (1., -1.):
                f = at_axis(sign * c["fx"] if sensor else 0., c["side"], c["bend"], sign * c["twist"], way, lean)
                ends = {n: [(sum(w * s[n][i][0] for w, s in zip(f, singles)), sum(w * s[n][i][1] for w, s in zip(f, singles))) for i in range(len(singles[0][n]))] for n in singles[0]}
                for n in ("front", "rear"):
                    out["leaf"] = max(out["leaf"], stress(ends[n], P.LEAVES["wide"], P.LEAVES["t"]))
                    out["leaf_N"] = max(out["leaf_N"], abs(ends[n][0][1][0]))
                if sensor:
                    c_ = unit_.cell(ends)
                    out["strip"] = max(out["strip"], stress(ends["strip"], P.STRIP["wide"], P.STRIP["t"]))
                    out["across"], out["cell"] = max(out["across"], hypot(c_[1], c_[2])), max(out["cell"], abs(c_[0]))
    return out


def at_stop(play=None):
    """MPa in leaves and strip when the carriage lies on the pins, and nothing else pulls."""
    _, ends = unit().solve(np.r_[stops(P.STOP + SLACK if play is None else play), np.zeros(5)])
    return max(stress(ends[n], P.LEAVES["wide"], P.LEAVES["t"]) for n in ("front", "rear")), stress(ends["strip"], P.STRIP["wide"], P.STRIP["t"])


def buckles():
    """N at which a leaf, clamped at both ends, gives way sideways."""
    L, w, t = P.LEAVES["z"][1] - P.LEAVES["z"][0], P.LEAVES["wide"], P.LEAVES["t"]
    return 4. * pi**2 * P.E_STEEL * w * t**3 / 12. / L**2


def clamps():
    """N along a leaf that the two M4 of a clamp hold by friction alone, on both faces of the leaf."""
    return 2. * 2. * RUB * SCREW4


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
    """{readings per second: N of noise in the force on the hand}"""
    per_N = BRIDGE["volt"] * BRIDGE["gain"] / P.CELL["rated"]
    return {r: n / per_N / share() for r, n in zip(BRIDGE["rate"], BRIDGE["noise"])}


def ring(mass):
    """Hz at which a hand of this many kg swings on the leaves, the arm behind taken as rigid."""
    return sqrt(1e3 * along()[0] / mass) / 2. / pi


def bearings(name):
    """N on the front and the rear bearing 6901."""
    c, wide = cases()[name], P.RACE[0][2]
    rear, front = (x + wide / 2. for x in P.RACE[1])
    m = 1e3 * c["bend"] + c["side"] * (P.AXLE_SEAT - front)
    return m / (front - rear) + c["side"], m / (front - rear)


def stub(name, arm=29.):
    """N m at the root of the more loaded stub axle, on the hub plate, if the arms carry it at |y| = ``arm``. Nobody has drawn these arms."""
    c = cases()[name]
    return 1e-3 * ((1e3 * c["bend"] + c["side"] * P.AXLE_SEAT) / (2. * arm) + .5 * hypot(c["side"], c["fx"])) * (arm - P.WRIST_Y[3])


def pins(push):
    """MPa between one pin and the holes of the two carriage plates if one pin alone takes all of it."""
    return push / (2. * P.STOP_PIN * (P.WRIST_Y[1] - P.WRIST_Y[0]))


def main():
    k, s = along()
    print("CONCEPT of the wrist with a force sensor. Calculated, nothing built or measured.\n")
    print(f"Along the axle {k:.0f} N/mm, without the cell {along(False)[0]:.0f}. The cell feels {s:.0%} of a push. The pins touch at {stops():.0f} N ({stops(P.STOP - SLACK):.0f} to {stops(P.STOP + SLACK):.0f}); "
          f"needed are {NEED[0]:.0f} to {NEED[1]:.0f}.")
    for f in (47., 100., 343., 1000.):
        c, p = held(f)
        print(f"  {f:5.0f} N push or pull: {c:3.0f} N on the cell, {f - c - p:3.0f} on the leaves, {p:4.0f} on the pins, {pins(p):3.0f} MPa in their holes")
    print(f"  The cell gets {most():.0f} N at most, {most() / P.CELL['rated']:.0%} of its rated {P.CELL['rated']:.0f}. At the stops the leaves have {at_stop()[0]:.0f} MPa, the strip {at_stop()[1]:.0f}, both yield at {P.LEAF_YIELD:.0f}.")
    print("\nload                       leaves MPa  strip MPa  N along a leaf  N across the cell  N on the cell  bearings N front, rear")
    for name in cases():
        r, b = strength(name), bearings(name)
        print(f"{name:26} {r['leaf']:9.0f}  {r['strip']:9.0f}  {r['leaf_N']:14.0f}  {r['across']:17.0f}  {r['cell']:13.0f}  {b[0]:9.0f} {b[1]:5.0f}   without the cell {strength(name, False)['leaf']:.0f} MPa")
    over = max(wrist.TOP, key=lambda r: r["bend"])                  # not covered, like the palm
    most_ = max(stress(ends[n], P.LEAVES["wide"], P.LEAVES["t"]) for way in (0., 90.) for lean in (0., 90., 180., 270.)
                for _, ends in [unit().solve(at_axis(stops(P.STOP + SLACK), over["side"], over["bend"], 0., way, lean))] for n in ("front", "rear"))
    print(f"NOT COVERED: a robot that tips over. With the largest bending of all runs, {over['bend']:.0f} N m, the leaves would have {most_:.0f} MPa, "
          f"the front bearing {(1e3 * over['bend'] + over['side'] * 9.1) / 21.7 + over['side']:.0f} N, and the palm holds half of it.")
    print(f"A leaf buckles at {buckles():.0f} N, its clamp slips at {clamps():.0f} N, a bearing carries {RACE_N:.0f} N standing still.")
    print(f"A stub axle of the pitch bends its M6 joint with {stub('all that the palm holds'):.1f} N m, the same joint at the palm holds {joint.allowed()['m6']:.0f}. NOT calculated: the plates, the blocks, the housing, the teeth.")
    print(f"\nWrong by {leak()[0]:.2f} N for each N m of bending and {leak()[1]:.3f} N for each N across, if the leaves are {SKEW} degrees out of parallel. 20 N across change the scale by {gain(20.):.1%}.")
    print("Noise " + ", ".join(f"{n:.3f} N at {r} readings a second" for r, n in noise().items()) + f". {DRIFT / s:.3f} N for each degree C. A hand of .7 kg rings at {ring(.7):.0f} Hz.")
    data = json.loads(Path(__file__).with_name("manifest.json").read_text())["wrist"]
    print(f"By its solids the part that pitches weighs {data['pitching']['g']:.0f} g, {data['pitching']['mm'][0]:.0f} mm in front of the pitch axis. The simulated robot has {SIMULATED:.0f} g there.")


if __name__ == "__main__":
    main()
