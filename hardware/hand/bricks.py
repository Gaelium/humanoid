"""Arms, cross plates and spindle of the yoke in brick elements, from the solids of the drawing. A CONCEPT, all calculated, nothing measured.

  CAD_PYTHON -B -m hardware.hand.bricks --solids FOLDER     writes the five solids as STL
  python -m hardware.hand.bricks FOLDER                     loads them (a minute, the simulator's Python, it has scipy)

The rows of yoke.margins are formulas for one part and one force at a time. Here all forces of a case pull at once, in the worst directions, and holes and tabs are where they are drawn. yoke.BRICKS keeps what
comes out, tests/test_hand.py calculates it again with coarser bricks.
HELD where the two yaw bearings sit, and against pushes at the top of the spindle. LOADS: the seat of the axle with side force, bending, twist and push of cell.cases, taken to the holes of the bearings in the arms, and the teeth at
the two pinions, .6 of the torque on one side. The hand straight down with the side force at 0, 45 and 90 degrees, and pointing forward, where the push bends the yoke most; push and pull, both signs of bending and of what the clutch
lets through. The side force of a forward hand is counted twice, up and to the side.
LEFT OUT, all of it on the safe side: the cheeks that are screwed to the arms and the M5 between arms and plates. The whole side force bends one arm alone, except for the way of the hub
past the pinions: there both arms share it, because the M6 clamps the inner rings of both bearings to the hub. Glue is as stiff as metal here, which makes the edges where the spindle enters a plate too sharp: a mean over 10 mm3 is
taken there. PLATES AND ARMS TOUCH AT THE TABS ONLY, as if nothing pressed them together. Bricks make round holes into stairs, so a peak is good to 20 % or so.
"""
import argparse
from pathlib import Path
import struct

import numpy as np

from . import cell, params as P, wristparams as W, yoke

PARTS = "arm+1", "arm-1", "cross_low", "cross_high", "spindle"
NU = .33
CORNERS = np.array([[i, j, k] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
TOP = 158.2


def solids(folder):
    import cadquery as cq
    from . import wristcad
    folder.mkdir(parents=True, exist_ok=True)
    for name, _, solid in wristcad.placed():
        if name in PARTS:
            cq.exporters.export(cq.Workplane(obj=solid), str(folder / f"{name}.stl"), tolerance=.02, angularTolerance=.1)


def triangles(path):
    b = path.read_bytes()
    if b[:5] == b"solid":
        return np.array([line.split()[1:] for line in b.decode().splitlines() if line.strip().startswith("vertex")], float).reshape(-1, 3, 3)
    n = struct.unpack("<I", b[80:84])[0]
    return np.frombuffer(b[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n)["v"].astype(float)


def inside(t, cx, cy, cz):
    """Which middles of the bricks lie in a closed surface: a line upwards from below crosses it an odd number of times."""
    out = np.zeros((len(cx), len(cy), len(cz)), bool)
    turn = lambda a, b, x, y: (b[:, 0] - a[:, 0]) * (y - a[:, 1]) - (x - a[:, 0]) * (b[:, 1] - a[:, 1])
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    area = turn(a, b, c[:, 0], c[:, 1])
    for i, x in enumerate(cx + 1.3e-4):                             # beside the edges of the triangles
        m = (t[:, :, 0].min(1) < x) & (t[:, :, 0].max(1) > x) & (abs(area) > 1e-12)
        for j, y in enumerate(cy + .7e-4):
            u, v = turn(a[m], b[m], x, y) / area[m], turn(c[m], a[m], x, y) / area[m]            # shares of c and b
            k = (u >= 0) & (v >= 0) & (u + v <= 1)
            z = a[m][k, 2] + v[k] * (b[m][k, 2] - a[m][k, 2]) + u[k] * (c[m][k, 2] - a[m][k, 2])
            out[i, j] = np.sum(z[:, None] < cz[None], 0) % 2 == 1
    return out


def element(h):
    """(stiffness of a cube of edge h of aluminium, its stress in the eight Gauss points for its 24 movements). With the three bending modes of Wilson, so that a thin plate is not too stiff."""
    law = 69e3 / ((1. + NU) * (1. - 2. * NU)) * np.block([[np.eye(3) * (1. - 2. * NU) + NU, np.zeros((3, 3))], [np.zeros((3, 3)), np.eye(3) * (.5 - NU)]])
    strain = lambda g: np.concatenate([np.array([[a, 0, 0], [0, b, 0], [0, 0, c], [b, a, 0], [0, c, b], [c, 0, a]]) for a, b, c in g], 1)
    points = [.5 + (c - .5) / np.sqrt(3.) for c in CORNERS]
    shape = [np.array([[s[d] * np.prod(np.delete(.5 + s * (p - .5), d)) / h for d in range(3)] for s in 2 * CORNERS - 1]) for p in points]
    A, B = [strain(g) for g in shape], [strain(np.diag(-4. * (2. * p - 1.) / h)) for p in points]
    w = h**3 / 8.
    K, L, M = (sum(x.T @ law @ y for x, y in zip(*q)) * w for q in ((A, A), (A, B), (B, B)))
    own = np.linalg.solve(M, L.T)
    return K - L @ own, [law @ (x - y @ own) for x, y in zip(A, B)]


def frame(solid, h, held):
    """(nodes, corners of the bricks, function from forces on the nodes to movements and stresses). held(nodes) -> which of the three directions are."""
    import scipy.sparse as sp
    from scipy.sparse.linalg import splu
    at = np.argwhere(solid["part"] > 0)
    nx, ny, nz = solid["part"].shape
    number = lambda q: (q[:, 0] * (ny + 1) + q[:, 1]) * (nz + 1) + q[:, 2]
    used, corners = np.unique(np.stack([number(at + c) for c in CORNERS], 1), return_inverse=True)
    corners = corners.reshape(-1, 8)
    nodes = np.stack([used // ((ny + 1) * (nz + 1)), used // (nz + 1) % (ny + 1), used % (nz + 1)], 1) * h + solid["from"]
    K, stress = element(h)
    dof = (3 * corners[:, :, None] + np.arange(3)).reshape(-1, 24)
    n = 3 * len(nodes)
    A = sp.csc_matrix((np.tile(K.ravel(), len(corners)), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, (1, 24)).ravel())), shape=(n, n))
    free = ~held(nodes, corners, solid["part"][tuple(at.T)]).ravel()
    lu = splu(A[free][:, free], permc_spec="MMD_AT_PLUS_A", options=dict(SymmetricMode=True))

    def solve(forces):
        u = np.zeros((n, forces.shape[1]))
        u[free] = lu.solve(forces[free])
        return u

    def mises(u):
        s = np.stack([u[dof] @ g.T for g in stress], 1)
        a, b, c = np.moveaxis(s[..., :3], -1, 0)
        return np.sqrt(.5 * ((a - b)**2 + (b - c)**2 + (c - a)**2) + 3. * (s[..., 3:]**2).sum(-1))
    return nodes, corners, solve, mises


def bricks(folder, n=6):
    """The five parts as cubes, n of them through a sheet of .250 inch."""
    h = W.SHEET4 / n
    nx, ny = 2 * int(np.ceil(W.HEAD_WIDE / h)), int(round(2. * W.ARM[1] / h))
    start = np.array([-nx * h / 2., -W.ARM[1], W.CROSS[0][0] - h * np.ceil((W.CROSS[0][0] + 19.) / h)])
    nz = int(np.ceil((TOP - start[2]) / h))
    cx, cy, cz = (s + h * (np.arange(m) + .5) for s, m in zip(start, (nx, ny, nz)))
    part = np.zeros((nx, ny, nz), int)
    for k, name in enumerate(PARTS):
        part[inside(triangles(Path(folder) / f"{name}.stl"), cx, cy, cz) & (part == 0)] = k + 1
    r = np.hypot(cx[:, None], cy[None])
    for k, (a, b) in enumerate(W.CROSS):                            # the glue around the spindle
        part[(part == 0) & ((abs(r - 10.) < 1.))[:, :, None] & (cz > a) & (cz < b)] = 3 + k
    tab = abs(abs(cx) - W.SLOTS[0]) < W.SLOTS[1] / 2. + .05
    for j in (np.where(cy < W.ARM[0])[0].max(), np.where(cy > -W.ARM[0])[0].min()):          # nothing but the tabs joins plates and arms
        part[:, j][np.isin(part[:, j], (3, 4)) & ~tab[:, None]] = 0
    return dict(part=part, h=h, **{"from": start}), np.stack(np.meshgrid(cx, cy, cz, indexing="ij"), -1)


def loads(case):
    """{name: {(hole, side, kind): N or N mm}}. hole: "axle", the 609 in an arm, or "neck", the bearing of its pinion. kind: force x, y, z or moment my, mz."""
    c, mid = cell.cases()[case], sum(W.ARM) / 2.
    low, twist, yaw = 1e3 * c["bend"] + c["side"] * P.AXLE_SEAT, 1e3 * c["twist"], yoke.behind_clutch(case)
    wheel, pinion = (z / 2. for z in W.TEETH["pitch"])
    out = mid - .5 * (W.PINION[0] + W.GEAR_Y[1])                    # mm from the middle of an arm to the teeth

    def turning(torque):                                            # N mm about the pitch axis, held by the teeth
        w = {}
        for s, share in ((1, yoke.SHARE), (-1, 1. - yoke.SHARE)):
            f = share * torque / wheel
            apart = abs(f) * np.tan(np.radians(20.))
            w |= {("neck", s, "x"): f, ("neck", s, "z"): apart, ("neck", s, "my"): -pinion * f, ("neck", s, "mz"): s * out * f, ("axle", s, "x"): -f, ("axle", s, "z"): -apart}
        return w

    def both(w, **more):                                            # what the hub does to the two arms beside that; the whole side force on one of them
        w = dict(w)
        for s in (1, -1):
            for kind in "xz":
                sum_, turn = more[kind]
                w["axle", s, kind] = w.get(("axle", s, kind), 0.) + sum_ / 2. + s * turn / 2. / mid
        return w | {("axle", 1, "y"): more["y"]}
    found = {}
    for sign, word in ((1., "pushed"), (-1., "pulled")):
        for deg in (0, 45, 90):
            x, y = (c["side"] * f(np.radians(deg)) for f in (np.cos, np.sin))
            found[f"down, side force at {deg} degrees, {word}"] = both(turning(low * np.cos(np.radians(deg))), x=(x, twist), z=(sign * c["push"], low * np.sin(np.radians(deg))), y=y)
        for bend in (1., -1.):
            found[f"forward, {word}, bent {'back' if bend > 0 else 'forward'}"] = both(turning(bend * low), x=(-sign * c["push"], yaw), z=(0., twist), y=c["side"])
    return found


def held(nodes, corners, part):
    out, h = np.zeros((len(nodes), 3), bool), abs(np.diff(np.unique(nodes[:, 2].round(6)))).min()
    spindle = np.zeros(len(nodes), bool)
    spindle[np.unique(corners[part == 5])] = True
    for z in (W.YAW_Z[0] + W.YAW_BALL[0][2] / 2., W.YAW_Z[1] + W.YAW_BALL[1][2] / 2.):
        out[spindle & (abs(nodes[:, 2] - z) <= .5 * h + 1e-9), :2] = True
    out[spindle & (nodes[:, 2] > nodes[:, 2].max() - 1.5 * h), 2] = True
    return out


def run(folder, n=6, cases=("largest", "x 1.5", "palm")):
    """{case: (MPa in the arms at one point, in the cross plates at one point, in the spindle as a mean over 10 mm3, mm by which the hub comes closer to a pinion from the side, mm by which the tops of the arms come up, places)}"""
    solid, middles = bricks(folder, n)
    h, part = solid["h"], solid["part"]
    nodes, corners, solve, mises = frame(solid, h, held)
    of, at = part[part > 0], middles[part > 0]
    unit, spots = {}, {}
    for s, k in ((1, 1), (-1, 2)):
        mine = np.zeros(len(nodes), bool)
        mine[np.unique(corners[of == k])] = True
        for hole, z, r in (("axle", 0., (W.BALL[1] + W.GLUED) / 2.), ("neck", W.AXIS, (W.NECK_BALL[1] + W.GLUED) / 2.)):
            q = nodes - [0., s * sum(W.ARM) / 2., z]
            on = np.where(mine & (abs(np.hypot(q[:, 0], q[:, 2]) - r) < .75 * h))[0]
            q, spots[hole, s] = q[on], on
            for kind in ("x", "y", "z", "my", "mz"):
                f = np.zeros((len(nodes), 3))
                if kind in "xyz":
                    f[on, "xyz".index(kind)] = 1. / len(on)
                elif kind == "mz":
                    f[on, 0] = -q[:, 1] / (q[:, 1]**2).sum()
                else:
                    f[on, 0], f[on, 2] = np.array([q[:, 2], -q[:, 0]]) / (q[:, 0]**2 + q[:, 2]**2).sum()
                unit[hole, s, kind] = f.ravel()
    names = list(unit)
    U = solve(np.stack([unit[k] for k in names], 1))
    tops, answer = nodes[:, 2] > nodes[np.unique(corners[of == 1]), 2].max() - 1.5 * h, {}
    tops &= abs(nodes[:, 1]) > W.ARM[0] - 1.
    for case in cases:
        most, place = np.zeros(5), {}
        for name, w in loads(case).items():
            u = U @ np.array([w.get(k, 0.) for k in names])
            m, move = mises(u), u.reshape(-1, 3)
            got = []
            for k in ((1, 2), (3, 4), (5,)):
                mine = np.isin(of, k)
                i = m[mine].max(1).argmax()
                spot = at[mine][i]
                near = np.linalg.norm(at[mine] - spot, axis=1) < 1.34
                got.append((m[mine][near].mean() if k == (5,) else m[mine].max(), spot))
            both = (U @ np.array([(w | {("axle", 1, "y"): w["axle", 1, "y"] / 2., ("axle", -1, "y"): w["axle", 1, "y"] / 2.}).get(k, 0.) for k in names])).reshape(-1, 3)
            y = {k: both[on, 1].mean() for k, on in spots.items()}
            now = np.array([v for v, _ in got] + [max(s * (y["axle", s] - y["neck", s]) for s in (1, -1)), move[tops, 2].max()])
            for i, key in enumerate(("arms", "cross plates", "spindle")):
                if now[i] > most[i]:
                    place[key] = f"{name}, at " + ", ".join(f"{v:.0f}" for v in got[i][1])
            most = np.maximum(most, now)
        answer[case] = (*most, place)
    return answer


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("folder", type=Path)
    ap.add_argument("--solids", action="store_true")
    ap.add_argument("--through", type=int, default=6, help="bricks through a sheet of .250 inch")
    a = ap.parse_args()
    if a.solids:
        return solids(a.folder)
    for case, (arms, plates, spindle, aside, up, place) in run(a.folder, a.through).items():
        print(f"{case}: arms {arms:.0f} MPa, cross plates {plates:.0f}, spindle {spindle:.0f} as a mean over 10 mm3. The hub comes {aside:.2f} mm closer to a pinion, the arms come up by {up:.2f} mm")
        for part, where in place.items():
            print(f"  {part}: hand {where}")


if __name__ == "__main__":
    main()
