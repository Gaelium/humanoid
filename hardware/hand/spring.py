"""The toe spring by calculation: blades, side rails and crossbar as one frame with large rotations. Nothing here was measured.

  python -m hardware.hand.spring            force at 1, 2 and 3 mm for the filaments that the page allows, and the grams on the scales
  python -m hardware.hand.spring --solid    the same shapes in solid elements, about 10 s each

A blade that bends by 3 mm gets shorter by .25 mm along the finger's width and pulls the two side rails together. Rails that resist make the spring
stiffer the further it goes: the shape of 23 December 2026 gave 6.6 N at 3 mm where k = n E b t^3 / L^3 says 4.2. So the part has two things that
formula knows nothing of, and is calculated here instead:
  - the blades lean by LEAN towards the tip. On the first half of the way they push the rails apart, on the second they pull, and little is left;
  - each rail is thin (NECK) where it leaves the crossbar, and gives way to that little. Behind the neck it is as wide as the pocket allows.
The blades are two lines of the slicer wide, no more and no less, see params.BLADE_T. What follows the plastic is their height, in whole layers.

frame() is a planar beam model: every force goes with the stiffness of the plastic, so one number for E is enough. solid() is a separate check with
20-node bricks. Both leave out friction in the pocket, creep, and everything a slicer does. The spine between the blades is held.
"""
import argparse
from functools import lru_cache
from math import atan2, cos, pi

import numpy as np

from . import params as P

FRONT = P.CAP - 2.25        # centre line of the crossbar, x
SLOT = 2.6                  # what is left of the crossbar's 4.5 mm at the nut slots, |z| 12.75 to 19.25


def shape():
    """The numbers of params.py that shape the spring, for the cache below."""
    out = P.TOE_WIDTH / 2. - P.SIDE - P.SLIDE
    return P.BLADE_T, P.BLADE_L, P.LEAN, P.NECK, P.SPINE, P.BLADE_X, out, P.BLADE_B, P.CAVITY + 6. + P.GIVE, P.CROSSBAR


@lru_cache(maxsize=4096)
def frame(tall, press, give, steps, shape):
    """(mm of the rails' ends, N per MPa of E, mm that these ends move outwards, largest strain) in steps. ``press``: "flat" pushes the whole crossbar as the
    screwed-on toe does, "middle" and "ends" push it in one place. Half of the spring, mirrored: corotational beams, Newton's method."""
    t, long, lean, (neck, thin), spine, roots, out, deep, tail, bar = shape
    t *= cos(atan2(lean, long))
    inner = spine + long
    wide, mid = out - inner, .5 * (inner + out)
    nodes, elements = {}, []

    def line(a, b, n, width, height):
        n = n if a != b else 0
        p = [nodes.setdefault((round(a[0] + (b[0] - a[0]) * i / max(n, 1), 6), round(a[1] + (b[1] - a[1]) * i / max(n, 1), 6)), len(nodes)) for i in range(n + 1)]
        elements.extend((i, j, width, height) for i, j in zip(p, p[1:]))
        return p

    clamped, ends = [], []
    for x in roots:
        x += .5 * P.BLADE_T
        clamped.append(line((x, spine), (x + lean, inner), 8, t, tall)[0])
        line((x + lean, inner), (x + lean, mid), 1, 30., deep)
        ends.append(x + lean)
    for a, b in zip((tail, *ends), (*ends, neck)):
        line((a, mid), (b, mid), 2, wide, deep)
    line((neck, mid), (neck, inner + .5 * thin), 1, 30., deep)
    line((neck, inner + .5 * thin), (bar, inner + .5 * thin), 3, thin, deep)
    line((bar, inner + .5 * thin), (bar, mid), 1, 30., deep)
    line((bar, mid), (FRONT, mid), 1, wide, deep)
    front = list(dict.fromkeys(n for a, b, w in ((0., 12.75, 4.5), (12.75, 19.25, SLOT), (19.25, mid, 4.5)) for n in line((FRONT, a), (FRONT, b), 3, w, deep)))
    X, N = np.array(list(nodes)), len(nodes)
    I, J, W, H = (np.array(v) for v in zip(*elements))
    d0 = X[J] - X[I]
    L0, a0, A, S = np.hypot(*d0.T), np.arctan2(d0[:, 1], d0[:, 0]), W * H, H * W**3 / 12.
    dof = np.stack([3 * I, 3 * I + 1, 3 * I + 2, 3 * J, 3 * J + 1, 3 * J + 2], 1)

    def state(u):
        U = u[dof]
        d = d0 + U[:, 3:5] - U[:, :2]
        l = np.hypot(*d.T)
        r = (np.arctan2(d[:, 1], d[:, 0]) - a0 + pi) % (2. * pi) - pi
        (c, s), o, one = d.T / l, 0. * l, 0. * l + 1.
        t1, t2 = U[:, 2] - r, U[:, 5] - r
        q = np.stack([A * (l - L0) / L0, S / L0 * (4. * t1 + 2. * t2), S / L0 * (2. * t1 + 4. * t2)], 1)
        B = np.stack([np.stack([-c, -s, o, c, s, o], 1), np.stack([-s / l, c / l, one, s / l, -c / l, o], 1),
                      np.stack([-s / l, c / l, o, s / l, -c / l, one], 1)], 1)
        D = np.zeros((len(l), 3, 3))
        D[:, 0, 0], D[:, 1, 1], D[:, 2, 2], D[:, 1, 2], D[:, 2, 1] = A / L0, 4. * S / L0, 4. * S / L0, 2. * S / L0, 2. * S / L0
        z, x = np.stack([s, -c, o, -s, c, o], 1), np.stack([-c, -s, o, c, s, o], 1)
        turn = np.einsum("ea,eb->eab", x, z)
        k = np.einsum("eia,eij,ejb->eab", B, D, B) + (q[:, 0] / l)[:, None, None] * np.einsum("ea,eb->eab", z, z)
        k += ((q[:, 1] + q[:, 2]) / l**2)[:, None, None] * (turn + turn.transpose(0, 2, 1))
        K = np.zeros((3 * N, 3 * N))
        np.add.at(K, (np.repeat(dof, 6, 1).ravel(), np.tile(dof, (1, 6)).ravel()), k.ravel())
        return np.bincount(dof.ravel(), np.einsum("eia,ei->ea", B, q).ravel(), 3 * N), K, q

    pushed = [3 * n for n in dict(flat=front, middle=front[:1], ends=front[-1:])[press]]
    held = [3 * n + k for n in clamped for k in range(3)] + [3 * front[0] + 1, 3 * front[0] + 2]
    free = np.setdiff1d(np.arange(3 * N), pushed + held)
    end, blade, u, out = nodes[round(tail, 6), round(mid, 6)], W == t, np.zeros(3 * N), []
    s = np.where(X[:, 0] < bar, np.clip((X[:, 1] - spine) / long, 0., 1.), 1.)
    for push in np.linspace(0., give, steps + 1)[1:]:
        u[::3] -= (3. * s**2 - 2. * s**3) * give / steps            # first guess: rails and crossbar move along, blades bend like an S
        u[pushed] = -push
        for _ in range(50):
            f, K, _ = state(u)
            du = np.linalg.solve(K[np.ix_(free, free)], -f[free])
            u[free] += du
            if np.abs(du).max() < 1e-7:
                break
        else:
            raise ValueError(f"No balance of forces in the toe spring at {push:.2f} mm")
        f, _, q = state(u)
        strain = (np.abs(q[:, 1:]).max(1) * W / (2. * S) + np.abs(q[:, 0]) / A)[blade].max()
        out.append((-u[3 * end], -2. * f[pushed].sum(), u[3 * end + 1], strain))
    return np.array(out).T


def way(tall, press="flat"):
    """frame() of the spring of params.py, a little past the stop, so that the rails reach it wherever the crossbar is pressed."""
    return frame(round(tall, 6), press, 1.2 * P.GIVE, 12, shape())


def force(give, e=None, tall=None, press="flat"):
    """N of one finger with the toe pushed in by ``give``, if the plastic has the stiffness ``e``. Blades as printed for the present E_PETG."""
    mm, per_mpa, _, _ = way(tall or height(), press)
    return float((e or P.E_PETG) * np.interp(give, np.r_[0., mm], np.r_[0., per_mpa]))


def height(e=None):
    """Height of the blades along y, in whole layers, that comes nearest to K_TIP * GIVE at the stop with plastic of the stiffness ``e``."""
    low, high = 1., 2. * P.BLADE_B
    while high - low > .01:
        mid = .5 * (low + high)
        low, high = (mid, high) if force(P.GIVE, e, mid) < P.K_TIP * P.GIVE else (low, mid)
    return round(P.LAYER * round(low / P.LAYER), 6)


def strain(tall=None):
    """Largest strain in a blade at full give."""
    mm, _, _, worst = way(tall or height())
    return float(np.interp(P.GIVE, mm, worst))


def bulge(tall=None):
    """How far the ends of the rails move apart (first) and together (second) on the way to the stop, mm per side."""
    mm, _, side, _ = way(tall or height())
    side = np.interp(np.linspace(0., P.GIVE, 31), np.r_[0., mm], np.r_[0., side])
    return float(side.max()), float(-side.min())


def neck_stress(grip):
    """MPa in the neck of a rail while the fingers squeeze with ``grip`` N at x 176: the ends of the rails then bear on the pocket at 147, see
    params.lock_share, and each rail carries its half as a beam from the crossbar."""
    return .5 * grip * (176. - 163.) / 16. * (P.CROSSBAR - 147.) * 6. / (P.NECK[1] * P.BLADE_B**2)


def grams(e=None, press="flat", tall=None):
    """Kitchen scales under the spring of the present E_PETG when its rails just touch the base, if the plastic has the stiffness ``e``."""
    return 1000. / 9.81 * force(P.GIVE, e, tall, press)


def thicker(by):
    """Force at the stop over the present one if every blade came out thicker by ``by`` mm."""
    same, tall = shape(), round(height(), 6)
    mm, n, _, _ = frame(tall, "flat", 1.2 * P.GIVE, 12, (same[0] + by, *same[1:]))
    return float(P.E_PETG * np.interp(P.GIVE, mm, n)) / force(P.GIVE)


# --- separate check in solid elements -------------------------------------------------------------------------------------
CORNERS = np.array([(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1), (0, -1, -1), (1, 0, -1),
                    (0, 1, -1), (-1, 0, -1), (0, -1, 1), (1, 0, 1), (0, 1, 1), (-1, 0, 1), (-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)], float)


def slopes(p):
    """Derivatives of the 20 shape functions of a brick at a point, 20 x 3."""
    out = np.zeros((20, 3))
    for a, c in enumerate(CORNERS):
        q = 1. + p * c
        for k in range(3):
            i, j = (n for n in range(3) if n != k)
            if a < 8:
                out[a, k] = .125 * c[k] * q[i] * q[j] * (p @ c - 2. + q[k])
            elif c[k] == 0.:
                out[a, k] = -.5 * p[k] * q[i] * q[j]
            else:
                m, n = (i, j) if c[i] == 0. else (j, i)
                out[a, k] = .25 * c[k] * (1. - p[m]**2) * q[n]
    return out


def cut(marks, size):
    """Lines at every mark and between them, no further apart than ``size``."""
    out = [marks[0]]
    for a, b in zip(marks, marks[1:]):
        n = max(1, int(np.ceil((b - a) / size - 1e-6)))
        out += [a + (b - a) * i / n for i in range(1, n + 1)]
    return out


def bricks(tall, fine):
    """(nodes, elements) of the half with z >= 0. y starts at the print bed."""
    t, long, lean, (neck, thin), spine, roots, out, deep, tail, bar = shape()
    nodes, elements, inner = {}, [], spine + long
    ys = cut((0., .2, tall, deep) if tall < deep - .05 else (0., .2, deep), 2.6 / fine)

    def block(first, last, zs, gone=lambda x, y, z: False):
        """x lines ``first`` at the first z and ``last`` at the last, straight in between."""
        at = lambda lines, i: np.interp(.5 * i, range(len(lines)), lines)
        x = lambda i, k: at(first, i) + (at(last, i) - at(first, i)) * (at(zs, k) - zs[0]) / (zs[-1] - zs[0])
        for i in range(1, 2 * len(first) - 2, 2):
            for j in range(1, 2 * len(ys) - 2, 2):
                for k in range(1, 2 * len(zs) - 2, 2):
                    if not gone(x(i, k), at(ys, j), at(zs, k)):
                        elements.append([nodes.setdefault(tuple(round(float(v), 5) for v in (x(i + int(a), k + int(c)), at(ys, j + int(b)), at(zs, k + int(c)))), len(nodes))
                                         for a, b, c in CORNERS])

    sheet = lambda x: [x + t * i / fine for i in range(fine + 1)]
    r1, r2 = (sheet(x) for x in roots)
    e1, e2 = (sheet(x + lean) for x in roots)
    x = cut((142., r1[0]), 3.)[:-1] + r1[:-1] + cut((r1[-1], r2[0]), 3.)[:-1] + r2[:-1] + cut((r2[-1], 159.), 3.)
    block(x, x, cut((0., spine), 2.))
    for a, b in ((r1, e1), (r2, e2)):
        block(a, b, cut((spine, inner), 2. / fine), lambda x, y, z: y > tall)
    rail = [inner, inner + thin, out]
    x = [tail] + e1[:-1] + cut((e1[-1], e2[0]), 2.)[:-1] + e2[:-1] + cut((e2[-1], neck), 2.5)
    block(x, x, rail)
    x = cut((neck, bar), 1.7)
    block(x, x, rail[:2])
    x = [bar, 163.6, 166.1, P.CAP]                                  # nut slots: .2 mm are left on the print bed
    block(x, x, cut((0., 12.75, 19.25, inner), 2.8) + rail[1:], lambda x, y, z: 163.6 < x < 166.1 and 12.75 < z < 19.25 and y > .2)
    x = [P.CAVITY + P.SLIDE, 139., 142.]
    block(x, x, cut((0., spine), 2.) + cut((spine, out), 4.)[1:])
    return np.array(list(nodes)), np.array(elements)


def solid(e=None, tall=None, steps=3, fine=1, press="flat", nu=.38):
    """(mm at the front, N of one finger, mm at the rails' ends, mm that these move outwards) in steps, base held at its back. Total Lagrange."""
    import scipy.sparse as sp
    from scipy.sparse.linalg import spsolve
    e, tall = e or P.E_PETG, tall or height()
    X, con = bricks(tall, fine)
    n, m, g = len(X), len(con), 3.**-.5
    D = np.diag([2.] * 3 + [1.] * 3) * e / (2. + 2. * nu)
    D[:3, :3] += e * nu / (1. + nu) / (1. - 2. * nu)
    points = []
    for p in np.array(np.meshgrid(*[(-g, g)] * 3)).reshape(3, 8).T:
        d = slopes(p)
        jac = np.einsum("ak,eab->ekb", d, X[con])
        points.append((np.einsum("ekj,aj->eka", np.linalg.inv(jac), d), np.linalg.det(jac)))
    dof = (3 * con[:, :, None] + np.arange(3)).reshape(m, 60)
    rows, cols = np.repeat(dof, 60, 1).ravel(), np.tile(dof, (1, 60)).ravel()
    on = lambda k, v: np.flatnonzero(np.abs(X[:, k] - v) < 1e-6)
    back, front, end = on(0, P.CAVITY + P.SLIDE), on(0, P.CAP), on(0, P.CAVITY + 6. + P.GIVE)
    pushed = 3 * (front[X[front, 2] < 5.] if press == "middle" else front)
    held = np.r_[3 * back, 3 * back + 1, 3 * on(2, 0.) + 2]
    free = np.setdiff1d(np.arange(3 * n), np.r_[pushed, held])
    s = np.clip((X[:, 2] - P.SPINE) / P.BLADE_L, 0., 1.)            # first guess: straight parts, blades bent like an S
    s = np.where(X[:, 0] < 142.1, 0., np.where(X[:, 0] > 159.5, 1., 3. * s**2 - 2. * s**3))
    u, before, out = np.zeros(3 * n), np.zeros(3 * n), []
    for i, push in enumerate(np.linspace(0., P.GIVE, steps + 1)[1:]):
        u, before = 2. * u - before, u.copy()
        if i == 0:
            u[0::3] = -s * push
        u[held], u[pushed] = 0., -push
        for _ in range(30):
            U, f, k = u[dof].reshape(m, 20, 3), np.zeros((m, 60)), np.zeros((m, 60, 60))
            for d, w in points:
                F = np.einsum("eka,eab->ebk", d, U) + np.eye(3)
                G = .5 * (np.einsum("eba,ebc->eac", F, F) - np.eye(3))
                S = np.stack([G[:, 0, 0], G[:, 1, 1], G[:, 2, 2], 2. * G[:, 0, 1], 2. * G[:, 1, 2], 2. * G[:, 0, 2]], 1) @ D
                B = np.zeros((m, 6, 60))
                for b in range(3):
                    for r, (p, q) in enumerate(((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2))):
                        B[:, r, b::3] = F[:, b, p, None] * d[:, q] + (0. if p == q else F[:, b, q, None] * d[:, p])
                f += np.einsum("eia,ei,e->ea", B, S, w)
                k += np.matmul((B * w[:, None, None]).transpose(0, 2, 1), np.einsum("ij,ejb->eib", D, B))
                T = S[:, [[0, 3, 5], [3, 1, 4], [5, 4, 2]]]
                T = np.einsum("eka,ekl,elb,e->eab", d, T, d, w)
                for b in range(3):
                    k[:, b::3, b::3] += T
            f = np.bincount(dof.ravel(), f.ravel(), 3 * n)
            K = sp.csc_matrix((k.ravel(), (rows, cols)), (3 * n, 3 * n))
            du = spsolve(K[free][:, free], -f[free])
            u[free] += du
            if np.abs(du).max() < 1e-6:
                break
        else:
            raise ValueError(f"No balance of forces in the solid spring at {push:.2f} mm")
        out.append((push, -2. * f[pushed].sum(), -u[3 * end].mean(), u[3 * end + 2].mean()))
    return np.array(out).T


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.spring", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--solid", action="store_true")
    a = ap.parse_args()
    want = [P.K_TIP * g for g in (1., 2., 3.)]
    print(f"Wanted, N at 1, 2, 3 mm: {want[0]:.2f} {want[1]:.2f} {want[2]:.2f}. Blades {P.BLADE_T:g} mm thick, {P.BLADE_L:g} long, leaning {P.LEAN:g}, rails {P.NECK[1]:g} mm thin at the neck.")
    for e in (P.E_RANGE[0], 1350., P.E_PETG, 1800., P.E_RANGE[1]):
        tall = height(e)
        got = [force(g, e, tall) for g in (1., 2., 3.)]
        apart, together = bulge(tall)
        print(f"E {e:.0f} MPa typed: blades {tall:.1f} mm high, {got[0]:.2f} {got[1]:.2f} {got[2]:.2f} N ({', '.join(f'{g / w - 1.:+.0%}' for g, w in zip(got, want))}); strain {strain(tall):.1%}; "
              f"rails .{100. * apart:02.0f} mm apart, .{100. * together:02.0f} together; scales {grams(e, tall=tall):.0f} g pressed flat, {grams(e, 'middle', tall):.0f} in the middle, {grams(e, 'ends', tall):.0f} at the ends")
        if a.solid:
            for fine in (1, 2):
                r = solid(e, tall, fine=fine)
                print(f"   solid elements, {'coarse' if fine == 1 else 'fine'}: {' '.join(f'{v:.2f}' for v in r[1])} N, ends of the rails {r[3].round(3)} mm")
    print(f"The spring for {P.E_PETG:.0f} MPa in other plastic, scales: " + ", ".join(f"{e:.0f} MPa {grams(e):.0f} g" for e in (P.E_RANGE[0], 1350., 1500., 1650., 1800., P.E_RANGE[1])))


if __name__ == "__main__":
    main()
