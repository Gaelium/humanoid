"""Flat triangle meshes for the cloth qualification tests, and hinge-bending weights.

Mesh families (all return `Mesh` with float64 material coordinates `uv` and CCW `tris`):

  grid(lx, ly, h, pattern)   axis-aligned right triangles; pattern "alternate" (diagonal flips
                             with cell parity, the symmetric choice) or "forward" (one diagonal
                             direction, what Newton's add_cloth_grid produces).
  diamond(lx, ly, h)         the same square lattice rotated 45 deg with straight borders
                             (border cells are half squares); alternate diagonals.
  hexgrid(lx, ly, h, angle)  equilateral lattice of edge h rotated by `angle`, clipped to the
                             rectangle, border resampled at pitch h, Delaunay triangulated.

Hinge bending weights.  A hinge with energy 1/2 k_e theta^2 reproduces 1/2 B kappa^2 per unit
area for a cylinder whose axis is parallel to the edge when k_e = B L_e / h_e with
h_e = (A1 + A2) / L_e.  Newton's VBD uses k_e = edge_ke * L_e, hence edge_ke = B / h_e.

Direction dependence (checked numerically in `fable/tests/test_cloth.py`, interior hinges of a
sheet rolled isometrically onto a cylinder, energy relative to 1/2 B kappa^2 A):

    axis angle to lattice     0      15     30     45     60     90 deg
    grid, alternate         1.00   1.12   1.39   1.52   1.39   1.00
    grid, forward           1.00    ..     ..    2.93 (45) / 1.00 (135)
    equilateral (hex)       0.99   0.99   1.00   1.00   1.00   1.00

Right-triangle grids are exact along the lattice axes and 1.5x (alternate) to 3x (forward) too
stiff for a diagonal fold; no scalar per-edge factor removes that.  Equilateral lattices are
isotropic to about 1% with the same weight (only hinges parallel to the fold axis carry angle,
every rhombus across the other two edge families stays planar), so `iso` stays 1.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class Mesh:
    uv: np.ndarray      # (n, 2) float64 material coordinates [m]
    tris: np.ndarray    # (m, 3) int32, counter-clockwise in uv
    h: float            # nominal pitch [m]
    kind: str
    lx: float
    ly: float

    @property
    def n(self):
        return len(self.uv)

    def areas(self):
        a, b, c = (self.uv[self.tris[:, i]] for i in range(3))
        return .5 * ((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]))

    def lumped_area(self):
        out = np.zeros(self.n)
        np.add.at(out, self.tris.ravel(), np.repeat(self.areas() / 3., 3))
        return out

    def xyz(self, origin=(0., 0., 0.), ex=(1., 0., 0.), ey=(0., 1., 0.)):
        o, ex, ey = (np.asarray(v, float) for v in (origin, ex, ey))
        return o + self.uv[:, :1] * ex + self.uv[:, 1:] * ey

    def quality(self):
        """Minimum of 2 * inradius / circumradius-like ratio (1 = equilateral)."""
        a, b, c = (self.uv[self.tris[:, i]] for i in range(3))
        la, lb, lc = (np.linalg.norm(v, axis=1) for v in (b - c, c - a, a - b))
        area = self.areas()
        return float((4. * np.sqrt(3.) * area / (la ** 2 + lb ** 2 + lc ** 2)).min())


def _ccw(uv, tris):
    tris = np.asarray(tris, np.int32).reshape(-1, 3)
    a, b, c = (uv[tris[:, i]] for i in range(3))
    area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    flip = area < 0.
    tris[flip] = tris[flip][:, [0, 2, 1]]
    return tris


def grid(lx, ly, h, pattern="alternate", x0=0., y0=0.):
    nx, ny = int(round(lx / h)), int(round(ly / h))
    i, j = np.meshgrid(np.arange(nx + 1), np.arange(ny + 1), indexing="ij")
    uv = np.stack((x0 + i.ravel() * h, y0 + j.ravel() * h), 1).astype(float)

    def idx(i, j):
        return i * (ny + 1) + j
    tris = []
    for a in range(nx):
        for b in range(ny):
            v00, v10, v11, v01 = idx(a, b), idx(a + 1, b), idx(a + 1, b + 1), idx(a, b + 1)
            if pattern == "forward" or (pattern == "alternate" and (a + b) % 2 == 0):
                tris += [(v00, v10, v01), (v10, v11, v01)]
            elif pattern in ("alternate", "backward"):
                tris += [(v00, v10, v11), (v00, v11, v01)]
            else:
                raise ValueError(pattern)
    return Mesh(uv, _ccw(uv, tris), h, "grid-" + pattern, nx * h, ny * h)


def diamond(lx, ly, h, x0=0., y0=0., lines=()):
    """Square lattice of pitch h rotated by 45 deg.  The rectangle is nx*d by ny*d with
    d = h / sqrt(2) and nx, ny rounded to even so that all four corners are lattice vertices.

    The lattice has no edges along x = const, so a clamp at x = v is a zigzag by default.
    For every v in `lines` (absolute x) the cells centred on that column are split along their
    vertical diagonal, which gives a straight line of edges of length sqrt(2) h."""
    d = h / np.sqrt(2.)
    nx, ny = 2 * int(round(lx / d / 2.)), 2 * int(round(ly / d / 2.))
    cols = {int(round((v - x0) / d)) for v in lines}
    index = -np.ones((nx + 1, ny + 1), int)
    uv = []
    for i in range(nx + 1):
        for j in range(ny + 1):
            if (i + j) % 2 == 0:
                index[i, j] = len(uv)
                uv.append((x0 + i * d, y0 + j * d))
    uv = np.array(uv, float)

    def get(i, j):
        return index[i, j] if 0 <= i <= nx and 0 <= j <= ny else -1
    tris = []
    for i in range(nx + 1):
        for j in range(ny + 1):
            if (i + j) % 2 == 0:
                continue
            w, e, s, n = get(i - 1, j), get(i + 1, j), get(i, j - 1), get(i, j + 1)
            present = [v for v in (w, s, e, n) if v >= 0]
            if len(present) == 4:
                if i % 2 == 0 and i not in cols:   # checkerboard in lattice coordinates (a + b = i - 1)
                    tris += [(w, s, e), (w, e, n)]
                else:
                    tris += [(s, e, n), (s, n, w)]
            elif len(present) == 3:
                tris.append(tuple(present))
    return Mesh(uv, _ccw(uv, tris), h, "diamond", nx * d, ny * d)


def hexgrid(lx, ly, h, angle=0., lines=(), x0=0., y0=0.):
    """Equilateral lattice (edge h) rotated by `angle` [rad], clipped to [0,lx]x[0,ly].

    The border and every vertical line x = value in `lines` (a clamp line) are resampled at
    pitch ~h; lattice points closer than 0.5 h to a resampled line are dropped so the
    line segments survive the (unconstrained) Delaunay triangulation.
    """
    from scipy.spatial import Delaunay
    c, s = np.cos(angle), np.sin(angle)
    r = np.hypot(lx, ly) + 2. * h
    n = int(np.ceil(r / h)) + 2
    a, b = np.meshgrid(np.arange(-n, n + 1), np.arange(-n, n + 1), indexing="ij")
    px = (a + .5 * b).ravel() * h
    py = (b * np.sqrt(3.) / 2.).ravel() * h
    # offset so no lattice row coincides with the border for the canonical angles
    px, py = px + .25 * h, py + .25 * h
    lat = np.stack((c * px - s * py + .5 * lx, s * px + c * py + .5 * ly), 1)
    keep = ((lat[:, 0] > .5 * h) & (lat[:, 0] < lx - .5 * h) &
            (lat[:, 1] > .5 * h) & (lat[:, 1] < ly - .5 * h))
    for v in lines:
        keep &= np.abs(lat[:, 0] - v) > .5 * h
    lat = lat[keep]
    mx, my = max(1, int(round(lx / h))), max(1, int(round(ly / h)))
    xs, ys = np.linspace(0., lx, mx + 1), np.linspace(0., ly, my + 1)
    border = [np.stack((xs, np.zeros_like(xs)), 1), np.stack((xs, np.full_like(xs, ly)), 1),
              np.stack((np.zeros(my - 1), ys[1:-1]), 1), np.stack((np.full(my - 1, lx), ys[1:-1]), 1)]
    for v in lines:
        border.append(np.stack((np.full(my - 1, v), ys[1:-1]), 1))
        border.append(np.array([[v, 0.], [v, ly]]))
    uv = np.unique(np.round(np.concatenate([lat] + border), 12), axis=0)
    tri = Delaunay(uv).simplices
    mesh = Mesh(uv + np.array([x0, y0]), _ccw(uv, tri), h, "hex%g" % np.degrees(angle), lx, ly)
    good = mesh.areas() > 1e-4 * h * h
    mesh.tris = mesh.tris[good]
    return mesh


def make(kind, lx, ly, h, lines=(), x0=0., y0=0.):
    """kind: grid | forward | diamond | hex0 | hex45 | hex90 (hex<deg>)."""
    if kind == "grid":
        return grid(lx, ly, h, "alternate", x0, y0)
    if kind == "forward":
        return grid(lx, ly, h, "forward", x0, y0)
    if kind == "diamond":
        return diamond(lx, ly, h, x0, y0)
    if kind == "diamondline":
        return diamond(lx, ly, h, x0, y0, lines)
    if kind.startswith("hex"):
        m = hexgrid(lx, ly, h, np.radians(float(kind[3:] or 0.)), [v - x0 for v in lines])
        m.uv = m.uv + np.array([x0, y0])
        return m
    raise ValueError(kind)


# ---------------------------------------------------------------------------- topology


def edge_table(tris):
    """Unique edges with opposite vertices: rows (o0, o1, v0, v1), o1 = -1 on the border.
    Orientation follows Newton: triangles (o0, v0, v1) and (o1, v1, v0) are both CCW."""
    tris = np.asarray(tris)
    table = {}
    for t in tris:
        for k in range(3):
            a, b, o = int(t[k]), int(t[(k + 1) % 3]), int(t[(k + 2) % 3])
            key = (min(a, b), max(a, b))
            table.setdefault(key, []).append((a, b, o))
    rows = []
    for (a, b), inc in table.items():
        if len(inc) == 1:
            p, q, o = inc[0]
            rows.append((o, -1, p, q))
        elif len(inc) == 2:
            p, q, o = inc[0]
            rows.append((o, inc[1][2], p, q))
        else:
            raise ValueError("non-manifold edge")
    return np.array(rows, np.int64)


def hinge_height(x, edges):
    """Mean incident-triangle height over each hinge edge, h_e = (A1 + A2) / L_e (nan on border).
    `x` may be (n, 2) or (n, 3); `edges` rows are (o0, o1, v0, v1)."""
    x = np.asarray(x, float)
    if x.shape[1] == 2:
        x = np.concatenate((x, np.zeros((len(x), 1))), 1)
    e = np.asarray(edges)
    inner = (e[:, 0] >= 0) & (e[:, 1] >= 0)
    out = np.full(len(e), np.nan)
    o0, o1, v0, v1 = (x[e[inner, k]] for k in range(4))
    d = v1 - v0
    L = np.linalg.norm(d, axis=1)
    a0 = .5 * np.linalg.norm(np.cross(d, o0 - v0), axis=1)
    a1 = .5 * np.linalg.norm(np.cross(d, o1 - v0), axis=1)
    out[inner] = (a0 + a1) / L
    return out


def hinge_weights(x, edges, iso=1.):
    """Per-edge factor w_e so that edge_ke = B * w_e (Newton VBD convention, k_e = edge_ke L_e)."""
    h = hinge_height(x, edges)
    w = np.where(np.isfinite(h), iso / np.where(np.isfinite(h), h, 1.), 0.)
    return w


def dihedral(x, edges):
    """Signed hinge angles [rad] (0 when flat), Newton convention."""
    e = np.asarray(edges)
    inner = (e[:, 0] >= 0) & (e[:, 1] >= 0)
    th = np.zeros(len(e))
    x0, x1, x2, x3 = (x[e[inner, k]] for k in range(4))
    n1 = np.cross(x2 - x0, x3 - x0)
    n2 = np.cross(x3 - x1, x2 - x1)
    ed = x3 - x2
    n1 /= np.linalg.norm(n1, axis=1)[:, None]
    n2 /= np.linalg.norm(n2, axis=1)[:, None]
    ed /= np.linalg.norm(ed, axis=1)[:, None]
    th[inner] = np.arctan2((np.cross(n1, n2) * ed).sum(1), (n1 * n2).sum(1))
    return th


def hinge_energy(x, rest_x, edges, B, iso=1., scale=None):
    """Hinge bending energy 1/2 sum B w_e L_e theta_e^2 with rest-geometry weights."""
    e = np.asarray(edges)
    w = hinge_weights(rest_x, e, iso)
    if scale is not None:
        w = w * scale
    r = np.asarray(rest_x, float)
    L = np.linalg.norm(r[e[:, 3]] - r[e[:, 2]], axis=1)
    return float(.5 * (B * w * L * dihedral(x, e) ** 2).sum())


def roll(uv, kappa, axis_angle):
    """Isometric map of the flat sheet onto a cylinder of curvature kappa whose axis makes
    `axis_angle` with the u axis.  Returns (n, 3) positions."""
    c, s = np.cos(axis_angle), np.sin(axis_angle)
    a = uv[:, 0] * c + uv[:, 1] * s        # along the axis
    b = -uv[:, 0] * s + uv[:, 1] * c       # across, gets rolled
    R = 1. / kappa
    y = R * np.sin(b * kappa)
    z = R * (1. - np.cos(b * kappa))
    return np.stack((a * c - y * s, a * s + y * c, z), 1)


def strain(x, mesh):
    """Per-triangle principal stretches minus one (Green-free, from the 3x2 deformation gradient).
    Returns (m, 2) array, largest first."""
    uv, t = mesh.uv, mesh.tris
    d = np.stack((uv[t[:, 1]] - uv[t[:, 0]], uv[t[:, 2]] - uv[t[:, 0]]), 2)   # (m, 2, 2) columns
    D = np.stack((x[t[:, 1]] - x[t[:, 0]], x[t[:, 2]] - x[t[:, 0]]), 2)       # (m, 3, 2)
    F = D @ np.linalg.inv(d)
    C = np.swapaxes(F, 1, 2) @ F
    ev = np.linalg.eigvalsh(C)
    return np.sqrt(np.maximum(ev[:, ::-1], 0.)) - 1.


def sampler(mesh, ref_uv):
    """Barycentric interpolation operator from mesh vertices to material points `ref_uv`.
    Returns (tri vertex indices (k, 3), weights (k, 3)); positions = (x[idx] * w[..., None]).sum(1)."""
    from scipy.spatial import cKDTree
    uv, t = mesh.uv, mesh.tris
    cen = uv[t].mean(1)
    k = min(12, len(t))
    _, cand = cKDTree(cen).query(ref_uv, k=k)
    cand = cand.reshape(len(ref_uv), -1)
    idx = np.zeros((len(ref_uv), 3), np.int64)
    wts = np.zeros((len(ref_uv), 3))
    best = np.full(len(ref_uv), -np.inf)
    for c in range(cand.shape[1]):
        tri = t[cand[:, c]]
        a, b, cc = uv[tri[:, 0]], uv[tri[:, 1]], uv[tri[:, 2]]
        v0, v1, v2 = b - a, cc - a, ref_uv - a
        den = v0[:, 0] * v1[:, 1] - v0[:, 1] * v1[:, 0]
        u = (v2[:, 0] * v1[:, 1] - v2[:, 1] * v1[:, 0]) / den
        v = (v0[:, 0] * v2[:, 1] - v0[:, 1] * v2[:, 0]) / den
        w = np.stack((1. - u - v, u, v), 1)
        score = w.min(1)                      # >= 0 inside; least negative otherwise
        better = score > best
        best = np.where(better, score, best)
        idx[better] = tri[better]
        wts[better] = w[better]
    if best.min() < -1e-6:
        raise ValueError("reference point outside the mesh")
    return idx, wts
