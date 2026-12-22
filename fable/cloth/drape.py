"""Cusick drape test geometry and descriptors (numpy + scipy, CPU).

A circular fabric sample of radius R2 is held concentrically between two horizontal discs of
radius R1; the overhanging ring drapes under gravity and its vertical (parallel-light) shadow
of area A is recorded.  Drape coefficient

    DC = (A - pi R1^2) / (pi R2^2 - pi R1^2)        (1 = stays flat, 0 = hangs straight down)

`disc_mesh` builds an equilateral lattice clipped to the sample circle with resampled rings at
the sample edge and at the disc edge (so that the clamp line is a line of mesh edges).
`shadow_area` rasterises the projected triangles; `fold_count` counts the lobes of the outline.
"""
import math

import numpy as np

from .mesh import Mesh, _ccw


def disc_mesh(R2, h, R1=None, angle=0.):
    """Equilateral lattice (edge h, one edge family along u when angle = 0) inside the circle of
    radius R2 centred at the origin.  Rings of vertices at pitch ~h are placed on r = R2 and, if
    given, on r = R1; lattice points closer than 0.5 h to a ring are dropped."""
    from scipy.spatial import Delaunay
    # index range large enough for the sheared (a, b) lattice to cover the whole circle
    # (an earlier version used ceil(R2 / h) + 3 and left two caps |v| > 0.9 R2 without lattice
    # points at 5 mm and 2.5 mm pitch, meshed by long slivers: see the notes)
    n = int(math.ceil(2.4 * R2 / h)) + 4
    a, b = np.meshgrid(np.arange(-n, n + 1), np.arange(-n, n + 1), indexing="ij")
    px = (a + .5 * b).ravel() * h + .25 * h
    py = (b * math.sqrt(3.) / 2.).ravel() * h + .25 * h
    c, s = math.cos(angle), math.sin(angle)
    lat = np.stack((c * px - s * py, s * px + c * py), 1)
    rad = np.hypot(lat[:, 0], lat[:, 1])
    keep = rad < R2 - .5 * h
    rings = [R2] + ([R1] if R1 else [])
    if R1:
        keep &= np.abs(rad - R1) > .5 * h
    pts = [lat[keep]]
    for R in rings:
        k = max(6, int(round(2. * math.pi * R / h)))
        t = (np.arange(k) + .5) * 2. * math.pi / k
        pts.append(np.stack((R * np.cos(t), R * np.sin(t)), 1))
    uv = np.concatenate(pts)
    tri = Delaunay(uv).simplices
    m = Mesh(uv, _ccw(uv, tri), h, "disc", 2. * R2, 2. * R2)
    good = m.areas() > 1e-4 * h * h
    m.tris = m.tris[good]
    return m


def shadow_area(x, tris, cell=5e-4):
    """Area of the vertical projection of the surface (union of projected triangles) [m2]."""
    x = np.asarray(x, float)
    lo = x[:, :2].min(0) - cell
    hi = x[:, :2].max(0) + cell
    nx, ny = (np.ceil((hi - lo) / cell)).astype(int)
    grid = np.zeros((nx, ny), bool)
    p = (x[:, :2] - lo) / cell
    for t in np.asarray(tris):
        a, b, c = p[t[0]], p[t[1]], p[t[2]]
        i0, i1 = int(math.floor(min(a[0], b[0], c[0]))), int(math.ceil(max(a[0], b[0], c[0])))
        j0, j1 = int(math.floor(min(a[1], b[1], c[1]))), int(math.ceil(max(a[1], b[1], c[1])))
        if i1 <= i0 or j1 <= j0:
            continue
        gx, gy = np.meshgrid(np.arange(i0, i1) + .5, np.arange(j0, j1) + .5, indexing="ij")
        den = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(den) < 1e-14:
            continue
        u = ((gx - a[0]) * (c[1] - a[1]) - (gy - a[1]) * (c[0] - a[0])) / den
        v = ((b[0] - a[0]) * (gy - a[1]) - (b[1] - a[1]) * (gx - a[0])) / den
        grid[i0:i1, j0:j1] |= (u >= 0.) & (v >= 0.) & (u + v <= 1.)
    return float(grid.sum()) * cell * cell


def drape_coefficient(x, tris, R1, R2, cell=5e-4):
    A = shadow_area(x, tris, cell)
    return (A - math.pi * R1 ** 2) / (math.pi * (R2 ** 2 - R1 ** 2))


def outline(x, uv, R2, tol=1e-6):
    """Material angle and projected radius of the sample-edge vertices, sorted by angle."""
    edge = np.nonzero(np.hypot(uv[:, 0], uv[:, 1]) >= R2 - tol)[0]
    ang = np.arctan2(uv[edge, 1], uv[edge, 0])
    order = np.argsort(ang)
    return ang[order], np.hypot(x[edge[order], 0], x[edge[order], 1]), edge[order]


def fold_count(x, uv, R2, prominence=2e-3):
    """Number of lobes (folds / nodes) of the draped outline: local maxima of the projected edge
    radius around the circle whose prominence exceeds `prominence` [m]."""
    from scipy.signal import find_peaks
    ang, rad, _ = outline(x, uv, R2)
    k = len(rad)
    # periodic: analyse three copies and keep the peaks of the middle one
    peaks, _ = find_peaks(np.concatenate((rad, rad, rad)), prominence=prominence)
    return int(((peaks >= k) & (peaks < 2 * k)).sum())


def descriptors(x, mesh, R1, R2, cell=5e-4):
    ang, rad, edge = outline(x, mesh.uv, R2)
    return dict(drape_coefficient=drape_coefficient(x, mesh.tris, R1, R2, cell),
                folds=fold_count(x, mesh.uv, R2), edge_radius_min_mm=float(rad.min()) * 1e3,
                edge_radius_max_mm=float(rad.max()) * 1e3,
                edge_drop_mean_mm=float(-(x[edge, 2] - x[:, 2].max()).mean()) * 1e3,
                edge_drop_max_mm=float(-(x[edge, 2] - x[:, 2].max()).min()) * 1e3)


def peirce_bending_length(overhang, angle_deg=41.5):
    """Bending length from the cantilever test reading: Peirce's formula
    c = l (cos(theta/2) / (8 tan theta))^(1/3); at 41.5 deg the factor is 0.5 (ASTM D1388,
    BS 3356: c = overhang / 2)."""
    th = math.radians(angle_deg)
    return overhang * (math.cos(th / 2.) / (8. * math.tan(th))) ** (1. / 3.)
