"""Cusick disc geometry, initial condition and independent final-state checks."""
import numpy as np
from scipy.signal import find_peaks
from scipy.spatial import Delaunay

from .measure import CLAMP, SAMPLE, discs
from .shell import Sheet


def specimen(h, mesh="reference"):
    """Two controls with identical clamp and outer rim coordinates."""
    uv, tri = discs(h)
    if mesh == "bands":
        # Fit one approximately equilateral row on the exterior side of the
        # clamp and on the interior side of the free rim. Preserve both rims.
        r = np.linalg.norm(uv, axis=1)
        altitude = h*np.sqrt(3.)/2
        keep = ((r <= CLAMP+1e-9) | (r >= SAMPLE-1e-9)
                | ((r > CLAMP+altitude+h/2) & (r < SAMPLE-altitude-h/2)))
        rows = [uv[keep]]
        for radius, distance in ((CLAMP, altitude), (SAMPLE, -altitude)):
            count = round(2*np.pi*radius/h)
            angle = np.arange(count)*2*np.pi/count
            rows.append((radius+distance)*np.column_stack((np.cos(angle), np.sin(angle))))
        uv = np.vstack(rows)
        tri = Delaunay(uv).simplices
    elif mesh != "reference":
        raise ValueError(mesh)
    sheet = Sheet.build(uv, tri, np.hypot(*uv.T) <= CLAMP+1e-9)
    if np.min(sheet.area) <= 1e-4*h**2:
        raise ValueError("Degenerate face")
    return sheet


def initial(sheet):
    """Match the smooth drape perturbation of fxcloth02 at 9824e71."""
    rng = np.random.default_rng(0)
    u, v = sheet.uv.T
    phi = np.arctan2(v, u)
    z = np.zeros(len(v))
    for mode in range(2, 9):
        z += rng.standard_normal()*np.cos(mode*phi+rng.uniform(0., 2*np.pi))
    height = 2e-4*z*np.clip((np.hypot(u, v)-CLAMP)/(SAMPLE-CLAMP), 0., 1.)/np.sqrt(7.)
    return np.column_stack((u, v, height))


def lobes(sheet, xyz):
    """Peak count on the material rim with the original 2 mm prominence."""
    rim = np.flatnonzero(np.linalg.norm(sheet.uv, axis=1) >= SAMPLE-1e-9)
    ordered = rim[np.argsort(np.arctan2(sheet.uv[rim, 1], sheet.uv[rim, 0]))]
    radius = np.linalg.norm(xyz[ordered, :2], axis=1)
    peaks = find_peaks(np.tile(radius, 3), prominence=.002)[0]
    return int(np.count_nonzero((peaks >= len(rim)) & (peaks < 2*len(rim))))


def _overlap(a, b, tol):
    """Separating axes for triangle pairs, including coplanar edges."""
    ea, eb = np.roll(a, -1, axis=1)-a, np.roll(b, -1, axis=1)-b
    na = np.cross(ea[:, 0], ea[:, 1])
    nb = np.cross(eb[:, 0], eb[:, 1])
    hit = np.ones(len(a), dtype=bool)

    def check(axis):
        scale = tol*np.linalg.norm(axis, axis=1)
        left = np.einsum("nki,ni->nk", a, axis)
        right = np.einsum("nki,ni->nk", b, axis)
        hit[:] &= ((left.min(axis=1) <= right.max(axis=1)+scale)
                   & (right.min(axis=1) <= left.max(axis=1)+scale))

    check(na)
    check(nb)
    for i in range(3):
        check(np.cross(na, ea[:, i]))
        check(np.cross(nb, eb[:, i]))
        for j in range(3):
            check(np.cross(ea[:, i], eb[:, j]))
    return int(hit.sum())


def overlaps(xyz, tri, tol=1e-9):
    """Count potential contacts of triangles with no common vertex.

    This is a final-position rejection check. It includes coplanar overlaps
    and near touches and cannot certify a swept or shared-vertex trajectory.
    """
    verts = np.asarray(xyz, dtype=float)[tri]
    ab, ac = verts[:, 1]-verts[:, 0], verts[:, 2]-verts[:, 0]
    if (not np.isfinite(verts).all() or tol < 0
            or np.any(np.linalg.norm(np.cross(ab, ac), axis=1) <= 1e-15)):
        raise ValueError("Invalid triangle for overlap test")
    low, high = verts.min(axis=1), verts.max(axis=1)
    order = np.argsort(low[:, 0])
    end = np.searchsorted(low[order, 0], high[order, 0]+tol, side="right")
    pending = []
    count = 0
    for start, (i, stop) in enumerate(zip(order, end)):
        js = order[start+1:stop]
        candidate = ((low[js, 1] <= high[i, 1]+tol) & (high[js, 1]+tol >= low[i, 1])
                     & (low[js, 2] <= high[i, 2]+tol) & (high[js, 2]+tol >= low[i, 2]))
        for j in js[candidate]:
            if not np.any(tri[i, :, None] == tri[j]):
                pending.append((i, j))
        if len(pending) >= 8192 or start == len(order)-1:
            if pending:
                left, right = np.asarray(pending).T
                count += _overlap(verts[left], verts[right], tol)
                pending.clear()
    return count
