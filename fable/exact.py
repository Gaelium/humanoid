"""Exact distances between collision primitives, independent of the MuJoCo narrowphase.

MuJoCo 3.3.7 reports no contact for some box pairs that are separated by less
than the detection margin (found on a wrist yoke 0.57 mm from a wall-unit
face), so a clearance read from ``mj_collision`` alone can miss a near
contact. ``box_box`` is the closed-form distance used by the planning copy
for every box pair; ``gjk`` is a slow reference for any pair of convex
primitives, used only by tests and audits.
"""
import numpy as np

SIGNS = np.array([[i, j, k] for i in (-1., 1.) for j in (-1., 1.) for k in (-1., 1.)])
# The 12 edges of a box as (corner index of the start, axis along which the edge runs).
EDGES = [(c, a) for a in range(3) for c in range(8) if SIGNS[c, a] < 0]
EDGE_START = np.array([c for c, _ in EDGES])
EDGE_AXIS = np.array([a for _, a in EDGES])


def _segments(p0, u, q0, v):
    """Smallest distance between every segment p0+s*u and every segment q0+t*v (s, t in [0, 1])."""
    r = p0[:, None, :] - q0[None, :, :]
    a = np.einsum("ij,ij->i", u, u)[:, None]
    e = np.einsum("ij,ij->i", v, v)[None, :]
    b = u @ v.T
    c = np.einsum("ik,ijk->ij", u, r)
    f = np.einsum("jk,ijk->ij", v, r)
    denom = a * e - b * b
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(denom > 1e-14, np.clip((b * f - c * e) / denom, 0., 1.), 0.)
    t = (b * s + f) / e
    low, high = t < 0., t > 1.
    s = np.where(low, np.clip(-c / a, 0., 1.), s)
    s = np.where(high, np.clip((b - c) / a, 0., 1.), s)
    t = np.clip(t, 0., 1.)
    d = r + s[..., None] * u[:, None, :] - t[..., None] * v[None, :, :]
    return np.sqrt(np.einsum("ijk,ijk->ij", d, d))


def box_box(pa, ra, sa, pb, rb, sb):
    """Signed distance between two boxes (centre, rotation matrix, half sizes).

    Positive: exact separation. Negative: the boxes overlap; the value is minus the
    smallest overlap along a face normal (enough to rank and to refuse)."""
    rot = ra.T @ rb                      # B axes in A's frame
    t = ra.T @ (pb - pa)                 # B centre in A's frame
    absr = np.abs(rot) + 1e-12
    sep_a = np.abs(t) - (sa + absr @ sb)
    sep_b = np.abs(t @ rot) - (sa @ absr + sb)
    worst = max(sep_a.max(), sep_b.max())
    if worst <= 0.:
        # Edge cross products can still separate two overlapping-in-projection boxes.
        apart = False
        for i in range(3):
            i1, i2 = (i + 1) % 3, (i + 2) % 3
            for j in range(3):
                j1, j2 = (j + 1) % 3, (j + 2) % 3
                reach = (sa[i1] * absr[i2, j] + sa[i2] * absr[i1, j] + sb[j1] * absr[i, j2] + sb[j2] * absr[i, j1])
                if abs(t[i2] * rot[i1, j] - t[i1] * rot[i2, j]) > reach + 1e-12:
                    apart = True
        if not apart:
            return float(worst)
    corners_a = SIGNS * sa               # in A's frame
    corners_b = t + (SIGNS * sb) @ rot.T
    # Corners of each box against the other solid box.
    in_b = (corners_a - t) @ rot
    d1 = np.linalg.norm(np.maximum(np.abs(in_b) - sb, 0.), axis=1).min()
    d2 = np.linalg.norm(np.maximum(np.abs(corners_b) - sa, 0.), axis=1).min()
    ua = np.zeros((12, 3))
    ua[np.arange(12), EDGE_AXIS] = 2. * sa[EDGE_AXIS]
    ub = (2. * sb[EDGE_AXIS])[:, None] * rot.T[EDGE_AXIS]
    d3 = _segments(corners_a[EDGE_START], ua, corners_b[EDGE_START], ub).min()
    return float(min(d1, d2, d3))


_I, _J = np.repeat(np.arange(3), 3), np.tile(np.arange(3), 3)
_I1, _I2, _J1, _J2 = (_I + 1) % 3, (_I + 2) % 3, (_J + 1) % 3, (_J + 2) % 3
_E = np.arange(12)


def boxes(pa, ra, sa, pb, rb, sb, limit=np.inf):
    """``box_box`` for N pairs at once: arrays (N, 3), (N, 3, 3), (N, 3) for each box.

    Pairs separated by more than ``limit`` along a face normal return that separation (a
    lower bound of their distance) without the exact computation."""
    rot = np.swapaxes(ra, 1, 2) @ rb
    t = (np.swapaxes(ra, 1, 2) @ (pb - pa)[:, :, None])[:, :, 0]
    absr = np.abs(rot) + 1e-12
    sep_a = np.abs(t) - (sa + (absr @ sb[:, :, None])[:, :, 0])
    sep_b = np.abs((t[:, None, :] @ rot)[:, 0, :]) - ((sa[:, None, :] @ absr)[:, 0, :] + sb)
    out = np.maximum(sep_a.max(axis=1), sep_b.max(axis=1))
    keep = np.flatnonzero(out < limit)
    if not keep.size:
        return out
    rot, t, absr, sa, sb, worst = rot[keep], t[keep], absr[keep], sa[keep], sb[keep], out[keep]
    reach = (sa[:, _I1] * absr[:, _I2, _J] + sa[:, _I2] * absr[:, _I1, _J] + sb[:, _J1] * absr[:, _I, _J2]
             + sb[:, _J2] * absr[:, _I, _J1])
    cross = np.abs(t[:, _I2] * rot[:, _I1, _J] - t[:, _I1] * rot[:, _I2, _J]) - reach
    apart = (worst > 0.) | (cross > 1e-12).any(axis=1)
    rot_t = np.swapaxes(rot, 1, 2)
    corners_a = SIGNS[None] * sa[:, None, :]
    corners_b = t[:, None, :] + (SIGNS[None] * sb[:, None, :]) @ rot_t
    in_b = (corners_a - t[:, None, :]) @ rot
    d1 = np.sqrt((np.maximum(np.abs(in_b) - sb[:, None, :], 0.) ** 2).sum(axis=2)).min(axis=1)
    d2 = np.sqrt((np.maximum(np.abs(corners_b) - sa[:, None, :], 0.) ** 2).sum(axis=2)).min(axis=1)
    upper = np.minimum(d1, d2)
    result = np.where(apart, upper, worst)
    # The face separation is a lower bound and a corner distance an upper bound. Where they
    # meet (a corner or an edge of one box over a face of the other) the answer is exact;
    # only crossed edges need the edge-against-edge search.
    edges = np.flatnonzero(apart & (upper - np.maximum(worst, 0.) > 1e-9))
    if edges.size:
        sa, sb, rot_t = sa[edges], sb[edges], rot_t[edges]
        n = len(edges)
        ua = np.zeros((n, 12, 3))
        ua[:, _E, EDGE_AXIS] = 2. * sa[:, EDGE_AXIS]
        ub = 2. * sb[:, EDGE_AXIS, None] * rot_t[:, EDGE_AXIS, :]
        p0, q0 = corners_a[edges][:, EDGE_START], corners_b[edges][:, EDGE_START]
        r = p0[:, :, None, :] - q0[:, None, :, :]
        a = (ua * ua).sum(axis=2)[:, :, None]
        e = (ub * ub).sum(axis=2)[:, None, :]
        b = ua @ np.swapaxes(ub, 1, 2)
        c = (ua[:, :, None, :] * r).sum(axis=3)
        f = (ub[:, None, :, :] * r).sum(axis=3)
        denom = a * e - b * b
        with np.errstate(divide="ignore", invalid="ignore"):
            s_ = np.where(denom > 1e-14, np.clip((b * f - c * e) / denom, 0., 1.), 0.)
        t_ = (b * s_ + f) / e
        s_ = np.where(t_ < 0., np.clip(-c / a, 0., 1.), s_)
        s_ = np.where(t_ > 1., np.clip((b - c) / a, 0., 1.), s_)
        t_ = np.clip(t_, 0., 1.)
        d = r + s_[..., None] * ua[:, :, None, :] - t_[..., None] * ub[:, None, :, :]
        d3 = np.sqrt((d * d).sum(axis=3)).reshape(n, -1).min(axis=1)
        result[edges] = np.minimum(upper[edges], d3)
    out[keep] = result
    return out


# --- slow reference for tests and audits -------------------------------------
def project(shape, point):
    """Closest point of a solid primitive ``(kind, pos, rot, size)`` to a world point."""
    kind, pos, rot, size = shape
    x = rot.T @ (point - pos)
    if kind == "box":
        y = np.clip(x, -size[:3], size[:3])
    elif kind == "sphere":
        norm = np.linalg.norm(x)
        y = x if norm <= size[0] else x * (size[0] / norm)
    elif kind == "capsule":
        axis = np.array([0., 0., np.clip(x[2], -size[1], size[1])])
        off = x - axis
        norm = np.linalg.norm(off)
        y = x if norm <= size[0] else axis + off * (size[0] / norm)
    elif kind == "cylinder":
        y = x.copy()
        y[2] = np.clip(x[2], -size[1], size[1])
        norm = np.hypot(x[0], x[1])
        if norm > size[0]:
            y[:2] = x[:2] * (size[0] / norm)
    else:
        raise ValueError(kind)
    return pos + rot @ y


def reference(a, b, iterations=3000, tolerance=1e-10):
    """Distance between two convex primitives by alternating projections (0 if they touch).

    Slow and simple; shares nothing with MuJoCo or with ``box_box``."""
    x = project(a, b[1])
    gap = np.inf
    for _ in range(iterations):
        y = project(b, x)
        x = project(a, y)
        new = np.linalg.norm(x - y)
        if gap - new < tolerance:
            break
        gap = new
    return float(np.linalg.norm(x - project(b, x)))
