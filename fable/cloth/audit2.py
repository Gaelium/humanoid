"""Exact-arithmetic recheck of the crossings reported by the round-1 audit (`audit.py`).

`audit.intersections` evaluates five orient3d determinants per (edge, triangle) candidate in
float64 and counts a crossing when their signs say so.  When an edge and a triangle are exactly
or almost coplanar (a flat or taut part of a sheet computed in float64, which the float32
solvers of round 1 never produced) all five determinants are round-off noise around zero and
the sign pattern of a crossing appears by chance for primitives that are millimetres apart
inside their common plane.  This module re-evaluates the reported pairs

* with exact rational arithmetic on the stored float64 coordinates (`exact_count`): the sign
  pattern of the true determinants, with no tolerance and no round-off, and
* geometrically (`separation`): the distance between the segment and the triangle, which is
  zero for a real crossing.

The round-1 audit itself is not modified; both numbers are reported (raw and exact).
"""
from fractions import Fraction

import numpy as np


def _orient(a, b, c, d):
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    w = [d[i] - a[i] for i in range(3)]
    return ((u[1] * v[2] - u[2] * v[1]) * w[0] + (u[2] * v[0] - u[0] * v[2]) * w[1]
            + (u[0] * v[1] - u[1] * v[0]) * w[2])


def _sign(v):
    return (v > 0) - (v < 0)


def crosses_exact(p, q, a, b, c):
    """True iff the open segment pq crosses the interior of triangle abc (exact arithmetic on the
    given float64 coordinates; touching and coplanar configurations are not crossings)."""
    p, q, a, b, c = ([Fraction(float(t)) for t in v] for v in (p, q, a, b, c))
    if _sign(_orient(a, b, c, p)) * _sign(_orient(a, b, c, q)) >= 0:
        return False
    s = (_sign(_orient(p, q, a, b)), _sign(_orient(p, q, b, c)), _sign(_orient(p, q, c, a)))
    return s == (1, 1, 1) or s == (-1, -1, -1)


def exact_count(x, tris, pairs):
    """Number of the reported (edge vertex, edge vertex, triangle) rows that really cross."""
    x = np.asarray(x, np.float64)
    tris = np.asarray(tris, np.int64)
    return sum(bool(crosses_exact(x[e0], x[e1], *x[tris[t]])) for e0, e1, t in np.asarray(pairs, np.int64))


def _seg_seg(p1, q1, p2, q2):
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = np.clip((b * f - c * e) / den, 0., 1.) if den > 1e-300 else 0.
    t = (b * s + f) / e if e > 1e-300 else 0.
    if t < 0.:
        t, s = 0., np.clip(-c / a, 0., 1.) if a > 1e-300 else 0.
    elif t > 1.:
        t, s = 1., np.clip((b - c) / a, 0., 1.) if a > 1e-300 else 0.
    return float(np.linalg.norm(p1 + s * d1 - p2 - t * d2))


def _point_tri(p, a, b, c):
    n = np.cross(b - a, c - a)
    nn = n @ n
    if nn > 1e-300:
        w = p - a
        g = np.cross(b - a, w) @ n / nn
        be = np.cross(w, c - a) @ n / nn
        if g >= 0. and be >= 0. and g + be <= 1.:
            return abs(float(w @ n)) / float(np.sqrt(nn))
    return min(_seg_seg(p, p, a, b), _seg_seg(p, p, b, c), _seg_seg(p, p, c, a))


def separation(p, q, a, b, c):
    """Distance between segment pq and triangle abc [m] (float64; 0 for a crossing)."""
    p, q, a, b, c = (np.asarray(v, np.float64) for v in (p, q, a, b, c))
    n = np.cross(b - a, c - a)
    dp, dq = (p - a) @ n, (q - a) @ n
    if dp * dq < 0.:                                   # the segment meets the plane: inside the triangle?
        hit = p + (q - p) * (dp / (dp - dq))
        w, nn = hit - a, n @ n
        g = np.cross(b - a, w) @ n / nn
        be = np.cross(w, c - a) @ n / nn
        if g >= 0. and be >= 0. and g + be <= 1.:
            return 0.
    return min(_point_tri(p, a, b, c), _point_tri(q, a, b, c),
               _seg_seg(p, q, a, b), _seg_seg(p, q, b, c), _seg_seg(p, q, c, a))


def recheck(x, tris, limit=5000):
    """(raw count of the round-1 audit, exact count, smallest separation of the raw pairs [m]).
    The exact recheck is skipped (exact = raw) when the raw count exceeds `limit`."""
    from . import audit
    n, pairs = audit.intersections(x, tris, pairs=True)
    if n == 0:
        return 0, 0, None
    if n > limit:
        return n, n, None
    x = np.asarray(x, np.float64)
    tris = np.asarray(tris, np.int64)
    sep = min(separation(x[e0], x[e1], *x[tris[t]]) for e0, e1, t in pairs)
    return n, exact_count(x, tris, pairs), sep
