"""Gripper paths for a half fold of a sheet lying on a table (numpy only).

The sheet occupies 0 <= x <= L, the gripped band is the strip ell <= x <= L (ell = L - band),
the fold line is x = L / 2 and the free flap between fold line and band has length r = ell - L/2.
A path gives the position P = (x, z) of the inner band edge (material x = ell) and the angle psi
of the band (direction from the inner edge to the sheet edge, 0 = +x, pi = -x) as functions of a
path fraction u in [0, 1] (by arc length).

String model used to reason about slack.  The lower part of the sheet stays on the table up to a
peel point x_c; the rest (length ell - x_c) spans to the gripper.  No stretch is needed while

    |P - (x_c, 0)| <= ell - x_c        for some peel point x_c,

and with the lower half left alone (x_c >= L / 2) this is the disc |P - (L/2, 0)| <= r.

* "rigid"  (round 1): P on the circle of radius R about the fold line plus the round-1 lift
  term, band rotating rigidly.  The chord equals the flap length all the time (zero slack) and
  the lift term puts P outside the disc: the flap is a taut straight line whose horizontal
  tension can only come from dragging the lower half.  Round 1 called this a path-design fault.
* "polar"  P = fold line + rho(theta) (cos theta, sin theta) with rho = r (1 - sigma sin theta).
* "jhang"  (the path that worked, see the notes) the same three phases as "slack" below but the
  lifted span hangs almost vertically: its horizontal extent is a tanh(s / a), saturating at
  a (about 0.7 bending lengths, the size of the bend where the cloth leaves the table), instead
  of the catenary's a asinh(s / a).  No horizontal tension is asked from the cloth, so the fold
  loop is not rolled along the table.
* "slack"  (first design, FAILED on the towel: its horizontal tension rolls the fold loop) the catenary path: the span from the peel point to the
  gripper is a catenary with horizontal tangent at the table and parameter a, i.e. horizontal
  tension H = w a per unit width, chosen well below the friction that holds the lower half
  (mu w L / 2).  Three phases:
    1  lift:   peeled length s from 0 to r,  P = (ell - s + a asinh(s/a), sqrt(s^2 + a^2) - a)
    2  carry:  horizontal transfer at the top to the mirror image of the end of phase 1
    3  lay:    the mirror image of phase 1 run backwards, on top of the lower layer
  The band angle follows the catenary tangent, psi = atan2(s, a), and its mirror image.
  By the triangle inequality the chord from the fold line never exceeds r in any phase.
"""
import math

import numpy as np


class HalfFold:
    def __init__(self, L, band=.01, kind="slack", a=.04, sigma=.15, z0=5e-4, z_top=1.5e-3,
                 lift=.006, thickness=1e-3, samples=4000):
        self.L, self.band, self.kind, self.a, self.sigma = L, band, kind, a, sigma
        self.ell = L - band
        self.r = self.ell - L / 2.
        self.z0, self.z_top, self.lift, self.thickness = z0, z_top, lift, thickness
        q = np.linspace(0., 1., samples + 1)
        pts = np.array([self._raw(v) for v in q])
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        self._q = q
        self._s = np.concatenate(([0.], np.cumsum(seg)))
        self.length = float(self._s[-1])

    # raw parametrisation, q in [0, 1] (not arc length)
    def _raw(self, q):
        L, ell, r, a = self.L, self.ell, self.r, self.a
        if self.kind == "rigid":
            ang = math.pi * q
            return (L / 2. + r * math.cos(ang), self.z0 + r * math.sin(ang) + (self.thickness + self.lift) * q, ang)
        if self.kind == "polar":
            ang = math.pi * q
            rho = r * (1. - self.sigma * math.sin(ang))
            return (L / 2. + rho * math.cos(ang), self.z0 + rho * math.sin(ang) + (self.z_top - self.z0) * q, ang)
        if self.kind not in ("slack", "jhang"):
            raise ValueError(self.kind)
        # horizontal extent of the lifted span: catenary (grows like a log) or saturating at a
        ext = (lambda s: a * math.asinh(s / a)) if self.kind == "slack" else (lambda s: a * math.tanh(s / a))
        top = math.sqrt(r * r + a * a) - a
        half = ext(r)
        psi_top = math.atan2(r, a)
        # the three phases get raw-parameter shares proportional to rough lengths
        l1 = math.hypot(r - half, top)
        l2 = max(2. * half, 1e-6)
        q1, q2 = l1 / (2. * l1 + l2), (l1 + l2) / (2. * l1 + l2)
        if q <= q1:
            s = r * q / q1
            return (ell - s + ext(s), self.z0 + math.sqrt(s * s + a * a) - a, math.atan2(s, a))
        if q <= q2:
            f = (q - q1) / (q2 - q1)
            f = f * f * (3. - 2. * f)
            return (L / 2. + half * (1. - 2. * f), self.z0 + top + (self.z_top - self.z0) * f,
                    psi_top + (math.pi - 2. * psi_top) * f)
        s = r * (1. - q) / (1. - q2)
        return (L - (ell - s + ext(s)), self.z_top + math.sqrt(s * s + a * a) - a, math.pi - math.atan2(s, a))

    def pose(self, u):
        """Inner band edge (x, z) and band angle at path fraction u (arc-length fraction)."""
        q = float(np.interp(min(max(u, 0.), 1.) * self.length, self._s, self._q))
        return self._raw(q)

    def band_positions(self, u, x0):
        """Positions of the band vertices: x0 are their flat rest positions (n, 3)."""
        px, pz, psi = self.pose(u)
        d = x0[:, 0] - self.ell
        out = np.array(x0, float)
        out[:, 0] = px + d * math.cos(psi)
        out[:, 2] = pz + d * math.sin(psi)
        return out

    def slack(self, u):
        """String-model slack r - |P - fold line| [m] (negative: the flap must stretch or the
        lower half must move)."""
        px, pz, _ = self.pose(u)
        return self.r - math.hypot(px - self.L / 2., pz - self.z0)

    def profile(self, n=200):
        u = np.linspace(0., 1., n + 1)
        p = np.array([self.pose(v) for v in u])
        return u, p, np.array([self.slack(v) for v in u])


def smoothstep(t):
    t = min(max(t, 0.), 1.)
    return t * t * (3. - 2. * t)


def edge_alignment(x, uv, L, W, band=.01):
    """Alignment of the moved edge (material x = L) on the resting edge (material x = 0) after a
    half fold: mean and maximum offset along x, skew, and the distance of the two corner pairs.
    `x` are world positions (n, 3), `uv` material coordinates (n, 2)."""
    hi = np.nonzero(uv[:, 0] >= L - 1e-9)[0]
    lo = np.nonzero(uv[:, 0] <= 1e-9)[0]
    hi = hi[np.argsort(uv[hi, 1])]
    lo = lo[np.argsort(uv[lo, 1])]
    ys = np.linspace(0., W, 31)
    xh = np.interp(ys, uv[hi, 1], x[hi, 0])
    xl = np.interp(ys, uv[lo, 1], x[lo, 0])
    yh = np.interp(ys, uv[hi, 1], x[hi, 1])
    yl = np.interp(ys, uv[lo, 1], x[lo, 1])
    dx = xh - xl
    corners = [float(math.hypot(dx[0], yh[0] - yl[0])), float(math.hypot(dx[-1], yh[-1] - yl[-1]))]
    return dict(mean_mm=float(dx.mean()) * 1e3, max_abs_mm=float(np.abs(dx).max()) * 1e3,
                skew_mm=float(dx[-1] - dx[0]) * 1e3, lateral_mm=float(np.abs(yh - yl).max()) * 1e3,
                corner_mm=[c * 1e3 for c in corners], top_edge_height_mm=float(x[hi, 2].mean()) * 1e3)
