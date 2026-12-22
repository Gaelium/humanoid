"""Float64 reference for a sheet draped over a table edge: a planar discrete elastica with the
same contact law as the 3D solver (numpy + scipy, CPU, no Warp).

Per unit width, nodes i = 0..n at rest spacing h along the sheet (material coordinate s_i):

  stretch  1/2 (C / h) (l_i - h)^2 per segment        C = Y / (1 - nu^2) (cylindrical bending of a wide sheet)
  bending  1/2 (B / h) theta_i^2 at interior nodes    theta = turning angle between segments
  gravity  rho g h z_i (half weight at the two ends)
  contact  K h dhat Bfun(d_i / dhat), Bfun(s) = -(s - 1)^2 ln s, d = signed distance to the table:
           solid where x <= 0 and z <= 0 with the edge rounded to radius r (as `ipn` EDGE shape)

The nodes with material coordinate s <= s_hold are held (the sheet is pinned on the table far
from the edge), there is no friction: the equilibrium is unique and comparable.  Solved by a
regularised Newton descent with a banded finite-difference Hessian of the analytic gradient
(node j couples to j-2..j+2, so 10 gradient evaluations give the whole Hessian).
"""
import math

import numpy as np


def _bar(s):
    out = np.zeros_like(s)
    m = s < 1.
    out[m] = -(s[m] - 1.) ** 2 * np.log(s[m])
    return out


def _bar1(s):
    out = np.zeros_like(s)
    m = s < 1.
    out[m] = -2. * (s[m] - 1.) * np.log(s[m]) - (s[m] - 1.) ** 2 / s[m]
    return out


def edge_sdf(x, z, r):
    """Signed distance and gradient to the table solid {x <= 0, z <= 0} with a rounded edge."""
    a, b = x + r, z + r
    d = np.where(b >= a, b - r, a - r)
    gx = np.where(b >= a, 0., 1.)
    gz = np.where(b >= a, 1., 0.)
    corner = (a > 0.) & (b > 0.)
    ln = np.sqrt(np.where(corner, a * a + b * b, 1.))
    d = np.where(corner, ln - r, d)
    gx = np.where(corner, a / ln, gx)
    gz = np.where(corner, b / ln, gz)
    return d, gx, gz


def resting_height(rho, K, dhat, g=9.81):
    """Height of a sheet lying on the plane: K Bfun'(z / dhat) = -rho g (bisection)."""
    lo, hi = 1e-6, 1.
    for _ in range(200):
        mid = .5 * (lo + hi)
        if -K * _bar1(np.array([mid]))[0] > rho * g:
            lo = mid
        else:
            hi = mid
    return .5 * (lo + hi) * dhat


class EdgeSheet:
    def __init__(self, length_on, overhang, h, rho, B, C, radius=.003, K=1e4, dhat=5e-4, hold=.005, g=9.81):
        self.n = int(round((length_on + overhang) / h))
        self.h = (length_on + overhang) / self.n
        self.s = -length_on + self.h * np.arange(self.n + 1)       # material coordinate, edge at s = 0
        self.rho, self.B, self.C, self.r, self.K, self.dhat, self.g = rho, B, C, radius, K, dhat, g
        self.z_rest = resting_height(rho, K, dhat, g)
        self.held = self.s <= -length_on + hold + 1e-12
        self.w = np.full(self.n + 1, self.h)
        self.w[[0, -1]] *= .5
        self.x0 = np.stack((self.s, np.full(self.n + 1, self.z_rest)), 1)

    def energy(self, q, grad=True):
        p = q.reshape(-1, 2)
        h = self.h
        d = p[1:] - p[:-1]
        l = np.hypot(d[:, 0], d[:, 1])
        e = .5 * self.C / h * ((l - h) ** 2).sum()
        t = d / l[:, None]
        cr = t[:-1, 0] * t[1:, 1] - t[:-1, 1] * t[1:, 0]
        dt = (t[:-1] * t[1:]).sum(1)
        th = np.arctan2(cr, dt)
        e += .5 * self.B / h * (th ** 2).sum()
        e += self.rho * self.g * (self.w * p[:, 1]).sum()
        dist, gx, gz = edge_sdf(p[:, 0], p[:, 1], self.r)
        if (dist <= 0.).any():
            return (np.inf, None) if grad else np.inf
        sc = dist / self.dhat
        e += self.K * self.dhat * (self.w * _bar(sc)).sum()
        if not grad:
            return e
        g = np.zeros_like(p)
        f = (self.C / h * (l - h))[:, None] * t
        g[1:] += f
        g[:-1] -= f
        # d theta / d segment vectors: theta = angle(t_a, t_b); d theta/d d_a = -perp(t_a)/l_a, d theta/d d_b = perp(t_b)/l_b
        pa = np.stack((-t[:-1, 1], t[:-1, 0]), 1) / l[:-1, None]
        pb = np.stack((-t[1:, 1], t[1:, 0]), 1) / l[1:, None]
        c = (self.B / h * th)[:, None]
        ga, gb = -c * pa, c * pb
        g[1:-1] += ga
        g[:-2] -= ga
        g[2:] += gb
        g[1:-1] -= gb
        g[:, 1] += self.rho * self.g * self.w
        k = self.K * self.w * _bar1(sc)
        g[:, 0] += k * gx
        g[:, 1] += k * gz
        g[self.held] = 0.
        return e, g.ravel()

    def hessian(self, q, eps=1e-7):
        """Banded finite-difference Hessian of the analytic gradient (sparse)."""
        from scipy.sparse import coo_matrix
        n = self.n + 1
        rows, cols, vals = [], [], []
        for color in range(5):
            nodes = np.arange(color, n, 5)
            for comp in range(2):
                dq = np.zeros(2 * n)
                dq[2 * nodes + comp] = eps
                col = ((self.energy(q + dq)[1] - self.energy(q - dq)[1]) / (2. * eps)).reshape(n, 2)
                for k in range(-2, 3):
                    r = nodes + k
                    ok = (r >= 0) & (r < n)
                    for c2 in range(2):
                        rows.append(2 * r[ok] + c2)
                        cols.append(2 * nodes[ok] + comp)
                        vals.append(col[r[ok], c2])
        return coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(2 * n, 2 * n)).tocsc()

    def solve(self, tol=1e-6, max_iter=1500, verbose=False):
        """Viscously regularised Newton descent to the equilibrium.  Returns node positions."""
        from scipy.sparse import identity
        from scipy.sparse.linalg import spsolve
        q = self.x0.ravel().copy()
        free = np.repeat(~self.held, 2)
        idx = np.nonzero(free)[0]
        reg = 1e3 * self.rho * self.h            # mass / dt^2 with dt ~ 0.03 s, decreased as it converges
        eye = identity(len(idx), format="csc")
        e, g = self.energy(q)
        for it in range(max_iter):
            H = self.hessian(q)[idx][:, idx]
            H = .5 * (H + H.T)
            while True:
                step = spsolve(H + reg * eye, -g[idx])
                a = 1.
                ok = False
                for _ in range(40):
                    q1 = q.copy()
                    q1[idx] += a * step
                    e1, g1 = self.energy(q1)
                    if np.isfinite(e1) and e1 <= e + 1e-4 * a * float(g[idx] @ step):
                        ok = True
                        break
                    a *= .5
                if ok or reg > 1e12:
                    break
                reg *= 10.
            if not ok:
                break
            move = float(np.abs(q1 - q).max())
            q, e, g = q1, e1, g1
            if a == 1.:
                reg = max(reg * .3, 1e-9 * self.C / self.h)
            res = float(np.abs(g[idx]).max()) / (self.rho * self.g * self.h)
            if verbose and it % 20 == 0:
                print(it, "E %.9e res %.2e move %.2e reg %.1e a %.3f" % (e, res, move, reg, a))
            if res < tol or (move < 1e-13 and a == 1.):
                break
        self.residual = float(np.abs(g[idx]).max()) / (self.rho * self.g * self.h)
        self.iterations = it + 1
        return q.reshape(-1, 2)


def summary(model, p):
    """Descriptors of a solved profile: tip position, lift-off behind the edge, contact arc."""
    s = model.s
    dist, _, _ = edge_sdf(p[:, 0], p[:, 1], model.r)
    on = s < 0.
    return dict(tip_x_mm=float(p[-1, 0]) * 1e3, tip_z_mm=float(p[-1, 1]) * 1e3,
                max_lift_mm=float((p[on, 1]).max() - model.z_rest) * 1e3,
                lift_at_mm=float(s[on][np.argmax(p[on, 1])]) * 1e3,
                min_gap_mm=float(dist.min()) * 1e3, edge_shift_mm=float(p[np.argmin(np.abs(s)), 0]) * 1e3,
                stretch=float(np.abs(np.hypot(*(p[1:] - p[:-1]).T) / model.h - 1.).max()),
                residual=model.residual, iterations=model.iterations)
