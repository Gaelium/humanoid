"""Heavy elastica: a horizontal strip clamped at one end, bent by its own weight.

With arc length s from the clamp and theta(s) the tangent angle below horizontal, moment
balance of the outboard part gives

    B theta''(s) = -w (L - s) cos(theta),     theta(0) = 0,  theta'(L) = 0,

where B is the bending rigidity per unit width and w = rho g the weight per unit area.
With t = s / L and the Peirce bending length c = (B / w)^(1/3):

    theta''(t) = -(L / c)^3 (1 - t) cos(theta).

Tip drop = L * int sin(theta) dt, horizontal reach = L * int cos(theta) dt.
Small-load limit: drop -> L (L/c)^3 / 8 (Euler-Bernoulli w L^4 / (8 B)).

Solved by RK4 shooting on theta'(0) with bisection/secant (float64, no scipy required).
"""
import math

import numpy as np


def _shoot(k, lam, n):
    """Integrate from the clamp with theta'(0) = k; return (theta'(1), drop, reach, theta(1))."""
    h = 1. / n
    th, om, drop, reach = 0., k, 0., 0.

    def f(t, th, om):
        return om, -lam * (1. - t) * math.cos(th)

    for i in range(n):
        t = i * h
        a1, b1 = f(t, th, om)
        a2, b2 = f(t + .5 * h, th + .5 * h * a1, om + .5 * h * b1)
        a3, b3 = f(t + .5 * h, th + .5 * h * a2, om + .5 * h * b2)
        a4, b4 = f(t + h, th + h * a3, om + h * b3)
        # Simpson on sin/cos with the RK4 midpoint state
        thm = th + .5 * h * a1 + h * h * b1 / 8.  # midpoint angle (Taylor, third order)
        thn = th + h * (a1 + 2 * a2 + 2 * a3 + a4) / 6.
        omn = om + h * (b1 + 2 * b2 + 2 * b3 + b4) / 6.
        drop += h * (math.sin(th) + 4. * math.sin(thm) + math.sin(thn)) / 6.
        reach += h * (math.cos(th) + 4. * math.cos(thm) + math.cos(thn)) / 6.
        th, om = thn, omn
    return om, drop, reach, th


def cantilever(L, c, n=4000):
    """Heavy-elastica cantilever of overhang L [m] for bending length c [m].

    Returns dict(drop, reach, chord_deg, tip_deg, linear_drop) in metres / degrees.
    """
    lam = (L / c) ** 3
    # theta'(1) is monotone increasing in k = theta'(0); the linear solution has k = lam / 2.
    lo, hi = 0., max(lam, 1e-9)
    while _shoot(hi, lam, n)[0] < 0.:
        hi *= 2.
    for _ in range(200):
        mid = .5 * (lo + hi)
        if _shoot(mid, lam, n)[0] < 0.:
            lo = mid
        else:
            hi = mid
        if hi - lo < 1e-14 * max(1., hi):
            break
    k = .5 * (lo + hi)
    _, drop, reach, tip = _shoot(k, lam, n)
    return dict(drop=L * drop, reach=L * reach,
                chord_deg=math.degrees(math.atan2(drop, reach)),
                tip_deg=math.degrees(tip), linear_drop=L * lam / 8., root_curvature=k / L)


def profile(L, c, n=2000):
    """Sampled centreline (x, drop) of the elastica, n + 1 points, for shape comparisons."""
    lam = (L / c) ** 3
    k = cantilever(L, c, n)["root_curvature"] * L
    h = 1. / n
    th, om = 0., k
    xs, zs = [0.], [0.]
    x = z = 0.
    for i in range(n):
        t = i * h

        def f(t, th, om):
            return om, -lam * (1. - t) * math.cos(th)
        a1, b1 = f(t, th, om)
        a2, b2 = f(t + .5 * h, th + .5 * h * a1, om + .5 * h * b1)
        a3, b3 = f(t + .5 * h, th + .5 * h * a2, om + .5 * h * b2)
        a4, b4 = f(t + h, th + h * a3, om + h * b3)
        thn = th + h * (a1 + 2 * a2 + 2 * a3 + a4) / 6.
        thm = th + .5 * h * a1 + h * h * b1 / 8.
        x += h * (math.cos(th) + 4. * math.cos(thm) + math.cos(thn)) / 6.
        z += h * (math.sin(th) + 4. * math.sin(thm) + math.sin(thn)) / 6.
        om = om + h * (b1 + 2 * b2 + 2 * b3 + b4) / 6.
        th = thn
        xs.append(x)
        zs.append(z)
    return L * np.array(xs), L * np.array(zs)


def hinge_chain(L, c, pitch, clamp_half_weight=False, iters=200):
    """Reference for a 1D chain of rigid links with torsional hinges (the discrete analogue of
    an axis-aligned hinge mesh), solved to equilibrium by Newton iteration on link angles.

    Link i (i = 0..n-1) has length `pitch`, angle a_i below horizontal.  Hinge i joins link
    i-1 and link i (hinge 0 joins the horizontal clamp to link 0) with energy
    1/2 (B / pitch) (a_i - a_{i-1})^2.  Mass is lumped at the nodes like a lumped-mass mesh:
    node j (j = 1..n) carries w * pitch, the tip node half of that.
    Returns the tip drop [m].  Used to separate discretisation error from solver error.
    """
    n = int(round(L / pitch))
    w = 1.  # weight per unit area (scales out through c)
    B = w * c ** 3
    kh = np.full(n, B / pitch)
    if clamp_half_weight:
        kh[0] *= 2.
    m = np.full(n, w * pitch)
    m[-1] *= .5
    a = np.zeros(n)
    # potential V = sum_h 1/2 kh (a_i - a_{i-1})^2 - sum_j m_j * z_j,  z_j = pitch * sum_{i<j} sin(a_i)
    tail = np.cumsum(m[::-1])[::-1]          # weight outboard of link i (nodes i+1..n)
    for _ in range(iters):
        d = np.diff(np.concatenate(([0.], a)))
        g = np.zeros(n)
        g += kh * d
        g[:-1] -= kh[1:] * d[1:]
        g -= pitch * tail * np.cos(a)
        H = np.zeros((n, n))
        for i in range(n):
            H[i, i] += kh[i]
            if i + 1 < n:
                H[i, i] += kh[i + 1]
                H[i, i + 1] -= kh[i + 1]
                H[i + 1, i] -= kh[i + 1]
            H[i, i] += pitch * tail[i] * np.sin(a[i])
        step = np.linalg.solve(H, -g)
        s = 1.
        if np.abs(step).max() > .3:
            s = .3 / np.abs(step).max()
        a = a + s * step
        if np.abs(g).max() < 1e-13 * B / pitch:
            break
    return float(pitch * np.sin(a).sum())
