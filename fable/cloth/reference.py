"""Float64 static reference for the discrete cloth model (numpy + scipy, CPU).

Minimises exactly the energy the VBD configuration is meant to solve:

  membrane   stable Neo-Hookean per triangle, psi = mu/2 (I_c - 2) + (lam + mu)/2 (J - alpha)^2
  bending    hinges, 1/2 B w_e L_e theta_e^2 with w_e = 1 / h_e (x2 on clamp-line hinges)
  gravity    lumped vertex weights

with analytic gradients (checked against finite differences in the unit tests) and
L-BFGS followed by Newton-CG polishing.  It separates the error of the discretisation (mesh,
hinge model, clamp rule) from the error of a GPU solver run (float32, finite iterations):
`solve` gives what a perfectly converged solver would return on the same mesh.
Small problems only (a few thousand vertices).
"""
import numpy as np

from . import mesh as meshes


class Model:
    def __init__(self, mesh, fabric, fixed, clamp_fix=True, gravity=(0., 0., -9.81), bend_scale=1.):
        self.mesh, self.fabric = mesh, fabric
        self.mu, lam = fabric.lame
        self.ln = lam + self.mu
        self.alpha = 1. + self.mu / self.ln
        uv, t = mesh.uv, mesh.tris
        d = np.stack((uv[t[:, 1]] - uv[t[:, 0]], uv[t[:, 2]] - uv[t[:, 0]]), 2)
        self.dinv = np.linalg.inv(d)
        self.area = mesh.areas()
        self.fixed = np.zeros(mesh.n, bool)
        self.fixed[np.asarray(fixed, int)] = True
        e = meshes.edge_table(t)
        self.e = e[(e[:, 0] >= 0) & (e[:, 1] >= 0)]
        flat = np.concatenate((uv, np.zeros((mesh.n, 1))), 1)
        w = meshes.hinge_weights(flat, self.e)
        if clamp_fix:
            held = self.fixed
            line = held[self.e[:, 2]] & held[self.e[:, 3]] & (held[self.e[:, 0]] ^ held[self.e[:, 1]])
            w = np.where(line, 2. * w, w)
        L = np.linalg.norm(flat[self.e[:, 3]] - flat[self.e[:, 2]], axis=1)
        self.k = fabric.B * bend_scale * w * L
        self.weight = fabric.rho * mesh.lumped_area()[:, None] * np.asarray(gravity, float)

    def energy(self, x, parts=False):
        t = self.mesh.tris
        D = np.stack((x[t[:, 1]] - x[t[:, 0]], x[t[:, 2]] - x[t[:, 0]]), 2)     # (m, 3, 2)
        F = D @ self.dinv
        f0, f1 = F[:, :, 0], F[:, :, 1]
        nrm = np.cross(f0, f1)
        J = np.linalg.norm(nrm, axis=1)
        Ic = (F * F).sum((1, 2))
        psi = .5 * self.mu * (Ic - 2.) + .5 * self.ln * (J - self.alpha) ** 2
        # the rest state has psi = 1/2 ln (1 - alpha)^2; subtract it so the rest energy is zero
        psi = psi - .5 * self.ln * (1. - self.alpha) ** 2
        n = nrm / J[:, None]
        s = self.ln * (J - self.alpha)
        P = self.mu * F + s[:, None, None] * np.stack((np.cross(f1, n), np.cross(n, f0)), 2)
        H = (P @ np.swapaxes(self.dinv, 1, 2)) * self.area[:, None, None]       # dE/dD, (m, 3, 2)
        g = np.zeros_like(x)
        np.add.at(g, t[:, 1], H[:, :, 0])
        np.add.at(g, t[:, 2], H[:, :, 1])
        np.add.at(g, t[:, 0], -H[:, :, 0] - H[:, :, 1])
        e_m = float((psi * self.area).sum())
        # hinges
        e = self.e
        x0, x1, x2, x3 = (x[e[:, k]] for k in range(4))
        n1 = np.cross(x2 - x0, x3 - x0)
        n2 = np.cross(x3 - x1, x2 - x1)
        ed = x3 - x2
        l = np.linalg.norm(ed, axis=1)
        a1, a2 = (n1 * n1).sum(1), (n2 * n2).sum(1)
        eh = ed / l[:, None]
        n1h, n2h = n1 / np.sqrt(a1)[:, None], n2 / np.sqrt(a2)[:, None]
        th = np.arctan2((np.cross(n1h, n2h) * eh).sum(1), (n1h * n2h).sum(1))
        e_b = float(.5 * (self.k * th ** 2).sum())
        c = (self.k * th)[:, None]
        g0 = -(l / a1)[:, None] * n1
        g1 = -(l / a2)[:, None] * n2
        d02 = ((x0 - x2) * ed).sum(1) / l
        d12 = ((x1 - x2) * ed).sum(1) / l
        g3 = (d02 / a1)[:, None] * n1 + (d12 / a2)[:, None] * n2
        g2 = -(g0 + g1 + g3)
        for idx, gg in ((0, g0), (1, g1), (2, g2), (3, g3)):
            np.add.at(g, e[:, idx], c * gg)
        e_g = float(-(self.weight * x).sum())
        g -= self.weight
        g[self.fixed] = 0.
        if parts:
            return e_m, e_b, e_g
        return e_m + e_b + e_g, g

    def solve(self, x0, tol=1e-10, maxiter=200000, verbose=False):
        from scipy.optimize import minimize
        free = ~self.fixed
        x = np.array(x0, float)
        scale = self.fabric.rho * 9.81 * self.area.sum() * .01      # ~ weight times 1 cm

        def fun(q):
            y = x.copy()
            y[free] = q.reshape(-1, 3)
            e, g = self.energy(y)
            return e / scale, g[free].ravel() / scale

        q = x[free].ravel()
        r = minimize(fun, q, jac=True, method="L-BFGS-B",
                     options=dict(maxiter=maxiter, maxfun=4 * maxiter, ftol=1e-16, gtol=tol, maxcor=40))
        q = r.x

        def hessp(q, p):
            eps = 1e-7 * max(1., np.abs(q).max()) / max(np.abs(p).max(), 1e-30)
            return (fun(q + eps * p)[1] - fun(q - eps * p)[1]) / (2. * eps)
        try:
            r2 = minimize(fun, q, jac=True, hessp=hessp, method="Newton-CG",
                          options=dict(xtol=1e-13, maxiter=200))
            if fun(r2.x)[0] <= fun(q)[0] + 1e-14:
                q = r2.x
        except Exception:
            pass
        x[free] = q.reshape(-1, 3)
        e, g = self.energy(x)
        if verbose:
            print("reference solve: iterations", r.nit, "max |grad| / weight",
                  np.abs(g).max() / np.abs(self.weight[free]).max())
        self.residual = float(np.abs(g).max() / np.abs(self.weight[free]).max())
        return x


def cantilever(kind, L, pitch, fabric, width=.02, clamp=.01, clamp_fix=True, **kw):
    """Converged tip drop [m] of the discrete model for one strip (same mesh as bench.strip)."""
    from .bench import strip
    m, fixed, tip, L_act = strip(kind, L, width, pitch, clamp, 0.)
    model = Model(m, fabric, fixed, clamp_fix=clamp_fix, **kw)
    x0 = m.xyz()
    # start from a gently drooped shape to leave the flat saddle quickly
    x0[:, 2] -= .2 * np.maximum(x0[:, 0], 0.) ** 2 / max(L_act, 1e-9)
    x = model.solve(x0)
    return dict(drop=float(-x[tip, 2].mean()), L=L_act, residual=model.residual, vertices=m.n,
                peak_strain=float(np.abs(meshes.strain(x, m)).max()), x=x, mesh=m)


def release(kind, L, pitch, fabric, t_end=.3, dt=None, width=.02, clamp=.01, every=1.0e-3):
    """Undamped release of a flat horizontal cantilever, explicit velocity Verlet in float64 (the
    time step is far below the membrane CFL limit, so this is the reference for release timing).
    Returns dict(t, drop) sampled every `every` seconds plus t90 against the elastica drop."""
    from .bench import strip
    from . import elastica
    m, fixed, tip, L_act = strip(kind, L, width, pitch, clamp, 0.)
    model = Model(m, fabric, fixed)
    mass = fabric.rho * m.lumped_area()[:, None]
    e = meshes.edge_table(m.tris)
    flat = m.xyz()
    lmin = np.linalg.norm(flat[e[:, 3]] - flat[e[:, 2]], axis=1).min()
    c = np.sqrt(fabric.Y / (1. - fabric.nu ** 2) / fabric.rho)
    dt = .1 * lmin / c if dt is None else dt
    x, v = flat.copy(), np.zeros_like(flat)
    _, g = model.energy(x)
    a = -g / mass
    n = int(round(t_end / dt))
    stride = max(1, int(round(every / dt)))
    ts, drops = [0.], [0.]
    for k in range(1, n + 1):
        v += .5 * dt * a
        x += dt * v
        _, g = model.energy(x)
        a = -g / mass
        v += .5 * dt * a
        if k % stride == 0:
            ts.append(k * dt)
            drops.append(float(-x[tip, 2].mean()))
    ts, drops = np.array(ts), np.array(drops)
    ref = elastica.cantilever(L_act, fabric.bend_length)["drop"]
    hit = np.nonzero(drops >= .9 * ref)[0]
    t90 = float("nan")
    if len(hit) and hit[0] > 0:
        i = hit[0]
        t90 = float(ts[i - 1] + (ts[i] - ts[i - 1]) * (.9 * ref - drops[i - 1]) / (drops[i] - drops[i - 1]))
    return dict(t=ts, drop=drops, t90=t90, ref=ref, dt=dt, steps=n, peak=float(drops.max()),
                strain=float(np.abs(meshes.strain(x, m)).max()))
