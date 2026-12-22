"""Warp kernels (float64) of the incremental-potential Newton cloth solver `fable.cloth.ipn`.

Imported lazily by `ipn.Solver` so that the package still imports without Warp.  Everything is
double precision: round 1 found that float32 states stop converging near 40 kHz and that a
condition number of 1e5 leaves no digits for a float32 linear solve.

Energies per time step (the incremental potential, see ipn.py for the derivations):

  inertia   m / (2 dt^2) |x - xt|^2          xt = xn + dt v   (xt = xn in the quasi-static mode)
  drag      m c / 2 |x - xn|^2               c = rate / dt    (mass-proportional, optional)
  load      -(m g + f_ext) . x
  membrane  A (1/2 C11 Euu^2 + 1/2 C22 Evv^2 + C12 Euu Evv + 2 G Euv^2), Green strain (StVK,
            orthotropic in the material axes u, v)
  bending   1/2 k theta^2 per hinge (k = B L_e / h_e, doubled on clamp lines)
  shapes    K A_i dhat B(d / dhat),  B(s) = -(s - 1)^2 ln s  (s < 1), d = signed distance of the
            vertex to an analytic rigid shape (plane, rounded table edge, rounded box)
  pairs     K w dhat B(d / dhat) for vertex-triangle and edge-edge pairs of the cloth itself
  friction  mu lam f0(|u|) with lagged normal force lam and lagged contact frame (IPC form)

Hessians are positive semi-definite by construction: Gauss-Newton for hinges, distances and
friction frames, the membrane geometric term with the stress clamped to its tensile part.
"""
import warp as wp

F = wp.float64
V3 = wp.vec3d
V4 = wp.vec4d
M3 = wp.mat33d
M32 = wp.types.matrix(shape=(3, 2), dtype=wp.float64)
M43 = wp.types.matrix(shape=(4, 3), dtype=wp.float64)
RED = wp.constant(32)


# --------------------------------------------------------------------------- scalar helpers


@wp.func
def bar0(s: F):
    if s >= F(1.):
        return F(0.)
    return -(s - F(1.)) * (s - F(1.)) * wp.log(s)


@wp.func
def bar1(s: F):
    if s >= F(1.):
        return F(0.)
    return -F(2.) * (s - F(1.)) * wp.log(s) - (s - F(1.)) * (s - F(1.)) / s


@wp.func
def bar2(s: F):
    if s >= F(1.):
        return F(0.)
    return -F(2.) * wp.log(s) - F(4.) * (s - F(1.)) / s + (s - F(1.)) * (s - F(1.)) / (s * s)


@wp.func
def fr0(y: F, e: F):
    if y >= e:
        return y
    return -y * y * y / (F(3.) * e * e) + y * y / e + e / F(3.)


@wp.func
def fr1y(y: F, e: F):
    """f1(y) / y"""
    if y >= e:
        return F(1.) / y
    return F(2.) / e - y / (e * e)


@wp.func
def fr2(y: F, e: F):
    """f1'(y)"""
    if y >= e:
        return F(0.)
    return F(2.) / e - F(2.) * y / (e * e)


@wp.func
def friction_matrix(u: V3, n: V3, mulam: F, e: F):
    """Positive semi-definite Hessian of mu lam f0(|u|), u in the plane normal to n."""
    P = wp.identity(n=3, dtype=F) - wp.outer(n, n)
    y = wp.length(u)
    if y < F(1e-14):
        return P * (mulam * F(2.) / e)
    uh = u / y
    uu = wp.outer(uh, uh)
    return (P - uu) * (mulam * fr1y(y, e)) + uu * (mulam * fr2(y, e))


# --------------------------------------------------------------------------- geometry


@wp.func
def pt_bary(p: V3, a: V3, b: V3, c: V3):
    """Barycentric coordinates of the point of triangle abc closest to p (Ericson 5.1.5)."""
    ab = b - a
    ac = c - a
    ap = p - a
    d1 = wp.dot(ab, ap)
    d2 = wp.dot(ac, ap)
    if d1 <= F(0.) and d2 <= F(0.):
        return V3(F(1.), F(0.), F(0.))
    bp = p - b
    d3 = wp.dot(ab, bp)
    d4 = wp.dot(ac, bp)
    if d3 >= F(0.) and d4 <= d3:
        return V3(F(0.), F(1.), F(0.))
    vc = d1 * d4 - d3 * d2
    if vc <= F(0.) and d1 >= F(0.) and d3 <= F(0.):
        v = d1 / (d1 - d3)
        return V3(F(1.) - v, v, F(0.))
    cp = p - c
    d5 = wp.dot(ab, cp)
    d6 = wp.dot(ac, cp)
    if d6 >= F(0.) and d5 <= d6:
        return V3(F(0.), F(0.), F(1.))
    vb = d5 * d2 - d1 * d6
    if vb <= F(0.) and d2 >= F(0.) and d6 <= F(0.):
        w = d2 / (d2 - d6)
        return V3(F(1.) - w, F(0.), w)
    va = d3 * d6 - d5 * d4
    if va <= F(0.) and (d4 - d3) >= F(0.) and (d5 - d6) >= F(0.):
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return V3(F(0.), F(1.) - w, w)
    den = F(1.) / (va + vb + vc)
    v = vb * den
    w = vc * den
    return V3(F(1.) - v - w, v, w)


@wp.func
def ee_st(p1: V3, q1: V3, p2: V3, q2: V3):
    """Parameters (s, t) of the closest points of segments p1q1 and p2q2 (Ericson 5.1.9)."""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = wp.dot(d1, d1)
    e = wp.dot(d2, d2)
    f = wp.dot(d2, r)
    s = F(0.)
    t = F(0.)
    tiny = F(1e-30)
    if a <= tiny and e <= tiny:
        return wp.vec2d(s, t)
    if a <= tiny:
        t = wp.clamp(f / e, F(0.), F(1.))
    else:
        c = wp.dot(d1, r)
        if e <= tiny:
            s = wp.clamp(-c / a, F(0.), F(1.))
        else:
            b = wp.dot(d1, d2)
            den = a * e - b * b
            if den > F(1e-12) * a * e:
                s = wp.clamp((b * f - c * e) / den, F(0.), F(1.))
            t = (b * s + f) / e
            if t < F(0.):
                t = F(0.)
                s = wp.clamp(-c / a, F(0.), F(1.))
            elif t > F(1.):
                t = F(1.)
                s = wp.clamp((b - c) / a, F(0.), F(1.))
    return wp.vec2d(s, t)


@wp.func
def pair_weights(ptype: int, x0: V3, x1: V3, x2: V3, x3: V3):
    """Signed weights w with  closest-point difference = sum_j w_j x_j.
    ptype 0: vertex x0 against triangle x1 x2 x3.  ptype 1: edge x0 x1 against edge x2 x3."""
    if ptype == 0:
        b = pt_bary(x0, x1, x2, x3)
        return V4(F(1.), -b[0], -b[1], -b[2])
    st = ee_st(x0, x1, x2, x3)
    return V4(F(1.) - st[0], st[0], st[1] - F(1.), -st[1])


@wp.func
def pair_dist(ptype: int, x0: V3, x1: V3, x2: V3, x3: V3):
    w = pair_weights(ptype, x0, x1, x2, x3)
    return wp.length(x0 * w[0] + x1 * w[1] + x2 * w[2] + x3 * w[3])


@wp.func
def shape_sdf(t: int, p: V3, R: M3, he: V3, r: F, x: V3):
    """Signed distance and outward unit normal (world frame) of an analytic rigid shape.
    t = 0  half-space, solid below the local plane z = 0
    t = 1  table edge: solid where local x <= 0 and z <= 0, edge rounded with radius r
    t = 2  box with half extents he, corners rounded with radius r"""
    q = wp.transpose(R) * (x - p)
    d = F(0.)
    g = V3(F(0.), F(0.), F(1.))
    if t == 0:
        d = q[2]
    elif t == 1:
        a = q[0] + r
        b = q[2] + r
        if a > F(0.) and b > F(0.):
            ln = wp.sqrt(a * a + b * b)
            d = ln - r
            g = V3(a / ln, F(0.), b / ln)
        elif b >= a:
            d = b - r
        else:
            d = a - r
            g = V3(F(1.), F(0.), F(0.))
    else:
        av = V3(wp.abs(q[0]) - he[0] + r, wp.abs(q[1]) - he[1] + r, wp.abs(q[2]) - he[2] + r)
        mv = V3(wp.max(av[0], F(0.)), wp.max(av[1], F(0.)), wp.max(av[2], F(0.)))
        lm = wp.length(mv)
        if lm > F(0.):
            d = lm - r
            g = V3(wp.sign(q[0]) * mv[0] / lm, wp.sign(q[1]) * mv[1] / lm, wp.sign(q[2]) * mv[2] / lm)
        else:
            kk = 0
            if av[1] > av[kk]:
                kk = 1
            if av[2] > av[kk]:
                kk = 2
            d = av[kk] - r
            sg = F(1.)
            if q[kk] < F(0.):
                sg = -F(1.)
            if kk == 0:
                g = V3(sg, F(0.), F(0.))
            elif kk == 1:
                g = V3(F(0.), sg, F(0.))
            else:
                g = V3(F(0.), F(0.), sg)
    return d, R * g


@wp.func
def shape_shift(p: V3, R: M3, pp: V3, Rp: M3, x: V3):
    """Displacement of the shape's material point at x when the shape moves from (pp, Rp) to (p, R)."""
    return p + R * (wp.transpose(Rp) * (x - pp)) - x


# --------------------------------------------------------------------------- elastic assembly


@wp.func
def tri_strain(x0: V3, x1: V3, x2: V3, D: wp.mat22d):
    d1 = x1 - x0
    d2 = x2 - x0
    fu = d1 * D[0, 0] + d2 * D[1, 0]
    fv = d1 * D[0, 1] + d2 * D[1, 1]
    return fu, fv


@wp.kernel
def tri_assemble(x: wp.array(dtype=V3), tri: wp.array(dtype=wp.vec3i), dinv: wp.array(dtype=wp.mat22d),
                 area: wp.array(dtype=F), cmat: wp.array(dtype=V4), slot: wp.array2d(dtype=int),
                 grad: wp.array(dtype=V3), vals: wp.array(dtype=M3)):
    e = wp.tid()
    D = dinv[e]
    fu, fv = tri_strain(x[tri[e][0]], x[tri[e][1]], x[tri[e][2]], D)
    c11 = cmat[e][0]
    c22 = cmat[e][1]
    c12 = cmat[e][2]
    gs = cmat[e][3]
    euu = F(.5) * (wp.dot(fu, fu) - F(1.))
    evv = F(.5) * (wp.dot(fv, fv) - F(1.))
    euv = F(.5) * wp.dot(fu, fv)
    suu = c11 * euu + c12 * evv
    svv = c22 * evv + c12 * euu
    suv = F(2.) * gs * euv
    G = M32(-D[0, 0] - D[1, 0], -D[0, 1] - D[1, 1], D[0, 0], D[0, 1], D[1, 0], D[1, 1])
    A = area[e]
    pu = suu * fu + suv * fv
    pv = svv * fv + suv * fu
    # tensile part of the second Piola-Kirchhoff stress for the geometric stiffness
    mean = F(.5) * (suu + svv)
    rad = wp.sqrt(F(.25) * (suu - svv) * (suu - svv) + suv * suv)
    l1 = mean + rad
    l2 = mean - rad
    tuu = suu
    tvv = svv
    tuv = suv
    if l1 <= F(0.):
        tuu = F(0.)
        tvv = F(0.)
        tuv = F(0.)
    elif l2 < F(0.):
        k = l1 / (l1 - l2)
        tuu = k * (suu - l2)
        tvv = k * (svv - l2)
        tuv = k * suv
    I = wp.identity(n=3, dtype=F)
    for a in range(3):
        ia = tri[e][a]
        wp.atomic_add(grad, ia, A * (G[a, 0] * pu + G[a, 1] * pv))
        pua = G[a, 0] * fu
        pva = G[a, 1] * fv
        qa = G[a, 0] * fv + G[a, 1] * fu
        for b in range(3):
            pub = G[b, 0] * fu
            pvb = G[b, 1] * fv
            qb = G[b, 0] * fv + G[b, 1] * fu
            geo = tuu * G[a, 0] * G[b, 0] + tvv * G[a, 1] * G[b, 1] + tuv * (G[a, 0] * G[b, 1] + G[a, 1] * G[b, 0])
            H = (wp.outer(pua, pub) * c11 + wp.outer(pva, pvb) * c22
                 + (wp.outer(pua, pvb) + wp.outer(pva, pub)) * c12 + wp.outer(qa, qb) * gs + I * geo)
            wp.atomic_add(vals, slot[e, a * 3 + b], H * A)


@wp.kernel
def tri_energy(x: wp.array(dtype=V3), tri: wp.array(dtype=wp.vec3i), dinv: wp.array(dtype=wp.mat22d),
               area: wp.array(dtype=F), cmat: wp.array(dtype=V4), k: int, en: wp.array(dtype=F)):
    e = wp.tid()
    fu, fv = tri_strain(x[tri[e][0]], x[tri[e][1]], x[tri[e][2]], dinv[e])
    euu = F(.5) * (wp.dot(fu, fu) - F(1.))
    evv = F(.5) * (wp.dot(fv, fv) - F(1.))
    euv = F(.5) * wp.dot(fu, fv)
    c = cmat[e]
    psi = F(.5) * c[0] * euu * euu + F(.5) * c[1] * evv * evv + c[2] * euu * evv + F(2.) * c[3] * euv * euv
    wp.atomic_add(en, k, psi * area[e])


@wp.func
def hinge_angle(x0: V3, x1: V3, x2: V3, x3: V3):
    """Dihedral angle and its gradients (rows of a 4 x 3 matrix); ok = 0 for degenerate triangles."""
    n1 = wp.cross(x2 - x0, x3 - x0)
    n2 = wp.cross(x3 - x1, x2 - x1)
    ed = x3 - x2
    a1 = wp.dot(n1, n1)
    a2 = wp.dot(n2, n2)
    l2 = wp.dot(ed, ed)
    th = F(0.)
    G = M43()
    ok = 0
    if a1 > F(1e-30) and a2 > F(1e-30) and l2 > F(1e-30):
        ok = 1
        l = wp.sqrt(l2)
        eh = ed / l
        n1h = n1 / wp.sqrt(a1)
        n2h = n2 / wp.sqrt(a2)
        th = wp.atan2(wp.dot(wp.cross(n1h, n2h), eh), wp.dot(n1h, n2h))
        g0 = -(l / a1) * n1
        g1 = -(l / a2) * n2
        d02 = wp.dot(x0 - x2, ed) / l
        d12 = wp.dot(x1 - x2, ed) / l
        g3 = (d02 / a1) * n1 + (d12 / a2) * n2
        g2 = -(g0 + g1 + g3)
        G = M43(g0[0], g0[1], g0[2], g1[0], g1[1], g1[2], g2[0], g2[1], g2[2], g3[0], g3[1], g3[2])
    return th, G, ok


@wp.kernel
def hinge_assemble(x: wp.array(dtype=V3), hin: wp.array(dtype=wp.vec4i), hk: wp.array(dtype=F),
                   slot: wp.array2d(dtype=int), grad: wp.array(dtype=V3), vals: wp.array(dtype=M3)):
    e = wp.tid()
    q = hin[e]
    th, G, ok = hinge_angle(x[q[0]], x[q[1]], x[q[2]], x[q[3]])
    if ok == 0:
        return
    k = hk[e]
    for a in range(4):
        wp.atomic_add(grad, q[a], G[a] * (k * th))
        for b in range(4):
            wp.atomic_add(vals, slot[e, a * 4 + b], wp.outer(G[a], G[b]) * k)


@wp.kernel
def hinge_energy(x: wp.array(dtype=V3), hin: wp.array(dtype=wp.vec4i), hk: wp.array(dtype=F), k: int,
                 en: wp.array(dtype=F)):
    e = wp.tid()
    q = hin[e]
    th, G, ok = hinge_angle(x[q[0]], x[q[1]], x[q[2]], x[q[3]])
    wp.atomic_add(en, k, F(.5) * hk[e] * th * th)


# --------------------------------------------------------------------------- vertices and rigid shapes


@wp.kernel
def vert_assemble(x: wp.array(dtype=V3), xn: wp.array(dtype=V3), xt: wp.array(dtype=V3),
                  mass: wp.array(dtype=F), kin: wp.array(dtype=int), fext: wp.array(dtype=V3),
                  va: wp.array(dtype=F), inv_dt2: F, drag_c: F, grav: V3, nsh: int,
                  sh_type: wp.array(dtype=int), sh_p: wp.array(dtype=V3), sh_R: wp.array(dtype=M3),
                  sh_he: wp.array(dtype=V3), sh_r: wp.array(dtype=F), sh_pp: wp.array(dtype=V3),
                  sh_Rp: wp.array(dtype=M3), sh_par: wp.array(dtype=V4), eps_u: F, relag: int,
                  grad: wp.array(dtype=V3), Hd: wp.array(dtype=M3), sh_lam: wp.array2d(dtype=F),
                  sh_n: wp.array2d(dtype=V3), sh_f: wp.array2d(dtype=F)):
    """Inertia, drag, loads and rigid-shape contact of one vertex.  sh_f receives the current
    normal force; (sh_lam, sh_n) are the lagged normal force and normal used by friction and
    are refreshed only when relag != 0."""
    i = wp.tid()
    I = wp.identity(n=3, dtype=F)
    g = grad[i]
    H = M3()
    if kin[i] == 0:
        m = mass[i]
        g += (x[i] - xt[i]) * (m * inv_dt2) + (x[i] - xn[i]) * (m * drag_c) - grav * m - fext[i]
        H += I * (m * inv_dt2 + m * drag_c)
    for s in range(nsh):
        d, n = shape_sdf(sh_type[s], sh_p[s], sh_R[s], sh_he[s], sh_r[s], x[i])
        dh = sh_par[s][1]
        lamc = F(0.)
        if d < dh:
            sc = wp.max(d / dh, F(1e-9))
            KA = sh_par[s][2] * va[i]
            lamc = -KA * bar1(sc)
            g -= n * lamc
            H += wp.outer(n, n) * (KA * bar2(sc) / dh)
        sh_f[i, s] = lamc
        if relag != 0:
            sh_lam[i, s] = lamc
            sh_n[i, s] = n
        lam = sh_lam[i, s]
        mu = sh_par[s][0]
        if lam > F(0.) and mu > F(0.):
            nn = sh_n[i, s]
            rel = x[i] - xn[i] - shape_shift(sh_p[s], sh_R[s], sh_pp[s], sh_Rp[s], xn[i])
            u = rel - nn * wp.dot(rel, nn)
            g += u * (mu * lam * fr1y(wp.length(u), eps_u))
            H += friction_matrix(u, nn, mu * lam, eps_u)
    grad[i] = g
    Hd[i] = H


@wp.kernel
def vert_energy(x: wp.array(dtype=V3), xn: wp.array(dtype=V3), xt: wp.array(dtype=V3),
                mass: wp.array(dtype=F), kin: wp.array(dtype=int), fext: wp.array(dtype=V3),
                va: wp.array(dtype=F), inv_dt2: F, drag_c: F, grav: V3, nsh: int,
                sh_type: wp.array(dtype=int), sh_p: wp.array(dtype=V3), sh_R: wp.array(dtype=M3),
                sh_he: wp.array(dtype=V3), sh_r: wp.array(dtype=F), sh_pp: wp.array(dtype=V3),
                sh_Rp: wp.array(dtype=M3), sh_par: wp.array(dtype=V4), eps_u: F,
                sh_lam: wp.array2d(dtype=F), sh_n: wp.array2d(dtype=V3), k: int, en: wp.array(dtype=F)):
    i = wp.tid()
    e = F(0.)
    c = F(0.)
    if kin[i] == 0:
        m = mass[i]
        a = x[i] - xt[i]
        b = x[i] - xn[i]
        e = F(.5) * m * inv_dt2 * wp.dot(a, a) + F(.5) * m * drag_c * wp.dot(b, b) - wp.dot(grav * m + fext[i], x[i])
    for s in range(nsh):
        d, n = shape_sdf(sh_type[s], sh_p[s], sh_R[s], sh_he[s], sh_r[s], x[i])
        dh = sh_par[s][1]
        if d < dh:
            c += sh_par[s][2] * va[i] * dh * bar0(wp.max(d / dh, F(1e-9)))
        lam = sh_lam[i, s]
        mu = sh_par[s][0]
        if lam > F(0.) and mu > F(0.):
            nn = sh_n[i, s]
            rel = x[i] - xn[i] - shape_shift(sh_p[s], sh_R[s], sh_pp[s], sh_Rp[s], xn[i])
            u = rel - nn * wp.dot(rel, nn)
            c += mu * lam * fr0(wp.length(u), eps_u)
    wp.atomic_add(en, k, e)
    if c != F(0.):
        wp.atomic_add(en, k + 1, c)


@wp.kernel
def shape_ccd(x: wp.array(dtype=V3), dx: wp.array(dtype=V3), nsh: int, sh_type: wp.array(dtype=int),
              sh_p: wp.array(dtype=V3), sh_R: wp.array(dtype=M3), sh_he: wp.array(dtype=V3),
              sh_r: wp.array(dtype=F), sh_pt: wp.array(dtype=V3), sh_Rt: wp.array(dtype=M3),
              keep: F, tmin: wp.array(dtype=F)):
    """Conservative advancement of every vertex against every shape: the largest t <= 1 such
    that the signed distance stays above `keep` times its starting value.  The shape may move
    to (sh_pt, sh_Rt) during the same step (its motion at the vertex is subtracted)."""
    i = wp.tid()
    best = F(1.)
    for s in range(nsh):
        rel = dx[i] - shape_shift(sh_pt[s], sh_Rt[s], sh_p[s], sh_R[s], x[i])
        l = wp.length(rel)
        if l < F(1e-15):
            continue
        d0, n0 = shape_sdf(sh_type[s], sh_p[s], sh_R[s], sh_he[s], sh_r[s], x[i])
        if d0 >= l + F(1e-12):
            continue
        if d0 <= F(0.):
            # already inside (should not happen): only allow motion that does not go deeper
            if wp.dot(rel, n0) < F(0.):
                best = F(0.)
            continue
        floor = keep * d0
        t = F(0.)
        d = d0
        for it in range(48):
            t = t + (d - floor) / l
            if t >= F(1.):
                t = F(1.)
                break
            d, n0 = shape_sdf(sh_type[s], sh_p[s], sh_R[s], sh_he[s], sh_r[s], x[i] + rel * t)
            if d - floor < F(1e-3) * d0:
                break
        best = wp.min(best, t)
    if best < F(1.):
        wp.atomic_min(tmin, 0, best)


# --------------------------------------------------------------------------- self contact


@wp.kernel
def bounds_tri(x: wp.array(dtype=V3), tri: wp.array(dtype=wp.vec3i), lo: wp.array(dtype=wp.vec3),
               hi: wp.array(dtype=wp.vec3)):
    e = wp.tid()
    a = x[tri[e][0]]
    b = x[tri[e][1]]
    c = x[tri[e][2]]
    mn = wp.min(wp.min(a, b), c)
    mx = wp.max(wp.max(a, b), c)
    pad = wp.float32(2e-5)
    lo[e] = wp.vec3(wp.float32(mn[0]) - pad, wp.float32(mn[1]) - pad, wp.float32(mn[2]) - pad)
    hi[e] = wp.vec3(wp.float32(mx[0]) + pad, wp.float32(mx[1]) + pad, wp.float32(mx[2]) + pad)


@wp.kernel
def bounds_edge(x: wp.array(dtype=V3), edge: wp.array(dtype=wp.vec2i), lo: wp.array(dtype=wp.vec3),
                hi: wp.array(dtype=wp.vec3)):
    e = wp.tid()
    a = x[edge[e][0]]
    b = x[edge[e][1]]
    mn = wp.min(a, b)
    mx = wp.max(a, b)
    pad = wp.float32(2e-5)
    lo[e] = wp.vec3(wp.float32(mn[0]) - pad, wp.float32(mn[1]) - pad, wp.float32(mn[2]) - pad)
    hi[e] = wp.vec3(wp.float32(mx[0]) + pad, wp.float32(mx[1]) + pad, wp.float32(mx[2]) + pad)


@wp.kernel
def detect_vt(x: wp.array(dtype=V3), tri: wp.array(dtype=wp.vec3i), kin: wp.array(dtype=int),
              bvh: wp.uint64, radius: F, cap: int, count: wp.array(dtype=int),
              ptype: wp.array(dtype=int), pidx: wp.array(dtype=wp.vec4i)):
    i = wp.tid()
    p = x[i]
    r = wp.float32(radius)
    c = wp.vec3(wp.float32(p[0]), wp.float32(p[1]), wp.float32(p[2]))
    query = wp.bvh_query_aabb(bvh, c - wp.vec3(r, r, r), c + wp.vec3(r, r, r))
    t = int(0)
    while wp.bvh_query_next(query, t):
        q = tri[t]
        if q[0] == i or q[1] == i or q[2] == i:
            continue
        if kin[i] != 0 and kin[q[0]] != 0 and kin[q[1]] != 0 and kin[q[2]] != 0:
            continue
        if pair_dist(0, p, x[q[0]], x[q[1]], x[q[2]]) < radius:
            k = wp.atomic_add(count, 0, 1)
            if k < cap:
                ptype[k] = 0
                pidx[k] = wp.vec4i(i, q[0], q[1], q[2])


@wp.kernel
def detect_ee(x: wp.array(dtype=V3), edge: wp.array(dtype=wp.vec2i), kin: wp.array(dtype=int),
              bvh: wp.uint64, radius: F, cap: int, count: wp.array(dtype=int),
              ptype: wp.array(dtype=int), pidx: wp.array(dtype=wp.vec4i)):
    e = wp.tid()
    i0 = edge[e][0]
    i1 = edge[e][1]
    a = x[i0]
    b = x[i1]
    mn = wp.min(a, b)
    mx = wp.max(a, b)
    r = wp.float32(radius)
    lo = wp.vec3(wp.float32(mn[0]) - r, wp.float32(mn[1]) - r, wp.float32(mn[2]) - r)
    hi = wp.vec3(wp.float32(mx[0]) + r, wp.float32(mx[1]) + r, wp.float32(mx[2]) + r)
    query = wp.bvh_query_aabb(bvh, lo, hi)
    f = int(0)
    while wp.bvh_query_next(query, f):
        if f <= e:
            continue
        j0 = edge[f][0]
        j1 = edge[f][1]
        if j0 == i0 or j0 == i1 or j1 == i0 or j1 == i1:
            continue
        if kin[i0] != 0 and kin[i1] != 0 and kin[j0] != 0 and kin[j1] != 0:
            continue
        if pair_dist(1, a, b, x[j0], x[j1]) < radius:
            k = wp.atomic_add(count, 0, 1)
            if k < cap:
                ptype[k] = 1
                pidx[k] = wp.vec4i(i0, i1, j0, j1)


@wp.func
def pair_area(ptype: int, q: wp.vec4i, va: wp.array(dtype=F), w_vt: F, w_ee: F):
    """Area weight of a pair: w_vt times the vertex area for vertex-triangle pairs, w_ee times
    the mean end-point vertex area of the two edges for edge-edge pairs."""
    if ptype == 0:
        return w_vt * va[q[0]]
    return w_ee * F(.25) * (va[q[0]] + va[q[1]] + va[q[2]] + va[q[3]])


@wp.kernel
def pair_assemble(x: wp.array(dtype=V3), xn: wp.array(dtype=V3), kin: wp.array(dtype=int),
                  va: wp.array(dtype=F), ptype: wp.array(dtype=int), pidx: wp.array(dtype=wp.vec4i),
                  dhat: F, K: F, mu: F, eps_u: F, w_vt: F, w_ee: F, acap: int, relag: int,
                  grad: wp.array(dtype=V3), Hq: wp.array(dtype=M3), pw: wp.array(dtype=V4),
                  pH: wp.array(dtype=M3), pwf: wp.array(dtype=V4), pnf: wp.array(dtype=V3),
                  plam: wp.array(dtype=F), pHf: wp.array(dtype=M3),
                  nact: wp.array(dtype=int), act: wp.array(dtype=int), dmin: wp.array(dtype=F)):
    """Barrier (current closest points pw, matrix pH) and friction (lagged weights pwf, normal
    pnf, normal force plam, matrix pHf; refreshed when relag != 0) of one candidate pair."""
    c = wp.tid()
    q = pidx[c]
    t = ptype[c]
    w = pair_weights(t, x[q[0]], x[q[1]], x[q[2]], x[q[3]])
    diff = x[q[0]] * w[0] + x[q[1]] * w[1] + x[q[2]] * w[2] + x[q[3]] * w[3]
    d = wp.length(diff)
    wp.atomic_min(dmin, 0, d)
    pw[c] = w
    lamc = F(0.)
    n = V3()
    on = 0
    if d < dhat and d > F(1e-12):
        on = 1
        n = diff / d
        sc = d / dhat
        KA = K * pair_area(t, q, va, w_vt, w_ee)
        lamc = -KA * bar1(sc)
        H = wp.outer(n, n) * (KA * bar2(sc) / dhat)
        pH[c] = H
        for j in range(4):
            wp.atomic_add(grad, q[j], n * (-lamc * w[j]))
            wp.atomic_add(Hq, q[j], H * (w[j] * w[j]))
    else:
        pH[c] = M3()
    if relag != 0:
        plam[c] = lamc
        pnf[c] = n
        pwf[c] = w
    lam = plam[c]
    if lam > F(0.) and mu > F(0.):
        on = 1
        wf = pwf[c]
        nf = pnf[c]
        rel = ((x[q[0]] - xn[q[0]]) * wf[0] + (x[q[1]] - xn[q[1]]) * wf[1]
               + (x[q[2]] - xn[q[2]]) * wf[2] + (x[q[3]] - xn[q[3]]) * wf[3])
        u = rel - nf * wp.dot(rel, nf)
        gf = u * (mu * lam * fr1y(wp.length(u), eps_u))
        Hf = friction_matrix(u, nf, mu * lam, eps_u)
        pHf[c] = Hf
        for j in range(4):
            wp.atomic_add(grad, q[j], gf * wf[j])
            wp.atomic_add(Hq, q[j], Hf * (wf[j] * wf[j]))
    else:
        pHf[c] = M3()
    if on != 0:
        k = wp.atomic_add(nact, 0, 1)
        if k < acap:
            act[k] = c


@wp.kernel
def pair_energy(x: wp.array(dtype=V3), xn: wp.array(dtype=V3), va: wp.array(dtype=F),
                ptype: wp.array(dtype=int), pidx: wp.array(dtype=wp.vec4i), dhat: F, K: F, mu: F,
                eps_u: F, w_vt: F, w_ee: F, pwf: wp.array(dtype=V4), pnf: wp.array(dtype=V3),
                plam: wp.array(dtype=F), k: int, en: wp.array(dtype=F)):
    c = wp.tid()
    q = pidx[c]
    t = ptype[c]
    d = pair_dist(t, x[q[0]], x[q[1]], x[q[2]], x[q[3]])
    e = F(0.)
    if d < dhat:
        e = K * pair_area(t, q, va, w_vt, w_ee) * dhat * bar0(wp.max(d / dhat, F(1e-9)))
    lam = plam[c]
    if lam > F(0.) and mu > F(0.):
        w = pwf[c]
        n = pnf[c]
        rel = ((x[q[0]] - xn[q[0]]) * w[0] + (x[q[1]] - xn[q[1]]) * w[1]
               + (x[q[2]] - xn[q[2]]) * w[2] + (x[q[3]] - xn[q[3]]) * w[3])
        u = rel - n * wp.dot(rel, n)
        e += mu * lam * fr0(wp.length(u), eps_u)
    if e != F(0.):
        wp.atomic_add(en, k, e)


@wp.kernel
def pair_mv(act: wp.array(dtype=int), nact: wp.array(dtype=int), pidx: wp.array(dtype=wp.vec4i),
            pw: wp.array(dtype=V4), pH: wp.array(dtype=M3), pwf: wp.array(dtype=V4),
            pHf: wp.array(dtype=M3), p: wp.array(dtype=V3), y: wp.array(dtype=V3)):
    k = wp.tid()
    if k >= nact[0]:
        return
    c = act[k]
    q = pidx[c]
    w = pw[c]
    wf = pwf[c]
    hq = pH[c] * (p[q[0]] * w[0] + p[q[1]] * w[1] + p[q[2]] * w[2] + p[q[3]] * w[3])
    hf = pHf[c] * (p[q[0]] * wf[0] + p[q[1]] * wf[1] + p[q[2]] * wf[2] + p[q[3]] * wf[3])
    for j in range(4):
        wp.atomic_add(y, q[j], hq * w[j] + hf * wf[j])


@wp.kernel
def pair_ccd(x: wp.array(dtype=V3), dx: wp.array(dtype=V3), ptype: wp.array(dtype=int),
             pidx: wp.array(dtype=wp.vec4i), keep: F, tmin: wp.array(dtype=F)):
    """Additive conservative advancement (Li et al. 2021) on one candidate pair: a step fraction
    t <= 1 along dx that keeps the pair distance above `keep` times its starting value."""
    c = wp.tid()
    q = pidx[c]
    t = ptype[c]
    x0 = x[q[0]]
    x1 = x[q[1]]
    x2 = x[q[2]]
    x3 = x[q[3]]
    p0 = dx[q[0]]
    p1 = dx[q[1]]
    p2 = dx[q[2]]
    p3 = dx[q[3]]
    mean = (p0 + p1 + p2 + p3) * F(.25)
    p0 = p0 - mean
    p1 = p1 - mean
    p2 = p2 - mean
    p3 = p3 - mean
    l = F(0.)
    if t == 0:
        l = wp.length(p0) + wp.max(wp.length(p1), wp.max(wp.length(p2), wp.length(p3)))
    else:
        l = wp.max(wp.length(p0), wp.length(p1)) + wp.max(wp.length(p2), wp.length(p3))
    if l < F(1e-15):
        return
    d0 = pair_dist(t, x0, x1, x2, x3)
    if d0 >= l + F(1e-12):
        return
    floor = keep * d0
    toc = F(0.)
    d = d0
    for it in range(64):
        toc = toc + (d - floor) / l
        if toc >= F(1.):
            toc = F(1.)
            break
        d = pair_dist(t, x0 + p0 * toc, x1 + p1 * toc, x2 + p2 * toc, x3 + p3 * toc)
        if d - floor < F(1e-3) * d0:
            break
    if toc < F(1.):
        wp.atomic_min(tmin, 0, toc)


# --------------------------------------------------------------------------- linear algebra


@wp.kernel
def make_rhs(grad: wp.array(dtype=V3), kin: wp.array(dtype=int), mass: wp.array(dtype=F),
             b: wp.array(dtype=V3), res: wp.array(dtype=F)):
    i = wp.tid()
    if kin[i] != 0:
        b[i] = V3()
    else:
        b[i] = -grad[i]
        wp.atomic_max(res, 0, wp.length(grad[i]) / mass[i])


@wp.kernel
def make_precond(vals: wp.array(dtype=M3), diag: wp.array(dtype=int), Hd: wp.array(dtype=M3),
                 Hq: wp.array(dtype=M3), Pinv: wp.array(dtype=M3)):
    i = wp.tid()
    Pinv[i] = wp.inverse(vals[diag[i]] + Hd[i] + Hq[i])


@wp.kernel
def cg_init(b: wp.array(dtype=V3), Pinv: wp.array(dtype=M3), x: wp.array(dtype=V3),
            r: wp.array(dtype=V3), z: wp.array(dtype=V3), p: wp.array(dtype=V3)):
    i = wp.tid()
    x[i] = V3()
    r[i] = b[i]
    zz = Pinv[i] * b[i]
    z[i] = zz
    p[i] = zz


@wp.kernel
def cg_mv(offs: wp.array(dtype=int), cols: wp.array(dtype=int), vals: wp.array(dtype=M3),
          Hd: wp.array(dtype=M3), p: wp.array(dtype=V3), y: wp.array(dtype=V3)):
    i = wp.tid()
    acc = Hd[i] * p[i]
    for k in range(offs[i], offs[i + 1]):
        acc += vals[k] * p[cols[k]]
    y[i] = acc


@wp.kernel
def cg_update(sc: wp.array(dtype=F), p: wp.array(dtype=V3), Ap: wp.array(dtype=V3),
              Pinv: wp.array(dtype=M3), kin: wp.array(dtype=int), x: wp.array(dtype=V3),
              r: wp.array(dtype=V3), z: wp.array(dtype=V3)):
    i = wp.tid()
    if kin[i] != 0:
        return
    a = sc[2]
    x[i] = x[i] + p[i] * a
    rr = r[i] - Ap[i] * a
    r[i] = rr
    z[i] = Pinv[i] * rr


@wp.kernel
def cg_dir(sc: wp.array(dtype=F), z: wp.array(dtype=V3), kin: wp.array(dtype=int), p: wp.array(dtype=V3)):
    i = wp.tid()
    if kin[i] != 0:
        return
    p[i] = z[i] + p[i] * sc[3]


@wp.kernel
def dot_l1(a: wp.array(dtype=V3), b: wp.array(dtype=V3), n: int, out: wp.array(dtype=F)):
    t = wp.tid()
    acc = F(0.)
    for k in range(RED):
        i = t * RED + k
        if i < n:
            acc += wp.dot(a[i], b[i])
    out[t] = acc


@wp.kernel
def sum_l(inp: wp.array(dtype=F), n: int, out: wp.array(dtype=F)):
    t = wp.tid()
    acc = F(0.)
    for k in range(RED):
        i = t * RED + k
        if i < n:
            acc += inp[i]
    out[t] = acc


@wp.kernel
def cg_scalar(inp: wp.array(dtype=F), n: int, mode: int, sc: wp.array(dtype=F)):
    """sc = [rz, pAp, alpha, beta, rz0, iterations, last dot].  mode 0: p.Ap arrived;
    mode 1: new r.z arrived; mode 2: initial r.z; mode 3: plain dot product into sc[6]."""
    acc = F(0.)
    for i in range(n):
        acc += inp[i]
    if mode == 0:
        sc[1] = acc
        if acc > F(0.):
            sc[2] = sc[0] / acc
        else:
            sc[2] = F(0.)
    elif mode == 1:
        if sc[0] > F(0.):
            sc[3] = acc / sc[0]
        else:
            sc[3] = F(0.)
        sc[0] = acc
        sc[5] = sc[5] + F(1.)
    elif mode == 2:
        sc[0] = acc
        sc[4] = acc
        sc[3] = F(0.)
        sc[5] = F(0.)
    else:
        sc[6] = acc


@wp.kernel
def max_len(a: wp.array(dtype=V3), out: wp.array(dtype=F)):
    i = wp.tid()
    wp.atomic_max(out, 0, wp.length(a[i]))


@wp.kernel
def axpy_to(x: wp.array(dtype=V3), dx: wp.array(dtype=V3), a: F, y: wp.array(dtype=V3)):
    i = wp.tid()
    y[i] = x[i] + dx[i] * a


@wp.kernel
def predict(x: wp.array(dtype=V3), v: wp.array(dtype=V3), kin: wp.array(dtype=int), dt: F,
            xn: wp.array(dtype=V3), xt: wp.array(dtype=V3)):
    i = wp.tid()
    xn[i] = x[i]
    if kin[i] != 0:
        xt[i] = x[i]
    else:
        xt[i] = x[i] + v[i] * dt


@wp.kernel
def kin_delta(x: wp.array(dtype=V3), target: wp.array(dtype=V3), kin: wp.array(dtype=int),
              dx: wp.array(dtype=V3)):
    i = wp.tid()
    if kin[i] != 0:
        dx[i] = target[i] - x[i]
    else:
        dx[i] = V3()


@wp.kernel
def finish(x: wp.array(dtype=V3), xn: wp.array(dtype=V3), inv_dt: F, v: wp.array(dtype=V3)):
    i = wp.tid()
    v[i] = (x[i] - xn[i]) * inv_dt


@wp.kernel
def warm_delta(v: wp.array(dtype=V3), kin: wp.array(dtype=int), dt: F, dx: wp.array(dtype=V3)):
    i = wp.tid()
    if kin[i] != 0:
        dx[i] = V3()
    else:
        dx[i] = v[i] * dt
