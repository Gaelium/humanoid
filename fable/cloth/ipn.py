"""Globally coupled cloth step: implicit Euler by Newton iterations on the incremental potential.

Round 1 (`.local/fable/notes/cloth.md`) showed that two block Gauss-Seidel sweeps per step (VBD)
do not converge the low-frequency membrane modes: free motion was time-dilated and a towel-scale
fold stored 2 to 16 % lag strain.  This solver minimises, every step, the same kind of objective

    E(x) = sum_i m_i / (2 dt^2) |x_i - xt_i|^2 + W_membrane + W_bending - sum_i (m_i g + f_i) . x_i
           + barrier(rigid shapes) + barrier(self contact) + lagged friction

but with Newton iterations whose linear systems are solved globally (block-Jacobi preconditioned
conjugate gradients on a block-sparse matrix, all in float64 on the GPU or the CPU) until the
unbalanced force per vertex is below a stated fraction of its weight.

What it is, exactly:

* membrane: constant-strain triangles, St. Venant-Kirchhoff (Green strain), orthotropic in the
  material axes: C11 = C22 = Y / (1 - nu^2), C12 = nu C11, G = Y / (2 (1 + nu)) for the isotropic
  round-1 fabric (same small-strain limit as the Neo-Hookean of round 1).  Hessian: material part
  exact, geometric part with the stress clamped to its tensile eigen-part (positive definite).
* bending: dihedral hinges, 1/2 k theta^2, k = B L_e / h_e, doubled on clamp lines (round-1
  mapping); optional per-hinge scale for orthotropic bending.  Gauss-Newton Hessian k grad grad^T.
* rigid shapes (plane, rounded table edge, rounded box = gripper pad): vertex against analytic
  signed distance, barrier K A_i dhat B(d / dhat) with B(s) = -(s - 1)^2 ln s.  Cloth edges are NOT
  tested against shapes, so shape corners must be rounded with a radius larger than about
  h^2 / (8 dhat) (h = mesh pitch).
* self contact: vertex-triangle and edge-edge pairs within a detection radius from two BVHs,
  the same barrier on the pair distance (activation distance `dhat` = stated contact thickness,
  the barrier diverges at zero distance), Gauss-Newton Hessian with frozen closest points.
* friction: IPC form mu lam f0(|u|), u the tangential relative displacement over the step.  The
  normal force lam and the contact frame are taken from the first `lag_iters` (6) Newton iterates
  of the step (and again after every new contact detection) and then frozen, so that the rest
  of the step minimises one fixed potential; velocity regularisation
  `eps_v` [m/s] (below it the friction force falls linearly to zero: a held contact creeps at
  less than eps_v).
* line search: backtracking on the true energy; the step is first limited by (a) additive
  conservative advancement on every candidate pair (no pair distance may fall below `keep` = 0.2
  of its value), (b) the same against every rigid shape, (c) a displacement budget so that no
  pair outside the candidate set can come within dhat.  A step therefore cannot pass cloth
  through cloth or through a shape (in exact arithmetic, given a complete candidate set).
* kinematic vertices and moving shapes are advanced first (with the same limits, in several
  rounds if they are blocked), then the free vertices are minimised.
* quasi-static variant: `quasi=True` discards the velocity every step (xt = xn), i.e. a
  viscously regularised descent to equilibrium; only for statics.

Class M (simulation).  No fabric was measured.
"""
import math
import time
from dataclasses import dataclass, field

import numpy as np

from . import mesh as meshes

PLANE, EDGE, BOX = 0, 1, 2


@dataclass
class Part:
    mesh: object                       # meshes.Mesh (material coordinates, triangles)
    x: np.ndarray                      # (n, 3) initial positions
    fixed: np.ndarray = field(default_factory=lambda: np.zeros(0, int))    # held for ever
    driven: np.ndarray = field(default_factory=lambda: np.zeros(0, int))   # kinematic, targets
    fabric: object = None              # material.Fabric or `Ortho`; None = solver default
    label: str = ""
    bend_scale: object = None          # optional per-hinge factor, callable(edge direction (k, 2)) -> (k,)


@dataclass
class Ortho:
    """Orthotropic fabric: membrane moduli [N/m] and bending rigidities [N m] in the material
    axes u (warp) and v (weft).  B is the rigidity used for the hinges (see `hex0_bend_scale`)."""
    name: str
    rho: float
    C11: float
    C22: float
    C12: float
    G: float
    B: float
    mu_table: float = .4
    mu_self: float = .5


def membrane_of(fabric):
    """(C11, C22, C12, G) of a fabric description."""
    if isinstance(fabric, Ortho):
        return fabric.C11, fabric.C22, fabric.C12, fabric.G
    c = fabric.Y / (1. - fabric.nu ** 2)
    return c, c, fabric.nu * c, fabric.Y / (2. * (1. + fabric.nu))


def hex0_bend_scale(Bu, Bv):
    """Per-hinge factors (relative to Bu) that make an equilateral lattice with one edge family
    along u bend with rigidity Bu for curvature along u and Bv for curvature along v.

    Hinge energy per area for curvature diag(ku, kv): family along u sees kv, the two families
    at +-60 deg see 3/4 ku + 1/4 kv.  With coefficients c1 (along u) and c2 (the others) the
    energy is c1 kv^2 + 2 c2 (3/4 ku + 1/4 kv)^2, so c2 = Bu / 2.25 and c1 = Bv / 2 - Bu / 18:
    relative to the isotropic value (4/9 B) the factors are 1 for the +-60 deg families and
    (9 Bv - Bu) / (8 Bu) for the family along u (needs Bv > Bu / 9)."""
    f1 = (9. * Bv - Bu) / (8. * Bu)
    if f1 <= 0.:
        raise ValueError("bending anisotropy too large for the hinge lattice")

    def scale(direction):
        along_u = np.abs(direction[:, 1]) < np.abs(direction[:, 0]) * math.tan(math.radians(30.))
        return np.where(along_u, f1, 1.)
    return scale


@dataclass
class Shape:
    kind: int                          # PLANE, EDGE or BOX
    pos: tuple = (0., 0., 0.)
    rot: object = None                 # 3x3 rotation, columns = local axes in the world frame
    half: tuple = (0., 0., 0.)         # BOX half extents
    radius: float = 0.                 # rounding radius (EDGE, BOX)
    mu: float = 0.                     # Coulomb coefficient cloth against this shape
    dhat: float = 5e-4                 # barrier activation distance [m]
    K: float = 1e4                     # barrier pressure scale [Pa]


class Solver:
    def __init__(self, parts, fabric, dt=2e-3, gravity=(0., 0., -9.81), shapes=(), self_contact=False,
                 dhat=1e-3, K=1e4, mu_self=None, eps_v=1e-3, quasi=False, clamp_fix=True, drag=0.,
                 device=None, tol_acc=.05, tol_x=1e-8, cg_tol=1e-3, cg_max=20000, max_newton=30,
                 reach=5e-4, w_vt=.5, w_ee=.07, pair_cap=None, graph=True, keep=.2, warm=True, lag_iters=6, pair_limit=6000000, verbose=False):
        import warp as wp
        wp.config.quiet = True
        wp.init()
        from . import ipn_kernels as k
        self.wp, self.k = wp, k
        self.device = wp.get_device(device) if device else wp.get_device()
        wp.load_module(k, device=self.device)
        self.fabric, self.dt, self.quasi, self.drag = fabric, float(dt), bool(quasi), float(drag)
        self.gravity = tuple(float(g) for g in gravity)
        self.tol_acc, self.tol_x, self.cg_tol, self.cg_max = tol_acc, tol_x, cg_tol, int(cg_max)
        self.max_newton, self.keep, self.verbose = int(max_newton), float(keep), verbose
        self.dhat, self.K, self.eps_v = float(dhat), float(K), float(eps_v)
        self.mu_self = float(fabric.mu_self if mu_self is None else mu_self)
        self.w_vt, self.w_ee, self.reach = float(w_vt), float(w_ee), float(reach)
        self.self_contact = bool(self_contact)
        self.warm = bool(warm)
        self.pair_limit = int(pair_limit)
        self.lag_iters = int(lag_iters)
        self._relag = True
        self.log = []                  # Newton iterations of every step
        self.clamp_fix = clamp_fix
        self.parts = list(parts)
        self.time, self.wall, self.steps = 0., 0., 0
        self.stats = dict(newton=0, cg=0, energy_evals=0, ls_halvings=0, ls_fail=0, not_converged=0,
                          detections=0, kin_rounds=0, kin_blocked=0, min_alpha=1., pair_overflow=0,
                          max_pairs=0, max_active=0, min_dist=float("inf"), max_newton_step=0, cg_fail=0,
                          max_res_end=0.)
        self._graphs = {}
        self._build(shapes, pair_cap)
        self.use_graph = bool(graph) and self.device.is_cuda

    # ----------------------------------------------------------------------------- construction

    def _arr(self, a, dtype):
        return self.wp.array(np.ascontiguousarray(a), dtype=dtype, device=self.device)

    def _build(self, shapes, pair_cap):
        wp, k = self.wp, self.k
        offs, xs, tris, uvs = [0], [], [], []
        mass, va, kin, cm, dinv, area = [], [], [], [], [], []
        hin, hk0, hline = [], [], []
        self.fixed_mask = []
        for p in self.parts:
            m = p.mesh
            fab = p.fabric or self.fabric
            o = offs[-1]
            xs.append(np.asarray(p.x, float))
            tris.append(m.tris + o)
            a = m.areas()
            la = m.lumped_area()
            va.append(la)
            mass.append(fab.rho * la)
            kk = np.zeros(m.n, np.int32)
            kk[np.asarray(p.fixed, int)] = 1
            kk[np.asarray(p.driven, int)] = 1
            kin.append(kk)
            uv, t = m.uv, m.tris
            d = np.stack((uv[t[:, 1]] - uv[t[:, 0]], uv[t[:, 2]] - uv[t[:, 0]]), 2)
            dinv.append(np.linalg.inv(d))
            area.append(a)
            cm.append(np.tile(np.array(membrane_of(fab), float), (len(t), 1)))
            e = meshes.edge_table(t)
            e = e[(e[:, 0] >= 0) & (e[:, 1] >= 0)]
            flat = np.concatenate((uv, np.zeros((m.n, 1))), 1)
            w = meshes.hinge_weights(flat, e)
            ed = flat[e[:, 3]] - flat[e[:, 2]]
            L = np.linalg.norm(ed, axis=1)
            kb = fab.B * w * L
            if p.bend_scale is not None:
                kb = kb * p.bend_scale(ed[:, :2] / L[:, None])
            hin.append(e + o)
            hk0.append(kb)
            offs.append(o + m.n)
        self.offsets = np.array(offs)
        self.n = n = int(offs[-1])
        x0 = np.concatenate(xs)
        self.tris = np.concatenate(tris).astype(np.int32)
        self.hinges = np.concatenate(hin).astype(np.int32)
        self.hk0 = np.concatenate(hk0)
        self.kin_np = np.concatenate(kin)
        self.mass_np = np.concatenate(mass)
        self.va_np = np.concatenate(va)
        self.edges = np.unique(np.sort(np.concatenate((self.tris[:, [0, 1]], self.tris[:, [1, 2]],
                                                       self.tris[:, [2, 0]])), axis=1), axis=0).astype(np.int32)
        dev = self.device
        z3 = lambda: wp.zeros(n, dtype=k.V3, device=dev)
        self.a_x = self._arr(x0, k.V3)
        self.a_v, self.a_xn, self.a_xt, self.a_y = z3(), z3(), z3(), z3()
        self.a_target = self._arr(x0, k.V3)
        self.a_fext = z3()
        self.a_grad, self.a_b, self.a_dx = z3(), z3(), z3()
        self.a_r, self.a_z, self.a_p, self.a_Ap = z3(), z3(), z3(), z3()
        self.a_mass = self._arr(self.mass_np, k.F)
        self.a_va = self._arr(self.va_np, k.F)
        self.a_kin = self._arr(self.kin_np, int)
        self.a_tri = self._arr(self.tris, wp.vec3i)
        self.a_dinv = self._arr(np.concatenate(dinv), wp.mat22d)
        self.a_area = self._arr(np.concatenate(area), k.F)
        self.a_cmat = self._arr(np.concatenate(cm), k.V4)
        self.a_hin = self._arr(self.hinges, wp.vec4i)
        self.a_hk = self._arr(self._hinge_k(), k.F)
        # block-sparse pattern (fixed): triangles and hinges
        ti, hi = self.tris, self.hinges
        rows = np.concatenate((np.repeat(ti, 3, axis=1).ravel(), np.repeat(hi, 4, axis=1).ravel(), np.arange(n)))
        cols = np.concatenate((np.tile(ti, (1, 3)).ravel(), np.tile(hi, (1, 4)).ravel(), np.arange(n)))
        key = rows.astype(np.int64) * n + cols
        ukey = np.unique(key)
        slot = np.searchsorted(ukey, key)
        nt, nh = len(ti), len(hi)
        self.nnz = len(ukey)
        self.a_tslot = self._arr(slot[:9 * nt].reshape(nt, 9).astype(np.int32), int)
        self.a_hslot = self._arr(slot[9 * nt:9 * nt + 16 * nh].reshape(nh, 16).astype(np.int32), int)
        self.a_diag = self._arr(slot[9 * nt + 16 * nh:].astype(np.int32), int)
        self.a_offs = self._arr(np.searchsorted(ukey // n, np.arange(n + 1)).astype(np.int32), int)
        self.a_cols = self._arr((ukey % n).astype(np.int32), int)
        self.a_vals = wp.zeros(self.nnz, dtype=k.M3, device=dev)
        self.a_Hd = wp.zeros(n, dtype=k.M3, device=dev)
        self.a_Pinv = wp.zeros(n, dtype=k.M3, device=dev)
        self.a_Hq = wp.zeros(n, dtype=k.M3, device=dev)    # pair diagonal blocks (preconditioner only)
        # reduction buffers
        self.red = []
        m = n
        while m > 32:
            m = (m + 31) // 32
            self.red.append(wp.zeros(m, dtype=k.F, device=dev))
        if not self.red:
            self.red.append(wp.zeros(1, dtype=k.F, device=dev))
        self.a_sc = wp.zeros(8, dtype=k.F, device=dev)
        self.a_en = wp.zeros(8, dtype=k.F, device=dev)
        self.a_s1 = wp.zeros(2, dtype=k.F, device=dev)
        # shapes
        self.shapes = list(shapes)
        ns = max(1, len(self.shapes))
        self.nsh = len(self.shapes)
        self.sh_pos = np.zeros((ns, 3))
        self.sh_rot = np.tile(np.eye(3), (ns, 1, 1))
        he, rr, par, ty = np.zeros((ns, 3)), np.zeros(ns), np.zeros((ns, 4)), np.zeros(ns, np.int32)
        for i, s in enumerate(self.shapes):
            ty[i] = s.kind
            self.sh_pos[i] = s.pos
            self.sh_rot[i] = np.eye(3) if s.rot is None else np.asarray(s.rot, float)
            he[i], rr[i] = s.half, s.radius
            par[i] = (s.mu, s.dhat, s.K, 0.)
        self.sh_target_pos, self.sh_target_rot = self.sh_pos.copy(), self.sh_rot.copy()
        self.a_sh_type = self._arr(ty, int)
        self.a_sh_he = self._arr(he, k.V3)
        self.a_sh_r = self._arr(rr, k.F)
        self.a_sh_par = self._arr(par, k.V4)
        self.a_sh_p = self._arr(self.sh_pos, k.V3)
        self.a_sh_R = self._arr(self.sh_rot, k.M3)
        self.a_sh_pp = self._arr(self.sh_pos, k.V3)
        self.a_sh_Rp = self._arr(self.sh_rot, k.M3)
        self.a_sh_pt = self._arr(self.sh_pos, k.V3)
        self.a_sh_Rt = self._arr(self.sh_rot, k.M3)
        self.a_sh_lam = wp.zeros((n, ns), dtype=k.F, device=dev)
        self.a_sh_n = wp.zeros((n, ns), dtype=k.V3, device=dev)
        self.a_sh_f = wp.zeros((n, ns), dtype=k.F, device=dev)
        # self contact
        self.npair = 0
        self.nact = 0
        self.radius = self.dhat + 2. * self.reach
        if self.self_contact:
            self._alloc_pairs(int(pair_cap or max(20000, 48 * n)))
            self.a_count = wp.zeros(1, dtype=int, device=dev)
            self.a_nact = wp.zeros(1, dtype=int, device=dev)
            self.a_edge = self._arr(self.edges, wp.vec2i)
            f3 = lambda m: wp.zeros(m, dtype=wp.vec3, device=dev)
            self.a_tlo, self.a_thi = f3(len(self.tris)), f3(len(self.tris))
            self.a_elo, self.a_ehi = f3(len(self.edges)), f3(len(self.edges))
        self._moved = float("inf")

    def _alloc_pairs(self, cap):
        """(Re)allocate the candidate-pair buffers; captured CG graphs refer to them and are dropped."""
        wp, k, dev = self.wp, self.k, self.device
        self.pair_cap = cap
        self.a_ptype = wp.zeros(cap, dtype=int, device=dev)
        self.a_pidx = wp.zeros(cap, dtype=wp.vec4i, device=dev)
        self.a_pw = wp.zeros(cap, dtype=k.V4, device=dev)
        self.a_pH = wp.zeros(cap, dtype=k.M3, device=dev)
        self.a_pwf = wp.zeros(cap, dtype=k.V4, device=dev)
        self.a_pnf = wp.zeros(cap, dtype=k.V3, device=dev)
        self.a_plam = wp.zeros(cap, dtype=k.F, device=dev)
        self.a_pHf = wp.zeros(cap, dtype=k.M3, device=dev)
        self.a_act = wp.zeros(cap, dtype=int, device=dev)
        self._graphs = {}

    def _hinge_k(self):
        kb = self.hk0.copy()
        if self.clamp_fix:
            held = self.kin_np != 0
            e = self.hinges
            line = held[e[:, 2]] & held[e[:, 3]] & (held[e[:, 0]] ^ held[e[:, 1]])
            kb[line] *= 2.
        return kb

    # ----------------------------------------------------------------------------- host access

    def span(self, part):
        return slice(self.offsets[part], self.offsets[part + 1])

    def x(self, part=None):
        a = self.a_x.numpy()
        return a if part is None else a[self.span(part)]

    def v(self, part=None):
        a = self.a_v.numpy()
        return a if part is None else a[self.span(part)]

    def set_x(self, x, v=None):
        self.a_x.assign(np.ascontiguousarray(x, dtype=np.float64))
        if v is None:
            self.a_v.zero_()
        else:
            self.a_v.assign(np.ascontiguousarray(v, dtype=np.float64))
        self._moved = float("inf")

    def set_targets(self, idx, pos):
        t = self.a_target.numpy()
        t[np.asarray(idx, int)] = pos
        self.a_target.assign(t)

    def set_kinematic(self, idx, flag):
        """Turn vertices into kinematic (held at their current position until a target is set)
        or back into free vertices.  Clamp-line hinge stiffness is recomputed."""
        idx = np.asarray(idx, int)
        self.kin_np[idx] = 1 if flag else 0
        self.a_kin.assign(self.kin_np)
        if flag:
            self.set_targets(idx, self.x()[idx])
            v = self.a_v.numpy()
            v[idx] = 0.
            self.a_v.assign(v)
        self.a_hk.assign(self._hinge_k())
        self._moved = float("inf")

    def set_force(self, f):
        self.a_fext.assign(np.ascontiguousarray(f, dtype=np.float64))

    def set_shape(self, i, pos=None, rot=None):
        """Target pose of shape i at the end of the next step."""
        if pos is not None:
            self.sh_target_pos[i] = pos
        if rot is not None:
            self.sh_target_rot[i] = rot

    def shape_force(self, i=None):
        """Sum of the barrier normal force magnitudes [N] per shape (last assembled iterate)."""
        lam = self.a_sh_f.numpy().sum(0)
        return lam if i is None else float(lam[i])

    def shape_load(self):
        """(per-vertex normal force magnitude (n, shapes), unit normals) of the last assembly."""
        return self.a_sh_f.numpy(), self.a_sh_n.numpy()

    def strain(self, part=None):
        if part is None:
            return np.concatenate([meshes.strain(self.x(i), p.mesh) for i, p in enumerate(self.parts)])
        return meshes.strain(self.x(part), self.parts[part].mesh)

    # ----------------------------------------------------------------------------- pieces

    def _launch(self, kern, dim, inputs):
        self.wp.launch(kern, dim=dim, inputs=inputs, device=self.device)

    def _shape_args(self):
        return [self.nsh, self.a_sh_type, self.a_sh_p, self.a_sh_R, self.a_sh_he, self.a_sh_r,
                self.a_sh_pp, self.a_sh_Rp, self.a_sh_par, self.eps_v * self.dt]

    def _vert_args(self, x):
        g = self.k.V3(*self.gravity)
        return [x, self.a_xn, self.a_xt, self.a_mass, self.a_kin, self.a_fext, self.a_va,
                1. / self.dt ** 2, self.drag / self.dt, g] + self._shape_args()

    def _detect(self):
        wp, k = self.wp, self.k
        self._launch(k.bounds_tri, len(self.tris), [self.a_x, self.a_tri, self.a_tlo, self.a_thi])
        self._launch(k.bounds_edge, len(self.edges), [self.a_x, self.a_edge, self.a_elo, self.a_ehi])
        self._bvh_t = wp.Bvh(self.a_tlo, self.a_thi)
        self._bvh_e = wp.Bvh(self.a_elo, self.a_ehi)
        for attempt in range(2):
            self.a_count.zero_()
            self._launch(k.detect_vt, self.n, [self.a_x, self.a_tri, self.a_kin, self._bvh_t.id, self.radius,
                                               self.pair_cap, self.a_count, self.a_ptype, self.a_pidx])
            self._launch(k.detect_ee, len(self.edges), [self.a_x, self.a_edge, self.a_kin, self._bvh_e.id,
                                                        self.radius, self.pair_cap, self.a_count, self.a_ptype,
                                                        self.a_pidx])
            c = int(self.a_count.numpy()[0])
            if c <= self.pair_cap:
                break
            # buffer too small: grow it (never drop a candidate) and detect again
            self.stats["pair_overflow"] += 1
            if c > self.pair_limit:
                raise RuntimeError("self-contact candidates %d exceed the limit %d" % (c, self.pair_limit))
            self._alloc_pairs(int(1.5 * c))
        self.npair = c
        self._moved = 0.
        self._relag = True
        self.stats["detections"] += 1
        self.stats["max_pairs"] = max(self.stats["max_pairs"], c)

    def _pair_args(self, x):
        return [x, self.a_xn, self.a_va, self.a_ptype, self.a_pidx, self.dhat, self.K, self.mu_self,
                self.eps_v * self.dt, self.w_vt, self.w_ee]

    def _assemble(self, relag=True):
        """Gradient, block-sparse Hessian, diagonal extras at the current x; the lagged friction
        data (normal force, frame) are refreshed when `relag` (always after a new detection).
        Returns the largest unbalanced acceleration |g_i| / m_i over the free vertices."""
        k = self.k
        relag = int(bool(relag) or self._relag)
        self._relag = False
        self.a_grad.zero_()
        self.a_vals.zero_()
        self._launch(k.tri_assemble, len(self.tris), [self.a_x, self.a_tri, self.a_dinv, self.a_area,
                                                      self.a_cmat, self.a_tslot, self.a_grad, self.a_vals])
        self._launch(k.hinge_assemble, len(self.hinges), [self.a_x, self.a_hin, self.a_hk, self.a_hslot,
                                                          self.a_grad, self.a_vals])
        self._launch(k.vert_assemble, self.n, self._vert_args(self.a_x) + [relag, self.a_grad, self.a_Hd,
                                                                         self.a_sh_lam, self.a_sh_n, self.a_sh_f])
        self.nact = 0
        if self.self_contact:
            self.a_Hq.zero_()
        if self.self_contact and self.npair:
            self.a_nact.zero_()
            self.a_s1.fill_(1e30)
            x = self.a_x
            self._launch(k.pair_assemble, self.npair,
                         [x, self.a_xn, self.a_kin, self.a_va, self.a_ptype, self.a_pidx, self.dhat, self.K,
                          self.mu_self, self.eps_v * self.dt, self.w_vt, self.w_ee, self.pair_cap, relag,
                          self.a_grad, self.a_Hq, self.a_pw, self.a_pH, self.a_pwf, self.a_pnf, self.a_plam,
                          self.a_pHf, self.a_nact, self.a_act, self.a_s1])
            self.nact = int(self.a_nact.numpy()[0])
            self.stats["max_active"] = max(self.stats["max_active"], self.nact)
            self.stats["min_dist"] = min(self.stats["min_dist"], float(self.a_s1.numpy()[0]))
        self.a_s1.zero_()
        self._launch(k.make_rhs, self.n, [self.a_grad, self.a_kin, self.a_mass, self.a_b, self.a_s1])
        self._launch(k.make_precond, self.n, [self.a_vals, self.a_diag, self.a_Hd, self.a_Hq, self.a_Pinv])
        return float(self.a_s1.numpy()[0])

    def _energy(self, alpha):
        """Incremental potential at x + alpha dx (one host read)."""
        k = self.k
        y = self.a_y
        self._launch(k.axpy_to, self.n, [self.a_x, self.a_dx, float(alpha), y])
        self.a_en.zero_()
        self._launch(k.tri_energy, len(self.tris), [y, self.a_tri, self.a_dinv, self.a_area, self.a_cmat, 0, self.a_en])
        self._launch(k.hinge_energy, len(self.hinges), [y, self.a_hin, self.a_hk, 1, self.a_en])
        self._launch(k.vert_energy, self.n, self._vert_args(y) + [self.a_sh_lam, self.a_sh_n, 2, self.a_en])
        if self.self_contact and self.npair:
            self._launch(k.pair_energy, self.npair, self._pair_args(y) + [self.a_pwf, self.a_pnf, self.a_plam, 4,
                                                                          self.a_en])
        self.stats["energy_evals"] += 1
        self._en = self.a_en.numpy().copy()
        return float(self._en.sum())

    def energy_parts(self):
        """Physical energies of the current state [J]: membrane, bending, gravity, kinetic."""
        k = self.k
        self.a_en.zero_()
        self._launch(k.tri_energy, len(self.tris), [self.a_x, self.a_tri, self.a_dinv, self.a_area, self.a_cmat,
                                                    0, self.a_en])
        self._launch(k.hinge_energy, len(self.hinges), [self.a_x, self.a_hin, self.a_hk, 1, self.a_en])
        e = self.a_en.numpy()
        x, v = self.x(), self.v()
        free = self.kin_np == 0
        grav = -float((self.mass_np[:, None] * x * np.array(self.gravity)).sum())
        kinetic = float(.5 * (self.mass_np[free, None] * v[free] ** 2).sum())
        return dict(membrane=float(e[0]), bending=float(e[1]), gravity=grav, kinetic=kinetic)

    # ----------------------------------------------------------------------------- linear solve

    def _dot(self, a, b, mode):
        k = self.k
        n = self.n
        self._launch(k.dot_l1, self.red[0].shape[0], [a, b, n, self.red[0]])
        m = self.red[0].shape[0]
        for j in range(1, len(self.red)):
            self._launch(k.sum_l, self.red[j].shape[0], [self.red[j - 1], m, self.red[j]])
            m = self.red[j].shape[0]
        self._launch(k.cg_scalar, 1, [self.red[-1], m, mode, self.a_sc])

    def _cg_iteration(self, adim):
        k = self.k
        self._launch(k.cg_mv, self.n, [self.a_offs, self.a_cols, self.a_vals, self.a_Hd, self.a_p, self.a_Ap])
        if adim:
            self._launch(k.pair_mv, adim, [self.a_act, self.a_nact, self.a_pidx, self.a_pw, self.a_pH,
                                           self.a_pwf, self.a_pHf, self.a_p, self.a_Ap])
        self._dot(self.a_p, self.a_Ap, 0)
        self._launch(k.cg_update, self.n, [self.a_sc, self.a_p, self.a_Ap, self.a_Pinv, self.a_kin,
                                           self.a_dx, self.a_r, self.a_z])
        self._dot(self.a_r, self.a_z, 1)
        self._launch(k.cg_dir, self.n, [self.a_sc, self.a_z, self.a_kin, self.a_p])

    def _cg(self):
        """Solve H dx = b by block-Jacobi preconditioned CG.  Returns the iteration count."""
        wp, k = self.wp, self.k
        self._launch(k.cg_init, self.n, [self.a_b, self.a_Pinv, self.a_dx, self.a_r, self.a_z, self.a_p])
        self._dot(self.a_r, self.a_z, 2)
        adim = 0
        if self.nact:
            adim = 1 << max(10, int(math.ceil(math.log2(self.nact))))
            adim = min(adim, self.pair_cap)
        chunk = 16
        tol2 = self.cg_tol ** 2
        done = 0
        while done < self.cg_max:
            if self.use_graph:
                g = self._graphs.get(adim)
                if g is None:
                    with wp.ScopedCapture(device=self.device) as cap:
                        for _ in range(chunk):
                            self._cg_iteration(adim)
                    g = self._graphs[adim] = cap.graph
                wp.capture_launch(g)
            else:
                for _ in range(chunk):
                    self._cg_iteration(adim)
            done += chunk
            sc = self.a_sc.numpy()
            if not np.isfinite(sc[0]):
                raise FloatingPointError("CG diverged")
            if sc[0] <= tol2 * sc[4] or sc[4] <= 0.:
                break
        else:
            self.stats["cg_fail"] += 1
        self.stats["cg"] += done
        return done

    # ----------------------------------------------------------------------------- step limits

    def _limit(self, with_shapes_moving=False):
        """Largest safe fraction of the displacement in a_dx (pairs, shapes, detection budget)."""
        k = self.k
        self.a_s1.zero_()
        self._launch(k.max_len, self.n, [self.a_dx, self.a_s1])
        dmax = float(self.a_s1.numpy()[0])
        alpha = 1.
        self.a_s1.fill_(1.)
        if self.nsh:
            tgt = (self.a_sh_pt, self.a_sh_Rt) if with_shapes_moving else (self.a_sh_p, self.a_sh_R)
            self._launch(k.shape_ccd, self.n, [self.a_x, self.a_dx, self.nsh, self.a_sh_type, self.a_sh_p,
                                               self.a_sh_R, self.a_sh_he, self.a_sh_r, tgt[0], tgt[1],
                                               self.keep, self.a_s1])
        if self.self_contact:
            if self.npair:
                self._launch(k.pair_ccd, self.npair, [self.a_x, self.a_dx, self.a_ptype, self.a_pidx,
                                                      self.keep, self.a_s1])
            if dmax > 0.:
                alpha = min(alpha, max(0., self.reach - self._moved) / dmax)
        alpha = min(alpha, float(self.a_s1.numpy()[0]))
        return alpha, dmax

    def _apply(self, alpha, dmax):
        self._launch(self.k.axpy_to, self.n, [self.a_x, self.a_dx, float(alpha), self.a_x])
        self._moved += alpha * dmax

    def _need_detect(self):
        return self.self_contact and self._moved > .5 * self.reach

    # ----------------------------------------------------------------------------- Newton

    def _newton(self):
        st = self.stats
        res = float("inf")
        for it in range(self.max_newton):
            if self._need_detect():
                self._detect()
            res = self._assemble(relag=it < self.lag_iters)
            if it > 0 and res <= self.tol_acc:
                break
            self._cg()
            alpha, dmax = self._limit()
            self._dot(self.a_grad, self.a_dx, 3)
            gdx = float(self.a_sc.numpy()[6])
            if self.verbose:
                print("   newton %d res %.3e dmax %.3e limit %.3f g.dx %.3e pairs %d act %d" % (
                    it, res, dmax, alpha, gdx, self.npair, self.nact))
            if dmax <= self.tol_x:
                break
            e0 = self._energy(0.)
            ok = False
            for h in range(30):
                e1 = self._energy(alpha)
                if np.isfinite(e1) and e1 <= e0 + 1e-4 * alpha * min(gdx, 0.) + 1e-13 * abs(e0):
                    ok = True
                    break
                alpha *= .5
                st["ls_halvings"] += 1
            st["newton"] += 1
            if not ok:
                st["ls_fail"] += 1
                break
            st["min_alpha"] = min(st["min_alpha"], alpha)
            self._apply(alpha, dmax)
            if self.verbose:
                print("          accepted alpha %.4f E %.12e dE %.3e" % (alpha, e1, e1 - e0))
            if alpha * dmax <= self.tol_x:
                break
        else:
            res = self._assemble() if self.verbose else res
            st["not_converged"] += 1
        st["max_res_end"] = max(st["max_res_end"], res)
        return res

    def _kinematics(self):
        """Advance kinematic vertices and shapes to their targets, as far as contact allows.
        Returns the fraction of the remaining motion that was applied."""
        k = self.k
        if self._need_detect():
            self._detect()
        self._launch(k.kin_delta, self.n, [self.a_x, self.a_target, self.a_kin, self.a_dx])
        self.a_sh_pt.assign(self.sh_target_pos)
        self.a_sh_Rt.assign(self.sh_target_rot)
        alpha, dmax = self._limit(with_shapes_moving=True)
        moving = dmax > 0. or not (np.allclose(self.sh_pos, self.sh_target_pos, atol=1e-14)
                                    and np.allclose(self.sh_rot, self.sh_target_rot, atol=1e-14))
        if not moving:
            return 1.
        if alpha < 1e-3:
            alpha = 0.
        self._apply(alpha, dmax)
        if alpha >= 1.:
            self.sh_pos[:] = self.sh_target_pos
            self.sh_rot[:] = self.sh_target_rot
        else:
            self.sh_pos += alpha * (self.sh_target_pos - self.sh_pos)
            for i in range(self.nsh):
                self.sh_rot[i] = _rot_lerp(self.sh_rot[i], self.sh_target_rot[i], alpha)
        self.a_sh_p.assign(self.sh_pos)
        self.a_sh_R.assign(self.sh_rot)
        return alpha

    def step(self, n=1):
        wp, k = self.wp, self.k
        for _ in range(n):
            t0 = time.perf_counter()
            if self.quasi:
                self.a_v.zero_()
            self._launch(k.predict, self.n, [self.a_x, self.a_v, self.a_kin, self.dt, self.a_xn, self.a_xt])
            self.a_sh_pp.assign(self.sh_pos)
            self.a_sh_Rp.assign(self.sh_rot)
            before = self.stats["newton"]
            for rnd in range(12):
                frac = self._kinematics()
                self.stats["kin_rounds"] += 1
                if rnd == 0 and self.warm and not self.quasi:
                    # start the minimisation from the inertial prediction, as far as contact allows
                    if self._need_detect():
                        self._detect()
                    self._launch(k.warm_delta, self.n, [self.a_v, self.a_kin, self.dt, self.a_dx])
                    alpha, dmax = self._limit()
                    if dmax > 0. and alpha > 1e-3:
                        self._apply(alpha, dmax)
                self._newton()
                if frac >= 1.:
                    break
            else:
                self.stats["kin_blocked"] += 1
            self.stats["max_newton_step"] = max(self.stats["max_newton_step"], self.stats["newton"] - before)
            self.log.append(self.stats["newton"] - before)
            self._launch(k.finish, self.n, [self.a_x, self.a_xn, 1. / self.dt, self.a_v])
            self.time += self.dt
            self.steps += 1
            if self.device.is_cuda:
                wp.synchronize_device(self.device)
            self.wall += time.perf_counter() - t0

    # ----------------------------------------------------------------------------- statics

    def settle(self, tol_v=1e-5, max_steps=400, dt=None, grow=1.5, dt_max=1e3):
        """Quasi-static descent with a growing pseudo time step until the largest displacement per
        step is below tol_v * dt_initial.  Returns the number of steps.  The velocity is zero after."""
        quasi, dt0 = self.quasi, self.dt
        self.quasi = True
        if dt is not None:
            self.dt = dt
        steps = 0
        try:
            for steps in range(1, max_steps + 1):
                before = self.x()
                self.step()
                move = float(np.abs(self.x() - before).max())
                if move < tol_v * dt0 and self.dt >= min(dt_max, 1.):
                    break
                self.dt = min(self.dt * grow, dt_max)
        finally:
            self.quasi, self.dt = quasi, dt0
            self.a_v.zero_()
        return steps


def _rot_lerp(Ra, Rb, a):
    """Rotation a fraction `a` of the way from Ra to Rb (axis-angle interpolation)."""
    D = Rb @ Ra.T
    c = max(-1., min(1., (np.trace(D) - 1.) / 2.))
    ang = math.acos(c)
    if ang < 1e-12:
        return Rb.copy()
    ax = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]]) / (2. * math.sin(ang))
    return rot_axis(ax, a * ang) @ Ra


def rot_axis(axis, angle):
    ax = np.asarray(axis, float)
    ax = ax / np.linalg.norm(ax)
    K = np.array([[0., -ax[2], ax[1]], [ax[2], 0., -ax[0]], [-ax[1], ax[0], 0.]])
    return np.eye(3) + math.sin(angle) * K + (1. - math.cos(angle)) * (K @ K)
