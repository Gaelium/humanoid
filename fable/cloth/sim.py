"""Thin wrappers around Newton 1.9.0 cloth solvers (accelerated environment only).

`Sim` builds one model from several flat cloth parts and steps it with either

  "vbd"      newton.solvers.SolverVBD   (vertex block descent, Neo-Hookean membrane, dihedral
             hinges, log-barrier self contact with Divide-and-Truncate, IPC friction)
  "style3d"  newton.solvers.SolverStyle3D (projective dynamics + PCG, Baraff-Witkin stretch,
             quadratic cotangent bending, penalty self contact without friction)

Mapping from `material.Fabric` (see material.py for the derivations):

  vbd      tri_ke = mu, tri_ka = lam (2D Lame, N/m); edge_ke = B / h_e per hinge, doubled on
           clamp-line hinges when `clamp_fix` is set
  style3d  tri_aniso_ke = (Y, Y, mu) (no Poisson coupling in that model); bending k = B / 3
           for every edge (the direction-dependent edge_aniso blend is overridden), doubled on
           clamp-line hinges

Static pins are zero-mass inactive particles in both solvers.  Driven particles are KINEMATIC
with `control.particle_target_q` in VBD; in Style3D (no kinematic support) they are zero-mass
particles whose positions are overwritten before each step.
"""
import time
from dataclasses import dataclass, field

import numpy as np

from . import mesh as meshes


_KERNELS = {}


def _kernels(wp):
    """Warp kernels are defined lazily so the module imports without Warp."""
    if not _KERNELS:
        @wp.kernel
        def drag(v: wp.array(dtype=wp.vec3), m: wp.array(dtype=float), rate: float,
                 f: wp.array(dtype=wp.vec3)):
            i = wp.tid()
            f[i] = f[i] - rate * m[i] * v[i]
        _KERNELS["drag"] = drag

        @wp.kernel
        def adapt(v: wp.array(dtype=wp.vec3), v_prev: wp.array(dtype=wp.vec3), a_f: wp.array(dtype=float),
                  m: wp.array(dtype=float), spring_of: wp.array(dtype=int), ghat: wp.vec3, gmag: float,
                  inv_dt: float, blend: float, distance: float, dead: float,
                  stiffness: wp.array(dtype=float), f: wp.array(dtype=wp.vec3)):
            # Adaptive split of gravity (the "adaptive initialisation" of the VBD paper, which the
            # Newton 1.9 solver does not implement): the low-passed, clamped acceleration of the
            # last step along gravity goes in as an external force (so it is part of the initial
            # iterate), the remainder stays a potential (anchor spring).  The total force is m g
            # in every case, so the minimiser of the step objective is unchanged.
            i = wp.tid()
            sp = spring_of[i]
            if sp < 0:
                return
            acc = wp.dot(v[i] - v_prev[i], ghat) * inv_dt
            a = a_f[i] + blend * (acc - a_f[i])
            a_f[i] = a
            # dead band: below `dead` g the split is purely potential (rest stays an exact fixed
            # point and numerical noise cannot switch the inertial path on)
            a = gmag * wp.clamp((a / gmag - dead) / (1.0 - 2.0 * dead), 0.0, 1.0)
            v_prev[i] = v[i]
            f[i] = f[i] + m[i] * a * ghat
            stiffness[sp] = m[i] * (gmag - a) / distance
        _KERNELS["adapt"] = adapt
    return _KERNELS


def _clamp_line(local, n, part):
    """Hinges whose two edge vertices are held while exactly one opposite vertex is free: half of
    the hinge strip lies inside the clamp, so its stiffness is doubled."""
    held = np.zeros(n, bool)
    held[np.asarray(part.fixed, int)] = True
    held[np.asarray(part.driven, int)] = True
    inner = (local[:, 0] >= 0) & (local[:, 1] >= 0)
    on_line = inner & held[local[:, 2]] & held[local[:, 3]]
    free0 = ~held[np.where(local[:, 0] >= 0, local[:, 0], 0)]
    free1 = ~held[np.where(local[:, 1] >= 0, local[:, 1], 0)]
    return on_line & (free0 ^ free1)


@dataclass
class Part:
    mesh: meshes.Mesh
    x: np.ndarray                      # (n, 3) initial positions
    fixed: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    driven: np.ndarray = field(default_factory=lambda: np.zeros(0, int))
    label: str = ""


class Sim:
    def __init__(self, solver, fabric, parts, *, dt, iterations, gravity=(0., 0., -9.81),
                 ground=None, boxes=(), self_contact=False, margin=None, gap=None,
                 contact_ke=1.0e3, contact_kd=1.0e-3, mu_self=None, mu_shape=None,
                 friction_epsilon=1.0e-3, tri_kd=0., edge_kd=0., clamp_fix=True,
                 device="cuda:0", linear_iterations=10, vb=48, eb=96, detect_every=0,
                 particle_radius=None, soft_gap=None, bend_scale=1., relaxation=0.85,
                 rest_exclusion=0., full_surface=False, s3d_radius=None, hinge_scale=None,
                 gravity_mode="inertia", anchor_distance=1.0e4, s3d_bend_factor=1. / 3.,
                 adapt_tau=2.0e-3, adapt_dead=0.1):
        import newton as nt
        import warp as wp
        self.nt, self.wp = nt, wp
        self.solver_name, self.fabric, self.parts = solver, fabric, parts
        self.dt, self.iterations = float(dt), int(iterations)
        self.device = wp.get_device(device)
        mu, lam = fabric.lame
        B = fabric.B * bend_scale
        margin = fabric.thickness if margin is None else margin
        gap = margin if gap is None else gap
        radius = .5 * margin if particle_radius is None else particle_radius
        self.margin, self.gap = margin, gap
        mu_self = fabric.mu_self if mu_self is None else mu_self
        # particle-shape friction is sqrt(soft_contact_mu * shape mu) in Newton
        mu_table = fabric.mu_table
        shape_mu = (mu_table ** 2 / mu_self if mu_self > 0. else 0.) if mu_shape is None else mu_shape
        self.mu_self, self.mu_table_effective = mu_self, float(np.sqrt(mu_self * shape_mu))

        # gravity_mode "spring" (VBD only): gravity becomes a potential inside the VBD objective,
        # realised as zero-rest-length springs of stiffness m g / D to one fixed anchor particle
        # D metres along the gravity direction.  Newton 1.9 VBD starts every step from the
        # inertial prediction x + v dt + g dt^2; with a stiff membrane the block sweeps do not
        # undo that kick, so the stock solver settles far from static equilibrium (bending is
        # lost).  With the potential form the true equilibrium is a fixed point of the step for
        # any iteration count.
        # gravity_mode "adaptive" keeps the springs but moves the part of gravity that the particle
        # actually followed in the previous step (clamped to [0, g], low-passed over `adapt_tau`)
        # into the inertial prediction, so free fall is exact as well; see the `adapt` kernel.
        self.gravity_mode = gravity_mode if solver == "vbd" else "inertia"
        self.gravity = np.array(gravity, float)
        spring_g = self.gravity_mode in ("spring", "adaptive") and np.linalg.norm(self.gravity) > 0.
        self.adaptive = spring_g and self.gravity_mode == "adaptive"
        self.adapt_tau, self.anchor_distance = float(adapt_tau), float(anchor_distance)
        self.adapt_dead = float(adapt_dead)
        b = nt.ModelBuilder(gravity=(0., 0., 0.) if spring_g else tuple(float(g) for g in gravity))
        if solver == "style3d":
            nt.solvers.SolverStyle3D.register_custom_attributes(b)
        cfg = b.default_shape_cfg
        cfg.ke, cfg.kd, cfg.mu = contact_ke, contact_kd, shape_mu
        if ground is not None:
            b.add_ground_plane(height=float(ground), cfg=cfg)
        for (cx, cy, cz, hx, hy, hz) in boxes:
            b.add_shape_box(body=-1, xform=wp.transform(wp.vec3(cx, cy, cz), wp.quat_identity()),
                            hx=hx, hy=hy, hz=hz, cfg=cfg)

        self.offsets, self.tri_offsets = [], []
        fixed_all, driven_all = [], []
        for part in parts:
            m = part.mesh
            start, tstart, estart = len(b.particle_q), len(b.tri_indices), len(b.edge_indices)
            self.offsets.append(start)
            self.tri_offsets.append(tstart)
            verts = np.asarray(part.x, float)
            if solver == "style3d":
                from newton.solvers import style3d
                style3d.add_cloth_mesh(
                    b, pos=wp.vec3(0., 0., 0.), rot=wp.quat_identity(), vel=wp.vec3(0., 0., 0.),
                    vertices=verts.tolist(), indices=m.tris.ravel().tolist(), density=fabric.rho,
                    panel_verts=m.uv.tolist(), panel_indices=m.tris.ravel().tolist(),
                    tri_aniso_ke=wp.vec3(fabric.Y, fabric.Y, mu),
                    edge_aniso_ke=wp.vec3(B, B, B), particle_radius=radius)
                # Style3D energy per hinge is 1/2 k (3 L^2 / (A0 + A1)) theta^2 = 1/2 (3 k) (L / h_e)
                # theta^2 for small angles, so k = B / 3 (verified against the elastica).
                e = np.array(b.edge_indices[estart:], np.int64)
                local = np.where(e >= 0, e - start, -1)
                w = np.full(len(local), s3d_bend_factor)
                if clamp_fix:
                    w = np.where(_clamp_line(local, m.n, part), 2. * w, w)
                for k, wk in enumerate(w):
                    b.edge_bending_properties[estart + k] = (float(B * wk), 0.)
            else:
                # rest geometry must be the flat material configuration: build flat, move after
                flat = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
                b.add_cloth_mesh(
                    pos=wp.vec3(0., 0., 0.), rot=wp.quat_identity(), scale=1., vel=wp.vec3(0., 0., 0.),
                    vertices=flat.tolist(), indices=m.tris.ravel().tolist(), density=fabric.rho,
                    tri_ke=mu, tri_ka=lam, tri_kd=tri_kd, edge_ke=1., edge_kd=edge_kd,
                    particle_radius=radius)
                e = np.array(b.edge_indices[estart:], np.int64)
                local = np.where(e >= 0, e - start, -1)
                w = meshes.hinge_weights(flat, local)
                if hinge_scale is not None:
                    w = w * hinge_scale(m, local)
                if clamp_fix:
                    w = np.where(_clamp_line(local, m.n, part), 2. * w, w)
                for k, wk in enumerate(w):
                    b.edge_bending_properties[estart + k] = (float(B * wk), float(edge_kd))
                for k in range(m.n):
                    b.particle_q[start + k] = wp.vec3(*verts[k])
            fixed_all += [start + int(i) for i in part.fixed]
            driven_all += [start + int(i) for i in part.driven]
        self.fixed = np.array(fixed_all, int)
        self.driven = np.array(driven_all, int)
        self.n = len(b.particle_q)          # cloth particles (the gravity anchor is appended after)
        self.total_mass = float(np.sum(b.particle_mass))
        self.anchor = None
        if spring_g:
            gn = float(np.linalg.norm(self.gravity))
            self.anchor = len(b.particle_q)
            b.add_particle(pos=tuple(float(v) for v in self.gravity / gn * anchor_distance),
                           vel=(0., 0., 0.), mass=0., radius=1e-4)
            b.particle_flags[self.anchor] = int(b.particle_flags[self.anchor]) & ~int(nt.ParticleFlags.ACTIVE)
            held = set(fixed_all)       # driven particles keep their weight for a later release
            spring_of = np.full(self.n, -1, np.int32)
            for i in range(self.n):
                if i in held or b.particle_mass[i] <= 0.:
                    continue
                spring_of[i] = len(b.spring_stiffness)
                b.add_spring(i, self.anchor, float(b.particle_mass[i]) * gn / anchor_distance, 0., 0.)
                b.spring_rest_length[-1] = 0.
            self._spring_of = spring_of
        for i in self.fixed:
            b.particle_flags[i] = int(b.particle_flags[i]) & ~int(nt.ParticleFlags.ACTIVE)
            b.particle_mass[i] = 0.
        for i in self.driven:
            if solver == "vbd":
                b.particle_flags[i] = int(b.particle_flags[i]) | int(nt.ParticleFlags.KINEMATIC)
            else:
                b.particle_flags[i] = int(b.particle_flags[i]) & ~int(nt.ParticleFlags.ACTIVE)
                b.particle_mass[i] = 0.
        if solver == "vbd":
            b.color(include_bending=True)
        model = b.finalize(device=self.device)
        model.soft_contact_ke = contact_ke
        model.soft_contact_kd = contact_kd
        model.soft_contact_mu = mu_self
        self.model = model
        self.colors = len(model.particle_color_groups) if solver == "vbd" else 0
        self.tris = model.tri_indices.numpy().astype(np.int64)
        has_shapes = ground is not None or len(boxes) > 0
        self.pipe = None
        self.contacts = None
        if solver == "vbd":
            kw = {}
            if has_shapes:
                self.pipe = nt.CollisionPipeline(
                    model, broad_phase="nxn", soft_contact_gap=(gap if soft_gap is None else soft_gap),
                    enable_rigid_soft_full_surface_contact=full_surface)
                kw["collision_pipeline"] = self.pipe
            if detect_every > 0:
                S = nt.solvers.SolverVBD
                slot = S.CollisionSlot.SOFT_SELF_CONTACT
                kw["collision_frequency"] = {slot: int(detect_every)}
                kw["collision_frequency_type"] = {slot: S.CollisionFrequencyType.ITERATIONS}
            self.solver = nt.solvers.SolverVBD(
                model, iterations=self.iterations, friction_epsilon=friction_epsilon,
                particle_enable_self_contact=bool(self_contact),
                particle_self_contact_margin=margin, particle_self_contact_gap=gap,
                particle_vertex_contact_buffer_size=vb, particle_edge_contact_buffer_size=eb,
                particle_rest_shape_contact_exclusion_radius=rest_exclusion,
                dat_conservative_bound_relaxation=relaxation, **kw)
        elif solver == "style3d":
            self.solver = nt.solvers.SolverStyle3D(
                model, config=nt.solvers.SolverStyle3D.Config(
                    iterations=self.iterations, linear_iterations=int(linear_iterations)))
            col = self.solver.collision
            col.friction_epsilon = friction_epsilon
            if s3d_radius is not None or margin is not None:
                col.radius = float(.5 * margin if s3d_radius is None else s3d_radius)
                col.rebuild_bvh(model.particle_q)
            if not self_contact:
                col.stiff_vf = col.stiff_ee = col.stiff_ef = 0.
            self.pipe = nt.CollisionPipeline(model, broad_phase="nxn",
                                             soft_contact_gap=(gap if soft_gap is None else soft_gap))
            self.contacts = self.pipe.contacts()
        else:
            raise ValueError(solver)
        self.a, self.b = model.state(), model.state()
        self.control = model.control()
        self.time = 0.
        self.steps = 0
        self.wall = 0.
        self._graph = None
        self._targets = None
        if len(self.driven):
            self._targets = model.particle_q.numpy().copy()
            if solver == "vbd":
                self.control.particle_target_q = wp.array(self._targets, dtype=wp.vec3, device=self.device)
        self.x0 = model.particle_q.numpy().astype(np.float64)[:self.n]
        if self.adaptive:
            gn = float(np.linalg.norm(self.gravity))
            self._ghat = wp.vec3(*(self.gravity / gn))
            self._gmag = gn
            self._spring_of = wp.array(self._spring_of, dtype=int, device=self.device)
            self._v_prev = wp.zeros(self.n, dtype=wp.vec3, device=self.device)
            self._a_f = wp.zeros(self.n, dtype=float, device=self.device)
        self.external = None
        self.drag = 0.     # mass-proportional viscous drag rate [1/s]; set before the first step

    # ------------------------------------------------------------------ stepping
    def _one(self, a, b):
        a.clear_forces()
        if self.external is not None:
            self.wp.copy(a.particle_f, self.external)
        if self.drag > 0.:
            self.wp.launch(_kernels(self.wp)["drag"], dim=self.n, device=self.device,
                           inputs=[a.particle_qd, self.model.particle_mass, float(self.drag)],
                           outputs=[a.particle_f])
        if self.adaptive:
            self.wp.launch(_kernels(self.wp)["adapt"], dim=self.n, device=self.device,
                           inputs=[a.particle_qd, self._v_prev, self._a_f, self.model.particle_mass,
                                   self._spring_of, self._ghat, self._gmag, 1. / self.dt,
                                   min(1., self.dt / self.adapt_tau), self.anchor_distance,
                                   self.adapt_dead],
                           outputs=[self.model.spring_stiffness, a.particle_f])
        if self.solver_name == "vbd":
            self.solver.step(a, b, self.control, None, self.dt)
        else:
            self.pipe.collide(a, self.contacts)
            self.solver.step(a, b, self.control, self.contacts, self.dt)

    def _pair(self):
        self._one(self.a, self.b)
        self._one(self.b, self.a)

    def capture(self):
        """Capture two steps as a CUDA graph (state allocation returns to `a`)."""
        wp = self.wp
        if self.device.is_cuda and self._graph is None:
            self._pair()           # one uncaptured pair to size every buffer
            self.steps += 2
            self.time += 2 * self.dt
            with wp.ScopedCapture(device=self.device) as cap:
                self._pair()
            self._graph = cap.graph
            self.steps += 2
            self.time += 2 * self.dt

    def step(self, n, graph=True):
        """Advance n steps (rounded up to even).  Returns wall seconds (device synchronised)."""
        wp = self.wp
        n = int(n + (n % 2))
        if graph and self.device.is_cuda and self._graph is None:
            self.capture()
        wp.synchronize_device(self.device)
        t0 = time.perf_counter()
        for _ in range(n // 2):
            if graph and self._graph is not None:
                wp.capture_launch(self._graph)
            else:
                self._pair()
        wp.synchronize_device(self.device)
        w = time.perf_counter() - t0
        self.steps += n
        self.time += n * self.dt
        self.wall += w
        return w

    # ------------------------------------------------------------------ state access
    def x(self, part=None):
        q = self.a.particle_q.numpy().astype(np.float64)[:self.n]
        return q if part is None else q[self.span(part)]

    def v(self, part=None):
        q = self.a.particle_qd.numpy().astype(np.float64)[:self.n]
        return q if part is None else q[self.span(part)]

    def span(self, part):
        s = self.offsets[part]
        return slice(s, s + self.parts[part].mesh.n)

    def tri_span(self, part):
        s = self.tri_offsets[part]
        return slice(s, s + len(self.parts[part].mesh.tris))

    def zero_velocity(self):
        self.a.particle_qd.zero_()
        if self.adaptive:
            self._v_prev.zero_()
            self._a_f.zero_()

    def set_targets(self, global_idx, pos):
        """Move driven particles.  Graph-safe: the device array is updated in place."""
        wp = self.wp
        self._targets[global_idx] = pos
        if self.solver_name == "vbd":
            self.control.particle_target_q.assign(self._targets)
        else:
            q = self.a.particle_q.numpy()
            q[global_idx] = pos
            self.a.particle_q.assign(q)

    def set_force(self, f):
        """External per-particle force [N], held until changed (None clears)."""
        wp = self.wp
        if f is None:
            self.external = None
        elif self.external is None:
            self.external = wp.array(np.asarray(f, np.float32), dtype=wp.vec3, device=self.device)
            self._graph = None       # the copy must be part of the captured graph
        else:
            self.external.assign(np.asarray(f, np.float32))

    def set_gravity(self, g):
        if self.anchor is not None:
            raise RuntimeError("gravity is fixed at construction in spring mode")
        self.model.set_gravity(tuple(float(v) for v in g))
        self.solver.notify_model_changed(self.nt.ModelFlags.MODEL_PROPERTIES)

    def strain(self, part=0):
        """Per-triangle principal strains of one part, (m, 2), largest first."""
        return meshes.strain(self.x(part), self.parts[part].mesh)

    def self_contact_stats(self):
        """Peak candidate counts against buffer sizes (overflow means dropped pairs)."""
        if self.solver_name != "vbd" or not getattr(self.solver, "particle_enable_self_contact", False):
            return {}
        info = self.solver.trimesh_collision_info
        out = {}
        for tag in ("vertex_colliding_triangles", "edge_colliding_edges"):
            cnt = getattr(info, tag + "_count", None)
            size = getattr(info, tag + "_buffer_sizes", None)
            if cnt is None or size is None:
                continue
            c, s = cnt.numpy(), size.numpy()
            out[tag] = dict(max=int(c.max()) if len(c) else 0, capacity=int(s.max()) if len(s) else 0,
                            overflow=int((c > s).sum()))
        return out
