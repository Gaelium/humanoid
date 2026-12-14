"""Round-2 tests beyond the round-1 gates: towel half fold with a slack-aware path, gripper
pads, table edge, Cusick drape and cantilever test of published fabrics.  Run through
`python -m fable.cloth.bench2 <towel|pads|edge|drape|peirce> ...` (see bench2.py).
Evaluation class M (simulation only).
"""
import math
import os
import time

import numpy as np

from . import audit, drape as drapes, edgeref, elastica, fabricdata, foldpath, ipn, material, mesh as meshes
from . import bench2
from .bench import strip


# --------------------------------------------------------------------------- towel half fold


def towel(pitch=.005, dt=2e-3, speed=.1, path="slack", fabric=material.COTTON, lx=.5, ly=.3, a=.04,
          kind="hex0", t_settle=.1, t_hold=.1, t_after=.5, watch=None, audit_every=.25, drag=2., **kw):
    """Half fold of a towel lying on the table: the 10 mm band along the short edge x = lx is
    driven along `path` ("slack" catenary path, "polar", or the round-1 "rigid" rotation) with a
    smoothstep time law of mean speed `speed`, held, released, and the towel rests.
    The band is an ideal grasp (kinematic vertices): assisted, no pad, cannot slip."""
    h = pitch
    m = meshes.make(kind, lx, ly, h)
    z0 = 5e-4
    x0 = m.xyz(origin=(0., 0., z0))
    band = np.nonzero(m.uv[:, 0] >= lx - .01 - 1e-9)[0]
    t_build = time.perf_counter()
    s = ipn.Solver([ipn.Part(m, x0, driven=band)], fabric, dt=dt, drag=drag, device=bench2.DEVICE,
                   self_contact=True, shapes=[bench2.table_shape(fabric)], **kw)
    t_build = time.perf_counter() - t_build
    hf = foldpath.HalfFold(lx, band=.01, kind=path, a=a, z0=z0, z_top=z0 + s.dhat)
    ph = bench2.Phases(s, watch, audit_every=audit_every)
    energies = []

    def energy(note):
        e = s.energy_parts()
        e["t"], e["note"] = s.time, note
        energies.append(e)
    energy("start")
    ph.run(t_settle, note="settle")
    energy("settled")
    T = hf.length / speed
    xb = x0[band]
    emax = dict(membrane=0., kinetic=0.)

    def track(_):
        if s.steps % 10 == 0:
            e = s.energy_parts()
            emax["membrane"] = max(emax["membrane"], e["membrane"])
            emax["kinetic"] = max(emax["kinetic"], e["kinetic"])
    ph.run(T, path=lambda u: hf.band_positions(foldpath.smoothstep(u), xb), idx=band, note="carry", each=track)
    energy("carried")
    end = hf.band_positions(1., xb)
    ph.run(t_hold, path=lambda u: end, idx=band, note="hold")
    energy("held")
    z_before = float(s.x()[:, 2].max())
    s.set_kinematic(band, False)
    emax_after = dict(membrane=0., kinetic=0.)

    def track_after(_):
        if s.steps % 5 == 0:
            e = s.energy_parts()
            emax_after["membrane"] = max(emax_after["membrane"], e["membrane"])
            emax_after["kinetic"] = max(emax_after["kinetic"], e["kinetic"])
    ph.run(t_after, note="released", each=track_after)
    energy("end")
    x = s.x()
    px, py = np.meshgrid(np.arange(x[:, 0].min() + .005, x[:, 0].max(), .01),
                         np.arange(x[:, 1].min() + .005, x[:, 1].max(), .01))
    probes = np.stack((px.ravel() + .0003, py.ravel() + .0002), 1)
    order = audit.facing_order(x, s.tris, probes)
    align = foldpath.edge_alignment(x, m.uv, lx, ly)
    lower = m.uv[:, 0] <= lx / 2. - .03
    drag_lower = float(np.linalg.norm((x - x0)[lower, :2], axis=1).max())
    total_wall = sum(p["wall_s"] for p in ph.log)
    total_sim = sum(p["sim_s"] for p in ph.log)
    weight_cm = fabric.rho * lx * ly * 9.81 * .01
    carry = next(p for p in ph.log if p["phase"] == "carry")
    rel = next(p for p in ph.log if p["phase"] == "released")
    e_held, e_end = energies[-2], energies[-1]
    mech = lambda e: e["membrane"] + e["bending"] + e["gravity"] + e["kinetic"]
    thrown = rel["z_max_mm"] * 1e-3 - z_before
    row = dict(config="ipn", path=path, kind=kind, pitch_mm=h * 1e3, dt=dt, speed=speed, a=a, t_fold=T,
               path_length=hf.length, triangles=len(m.tris), build_s=t_build, phases=ph.log,
               sim_s=total_sim, wall_s=total_wall, est_20s_fold_min=20. * total_wall / total_sim / 60.,
               wall_per_sim_carry=carry["wall_per_sim"],
               max_crossings=int(ph.worst), audits=ph.audits, final_crossings=int(bench2._audit(s)),
               probes=order["probes"], probes_by_hits=order["by_hits"], layered_probes=order["layered"],
               order_ok=order["ok"], order_violations=order["violations"], first_bad=order["first_bad"],
               edge_alignment=align, lower_half_drag_mm=drag_lower * 1e3,
               footprint_mm=[float(x[:, 0].min()) * 1e3, float(x[:, 0].max()) * 1e3],
               peak_strain_run=ph.peak_strain, peak_strain_carry=carry["strain"],
               peak_strain_after=rel["strain"], peak_strain_final=float(np.abs(s.strain()).max()),
               peak_speed=float(max(p["v_max"] for p in ph.log)),
               z_before_release_mm=z_before * 1e3, z_max_after_release_mm=rel["z_max_mm"],
               thrown_mm=thrown * 1e3, loop_height_mm=float(x[:, 2].max()) * 1e3,
               energies=energies, membrane_energy_peak_J=emax["membrane"], kinetic_energy_peak_carry_J=emax["kinetic"],
               kinetic_energy_peak_after_J=emax_after["kinetic"], weight_times_1cm_J=weight_cm,
               energy_change_after_release_J=mech(e_end) - mech(e_held),
               energy_drift_rel=(mech(e_end) - mech(e_held)) / weight_cm,
               membrane_peak_over_weight_cm=emax["membrane"] / weight_cm, **bench2.cost(s))
    row["gate_G6"] = dict(crossings=row["max_crossings"] == 0 and row["final_crossings"] == 0,
                          order=order["violations"] == 0 and order["layered"] > 0,
                          strain=row["peak_strain_run"] < .02, not_thrown=thrown <= .005,
                          clean=s.stats["kin_blocked"] == 0 and s.stats["ls_fail"] == 0)
    row["gate_G6"]["all"] = all(row["gate_G6"].values())
    np.save(os.path.join(bench2.OUT, "towel_%s_p%g_dt%g_v%g.npy" % (path, h * 1e3, dt * 1e3, speed)), x)
    return [row]


# --------------------------------------------------------------------------- gripper pads


PADS = dict(wide=(.104, .044), slim=(.048, .044))      # pad face: along the strip width x, along z


def pads(pad="wide", pitch=.0025, dt=2e-3, fabric=material.COTTON, mu=.8, width=.06, length=.12, load=0.,
         n_start=1.5, watch=None, close_speed=.02, lift=.05, lift_speed=.1, step_frac=.05, t_step=.25, **kw):
    """Two parallel rigid pads close on a strip hanging in the x-z plane.

    Sequence: the strip is presented by a held top row; the pads close at `close_speed` under
    position control until the summed normal force reaches the limit n_start * N_c with
    N_c = (W + load) / (2 mu) the Coulomb value; the top row is released (hold, 0.3 s); an optional
    pull `load` [N] is ramped on the bottom 5 mm; the pads lift 50 mm at 0.1 m/s and hold; then
    the force limit is lowered by step_frac * N_c every t_step until the strip slips (relative
    speed above 2 eps_v and position lost by more than 1 mm).  Gap control: one secant step per
    time step on the measured force, clipped to close_speed."""
    h = pitch
    fx, fz = PADS[pad]
    m = meshes.make("hex0", width, length, h)
    u, v = m.uv[:, 0], m.uv[:, 1]
    x0 = np.stack((u - width / 2., np.zeros(m.n), -v), 1)
    top = np.nonzero(v <= .003 + 1e-9)[0]
    thick, rad = .008, .002
    zc = -.005 - fz / 2.
    gap = .006
    dh = 5e-4

    def pad_pos(g, z):
        return [(0., +(g / 2. + thick / 2.), z), (0., -(g / 2. + thick / 2.), z)]
    shapes = [ipn.Shape(ipn.BOX, pos=p, half=(fx / 2., thick / 2., fz / 2.), radius=rad, mu=mu, dhat=dh, K=1e4)
              for p in pad_pos(gap, zc)]
    s = ipn.Solver([ipn.Part(m, x0, driven=top)], fabric, dt=dt, drag=2., device=bench2.DEVICE, shapes=shapes, **kw)
    area = m.lumped_area()
    W = fabric.rho * 9.81 * float(area.sum())
    Nc = (W + load) / (2. * mu)
    inside = (np.abs(x0[:, 0]) <= fx / 2. - rad) & (np.abs(x0[:, 2] - zc) <= fz / 2. - rad)
    state = dict(gap=gap, z=zc, limit=n_start * Nc, k=5e3, last=None)
    log = []

    def control():
        f = s.shape_force()
        N = .5 * float(f[0] + f[1])
        g = state["gap"]
        if state["last"] is not None:
            g0, N0 = state["last"]
            if abs(g - g0) > 1e-9 and abs(N - N0) > 1e-12:
                state["k"] = min(max(abs((N - N0) / (g - g0)), 50.), 1e6)
        state["last"] = (g, N)
        if N <= 0.:
            dg = -close_speed * dt
        else:
            dg = float(np.clip(.5 * (N - state["limit"]) / state["k"], -close_speed * dt, close_speed * dt))
        state["gap"] = max(g + dg, 1e-5)
        for i, p in enumerate(pad_pos(state["gap"], state["z"])):
            s.set_shape(i, pos=p)
        return N

    def rel_z():
        x = s.x()
        return float((x[inside, 2] - x0[inside, 2]).mean() - (state["z"] - zc))

    def phase(duration, note, each=None, stop=None):
        t0 = s.time
        while s.time - t0 < duration - 1e-9:
            if each is not None:
                each(min(1., (s.time - t0 + dt) / duration))
            N = control()
            s.step()
            if stop is not None and stop():
                break
        f = s.shape_force()
        x = s.x()
        log.append(dict(phase=note, t=s.time, gap_mm=state["gap"] * 1e3, N_each=[float(f[0]), float(f[1])],
                        limit=state["limit"], rel_z_mm=rel_z() * 1e3, strain=float(np.abs(s.strain()).max()),
                        v_max=float(np.abs(s.v()).max()), z_min_mm=float(x[:, 2].min()) * 1e3,
                        y_max_mm=float(np.abs(x[inside, 1]).max()) * 1e3))
        if watch:
            watch.check()
    phase(.6, "close")
    s.set_kinematic(top, False)
    phase(.3, "hold")
    hold_slip = rel_z()
    f = np.zeros((s.n, 3))
    if load > 0.:
        bottom = v >= length - .005 - 1e-9
        f[bottom, 2] = -load * area[bottom] / area[bottom].sum()
        phase(.3, "load", each=lambda a: s.set_force(f * a))
        s.set_force(f)
    z_lift0 = state["z"]

    def lifting(a):
        state["z"] = z_lift0 + lift * foldpath.smoothstep(a)
    phase(lift / lift_speed * 1.5, "lift", each=lifting)
    phase(.3, "lifted")
    lift_slip = rel_z() - hold_slip
    # slip threshold: lower the limit in steps
    slip_at, levels = None, []
    frac = n_start
    while frac > .3:
        frac -= step_frac
        state["limit"] = frac * Nc
        z0r = rel_z()
        t0 = s.time
        phase(t_step, "limit %.2f" % frac)
        z1 = rel_z()
        phase(.05, "limit %.2f tail" % frac)
        z2 = rel_z()
        speed = (z1 - z2) / .05
        fN = s.shape_force()
        levels.append(dict(frac=frac, N=.5 * float(fN[0] + fN[1]), slide_mm=(z0r - z2) * 1e3, speed=speed))
        if speed > 2. * s.eps_v and (hold_slip - z2) > 1e-3:
            slip_at = frac
            break
    # the last level that still held
    held = [l["frac"] for l in levels if not (l["speed"] > 2. * s.eps_v)]
    # normal force at the slipping level = the commanded limit (the force read after the strip
    # has left the pads is zero and says nothing); at the last holding level = the measured force
    N_slip = slip_at * Nc if slip_at is not None else float("nan")
    N_hold = min((l["N"] for l in levels if l["frac"] in held), default=float("nan"))
    thr = .5 * (N_slip + N_hold) if slip_at is not None and held else float("nan")
    return [dict(config="ipn", pad=pad, pad_face_mm=[fx * 1e3, fz * 1e3], pitch_mm=h * 1e3, dt=dt, mu_pad=mu,
                 strip_mm=[width * 1e3, length * 1e3], weight_N=W, load_N=load, N_coulomb=Nc,
                 contact_vertices=int(inside.sum()), hold_slip_mm=hold_slip * 1e3, lift_slip_mm=lift_slip * 1e3,
                 slip_at_fraction=slip_at, last_hold_fraction=min(held) if held else None,
                 N_at_slip=N_slip, N_last_hold=N_hold, threshold_N=thr,
                 threshold_over_coulomb=thr / Nc if thr == thr else None,
                 mu_eff=(W + load) / (2. * thr) if thr == thr else None,
                 levels=levels, phases=log, peak_strain=max(p["strain"] for p in log), **bench2.cost(s))]


# --------------------------------------------------------------------------- table edge


def edge(pitch=.0025, dt=2e-3, fabric=material.COTTON, overhang=.05, on_table=.15, width=.1, radius=.003,
         mode="pinned", watch=None, **kw):
    """A sheet lying on a table with `overhang` beyond a rounded edge drapes under gravity.
    mode "pinned": the far 5 mm are held and the table is frictionless (unique equilibrium,
    compared with the float64 planar reference `edgeref`); mode "friction": nothing is held,
    table mu from the fabric, the sheet may slide."""
    h = pitch
    m = meshes.make("hex0", on_table + overhang, width, h, x0=-on_table)
    dh, K = 5e-4, 1e4
    zr = edgeref.resting_height(fabric.rho, K, dh)
    x0 = m.xyz(origin=(0., 0., zr))
    held = np.nonzero(m.uv[:, 0] <= -on_table + .005 + 1e-9)[0] if mode == "pinned" else np.zeros(0, int)
    mu = 0. if mode == "pinned" else fabric.mu_table
    shape = ipn.Shape(ipn.EDGE, pos=(0., 0., 0.), radius=radius, mu=mu, dhat=dh, K=K)
    s = ipn.Solver([ipn.Part(m, x0, fixed=held)], fabric, dt=dt, drag=4., device=bench2.DEVICE, shapes=[shape],
                   clamp_fix=False, **kw)
    t0 = time.perf_counter()
    # dynamic fall with drag, then a quasi-static polish
    while s.time < 1.5 - 1e-9:
        s.step()
    steps = s.settle(max_steps=200) if mode == "pinned" else 0
    if mode != "pinned":
        while s.time < 3. - 1e-9:
            s.step()
    wall = time.perf_counter() - t0
    x = s.x()
    mid = np.abs(m.uv[:, 1] - width / 2.) <= .6 * h
    order = np.argsort(m.uv[mid, 0])
    prof_s = m.uv[mid, 0][order]
    prof = x[mid][order][:, [0, 2]]
    tip = m.uv[:, 0] >= overhang - 1e-9
    C = fabric.Y / (1. - fabric.nu ** 2)
    ref = edgeref.EdgeSheet(on_table, overhang, 5e-4, fabric.rho, fabric.B, C, radius=radius, K=K, dhat=dh)
    p = ref.solve()
    rs = edgeref.summary(ref, p)
    # distance between the 3D mid-line profile and the reference at the same material coordinate
    rx = np.interp(prof_s, ref.s, p[:, 0])
    rz = np.interp(prof_s, ref.s, p[:, 1])
    dist = np.hypot(prof[:, 0] - rx, prof[:, 1] - rz)
    tip_mid = prof[-1]
    cl = elastica.cantilever(overhang, fabric.bend_length)
    on = m.uv[:, 0] < 0.
    return [dict(config="ipn", mode=mode, pitch_mm=h * 1e3, overhang_mm=overhang * 1e3, on_table_mm=on_table * 1e3,
                 width_mm=width * 1e3, edge_radius_mm=radius * 1e3, mu=mu,
                 tip_x_mm=float(x[tip, 0].mean()) * 1e3, tip_z_mm=float(x[tip, 2].mean()) * 1e3,
                 tip_mid_x_mm=float(tip_mid[0]) * 1e3, tip_mid_z_mm=float(tip_mid[1]) * 1e3,
                 ref_tip_x_mm=rs["tip_x_mm"], ref_tip_z_mm=rs["tip_z_mm"],
                 tip_error_mm=float(math.hypot(tip_mid[0] * 1e3 - rs["tip_x_mm"], tip_mid[1] * 1e3 - rs["tip_z_mm"])),
                 tip_error_width_mean_mm=float(math.hypot(x[tip, 0].mean() * 1e3 - rs["tip_x_mm"],
                                                          x[tip, 2].mean() * 1e3 - rs["tip_z_mm"])),
                 profile_rms_mm=float(np.sqrt((dist ** 2).mean())) * 1e3, profile_max_mm=float(dist.max()) * 1e3,
                 max_lift_mm=float(x[on, 2].max() - zr) * 1e3, ref_max_lift_mm=rs["max_lift_mm"],
                 ref_lift_at_mm=rs["lift_at_mm"], ref_residual=rs["residual"], ref_min_gap_mm=rs["min_gap_mm"],
                 clamped_elastica_tip_mm=[cl["reach"] * 1e3, -cl["drop"] * 1e3 + zr * 1e3],
                 slide_mm=float((x - x0)[on, 0].mean()) * 1e3, min_gap_note="vertex-only contact",
                 peak_strain=float(np.abs(s.strain()).max()), vmax_end=float(np.abs(s.v()).max()),
                 settle_steps=steps, wall_s=wall, **bench2.cost(s))]


# --------------------------------------------------------------------------- published fabrics


def peirce(code, direction=0, pitch=.0025, width=.025, watch=None, **kw):
    """Cantilever test (ASTM D1388 / BS 3356 reading) of a published fabric: find the overhang at
    which the chord from the clamp edge to the tip makes 41.5 deg; bending length = overhang / 2.
    The strip is cut along `direction` (0 warp, 1 weft) and uses that direction's own measured
    bending rigidity and the fabric's weight (isotropic strip model)."""
    f = fabricdata.PETRAK_2021[code]
    c_in = f.bending_length(direction)
    fab = material.Fabric(code, f.rho, c_in, f.stiffness(direction), 0., 1e-3, .4, .5)

    def chord(L):
        m, fixed, tip, L_act = strip("hex0", L, width, pitch, .01, 0.)
        s = ipn.Solver([ipn.Part(m, m.xyz(), fixed=fixed)], fab, dt=1e-2, device=bench2.DEVICE, **kw)
        s.settle()
        x = s.x()
        return math.degrees(math.atan2(-x[tip, 2].mean(), x[tip, 0].mean())), L_act
    lo, hi = 1.2 * c_in, 3.2 * c_in
    pts = []
    for _ in range(7):
        mid = .5 * (lo + hi)
        ang, L_act = chord(mid)
        pts.append((L_act, ang))
        if ang < 41.5:
            lo = mid
        else:
            hi = mid
    pts.sort()
    L415 = float(np.interp(41.5, [p[1] for p in pts], [p[0] for p in pts]))
    # the exact heavy elastica gives the overhang at which the chord is 41.5 deg
    a, b = 1.5 * c_in, 3. * c_in
    for _ in range(18):
        mid = .5 * (a + b)
        if elastica.cantilever(mid, c_in, 400)["chord_deg"] < 41.5:
            a = mid
        else:
            b = mid
    return [dict(config="ipn", fabric=code, direction=("warp", "weft")[direction], pitch_mm=pitch * 1e3,
                 bending_rigidity_uNm=f.bend[direction], weight_gm2=f.weight, c_input_mm=c_in * 1e3,
                 overhang_41p5_mm=L415 * 1e3, c_test_mm=L415 / 2. * 1e3, c_test_over_input=L415 / 2. / c_in,
                 overhang_elastica_mm=.5 * (a + b) * 1e3, c_elastica_reading_over_input=.25 * (a + b) / c_in,
                 points=pts)]


def drape(code, pitch=.005, dt=4e-3, model="ortho", self_contact=False, t_end=3., seed=0, watch=None,
          shear_scale=1., **kw):
    """Cusick drape test of a published fabric with its own measured inputs.

    model "ortho": orthotropic membrane (C11, C22 from E100 warp / weft, G = FAST shear rigidity,
    C12 = 0) and orthotropic hinge bending (warp / weft rigidity); "iso-bend": the same membrane
    with the mean bending rigidity; "isotropic": the round-1 kind of model, Y = geometric mean of
    the two secant stiffnesses, nu = 0.3 (shear modulus Y / 2.6), mean bending rigidity."""
    f = fabricdata.PETRAK_2021[code]
    R1, R2 = fabricdata.CUSICK_DISC_RADIUS, fabricdata.CUSICK_SAMPLE_RADIUS
    m = drapes.disc_mesh(R2, pitch, R1)
    rad = np.hypot(m.uv[:, 0], m.uv[:, 1])
    held = np.nonzero(rad <= R1 + 1e-9)[0]
    Bu, Bv = f.bend[0] * 1e-6, f.bend[1] * 1e-6
    scale = None
    if model == "ortho":
        fab = fabricdata.ortho(code)
        fab = ipn.Ortho(code, fab.rho, fab.C11, fab.C22, fab.C12, fab.G * shear_scale, Bu)
        scale = ipn.hex0_bend_scale(Bu, Bv)
    elif model == "iso-bend":
        o = fabricdata.ortho(code)
        fab = ipn.Ortho(code, o.rho, o.C11, o.C22, o.C12, o.G * shear_scale, .5 * (Bu + Bv))
    elif model == "isotropic":
        Y = math.sqrt(f.stiffness(0) * f.stiffness(1))
        c = ((.5 * (Bu + Bv)) / (f.rho * 9.81)) ** (1. / 3.)
        fab = material.Fabric(code, f.rho, c, Y, .3, 1e-3, .4, .5)
    else:
        raise ValueError(model)
    rng = np.random.default_rng(seed)
    x0 = np.concatenate((m.uv, np.zeros((m.n, 1))), 1)
    # a small smooth out-of-plane perturbation outside the disc (amplitude 0.2 mm) breaks symmetry
    ang = np.arctan2(m.uv[:, 1], m.uv[:, 0])
    pert = np.zeros(m.n)
    for k in range(2, 9):
        pert += rng.standard_normal() * np.cos(k * ang + rng.uniform(0., 2. * math.pi))
    x0[:, 2] = 2e-4 * pert * np.clip((rad - R1) / (R2 - R1), 0., 1.) / np.sqrt(7.)
    s = ipn.Solver([ipn.Part(m, x0, fixed=held, bend_scale=scale)], fab, dt=dt, drag=3., device=bench2.DEVICE,
                   self_contact=self_contact, mu_self=.3, **kw)
    t0 = time.perf_counter()
    hist = []
    while s.time < t_end - 1e-9:
        s.step()
        if s.steps % 25 == 0:
            hist.append((round(s.time, 3), drapes.drape_coefficient(s.x(), m.tris, R1, R2, 1e-3)))
            if watch:
                watch.check()
    steps = s.settle(max_steps=120, tol_v=1e-4)
    wall = time.perf_counter() - t0
    x = s.x()
    d = drapes.descriptors(x, m, R1, R2)
    crossings = bench2._audit(s)
    np.save(os.path.join(bench2.OUT, "drape_%s_%s_p%g_s%d.npy" % (code, model, pitch * 1e3, seed)), x)
    return [dict(config="ipn", fabric=code, model=model, pitch_mm=pitch * 1e3, dt=dt, seed=seed,
                 self_contact=self_contact, shear_scale=shear_scale, weight_gm2=f.weight, bend_uNm=list(f.bend),
                 shear_Nm=f.shear, e100=list(f.e100), measured_dc=f.drape, predicted_dc=d["drape_coefficient"],
                 error=d["drape_coefficient"] - f.drape, folds=d["folds"], crossings=int(crossings),
                 edge_radius_mm=[d["edge_radius_min_mm"], d["edge_radius_max_mm"]],
                 edge_drop_mm=[d["edge_drop_mean_mm"], d["edge_drop_max_mm"]],
                 dc_history=hist[-8:], settle_steps=steps, peak_strain=float(np.abs(s.strain()).max()),
                 wall_s=wall, **bench2.cost(s))]


def energy(dt, pitch=.0025, fabric=material.COTTON, L=.05, width=.02, clamp=.01, t_end=.3, watch=None, **kw):
    """Energy balance of the undamped release test (no drag, no contact): implicit Euler can only
    lose mechanical energy; the loss is the numerical damping of the time step."""
    m, fixed, tip, L_act = strip("hex0", L, width, pitch, clamp, 0.)
    s = ipn.Solver([ipn.Part(m, m.xyz(), fixed=fixed)], fabric, dt=dt, device=bench2.DEVICE, **kw)
    tot = lambda e: e["membrane"] + e["bending"] + e["gravity"] + e["kinetic"]
    e0 = s.energy_parts()
    E0 = tot(e0)
    hist, gain = [], 0.
    prev = E0
    while s.time < t_end - 1e-12:
        s.step()
        e = s.energy_parts()
        E = tot(e)
        gain = max(gain, E - prev)
        prev = E
        hist.append((s.time, E - E0, e["kinetic"], e["gravity"] - e0["gravity"]))
    hist = np.array(hist)
    released = float(-hist[:, 3].min())                      # largest gravitational energy released [J]
    at = lambda t: float(np.interp(t, hist[:, 0], hist[:, 1]))
    return [dict(config="ipn", pitch_mm=pitch * 1e3, dt=dt, released_J=released,
                 loss_at_75ms_rel=-at(.075) / released, loss_at_150ms_rel=-at(.15) / released,
                 loss_at_300ms_rel=-at(.3) / released, largest_step_gain_rel=gain / released,
                 kinetic_peak_rel=float(hist[:, 2].max()) / released, **bench2.cost(s))]


def dispatch(a, h, dt, kw, watch):
    if a.test == "energy":
        return energy(dt, h, watch=watch, **kw)
    if a.test == "towel":
        return towel(h, dt, a.speed, a.path, watch=watch, **kw)
    if a.test == "pads":
        return pads(a.pad, h, dt, watch=watch, **kw)
    if a.test == "edge":
        return edge(h, dt, watch=watch, **kw)
    if a.test == "peirce":
        rows = []
        for d in (0, 1):
            rows += peirce(a.fabric, d, h, watch=watch, **kw)
        return rows
    if a.test == "drape":
        return drape(a.fabric, h, dt, watch=watch, **kw)
    raise SystemExit("unknown test " + a.test)
