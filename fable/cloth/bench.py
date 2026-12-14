"""Qualification tests for implicit GPU cloth solvers (accelerated environment).

    source scripts/gpu-env.sh ; export PYTHONPATH=$PWD
    "$GPU_PYTHON" -m fable.cloth.bench cantilever --config vbd-pot --kind hex0 --pitch 2.5
    "$GPU_PYTHON" -m fable.cloth.bench release    --config vbd-pot --hz 19200 --iters 2
    "$GPU_PYTHON" -m fable.cloth.bench hang       --config vbd-pot --pitch 5 --hz 9600
    "$GPU_PYTHON" -m fable.cloth.bench friction   --config vbd-pot --pair table
    "$GPU_PYTHON" -m fable.cloth.bench fold       --config vbd-pot
    "$GPU_PYTHON" -m fable.cloth.bench stack      --config vbd-pot
    "$GPU_PYTHON" -m fable.cloth.bench towel      --config vbd-pot

Every invocation appends one JSON line per measurement to `.local/fable/cloth/<test>.jsonl`
with the GPU telemetry of the run.  One GPU process at a time; the run aborts at 85 C.

Configurations:
  vbd-stock  SolverVBD as shipped: gravity in the inertial prediction
  vbd-pot    SolverVBD with gravity as a potential (see sim.Sim gravity_mode="spring")
  vbd-adapt  vbd-pot with an adaptive inertial share of gravity (rejected: it chatters)
  style3d    SolverStyle3D (bending k = B/3, clamp-line rule)

The step rate defaults to a membrane Courant number c dt / h of about 2.5 for the VBD
configurations (c = sqrt(Y / rho)): 9600 Hz at 5 mm, 19200 Hz at 2.5 mm, 38400 Hz at 1.25 mm,
two iterations per step.  That rule came out of the development probes recorded in the notes.
It is enough for statics and contact on small pieces and NOT for free-fall timing or
towel-scale folds (see the notes).  Use equilateral meshes ("hex<angle>"): right-triangle grids
give a bending error that does not converge away.
"""
import argparse
import dataclasses
import json
import math
import os
import sys
import time

import numpy as np

from . import audit, elastica, material, mesh as meshes
from .telemetry import Watch

OUT = os.path.join(".local", "fable", "cloth")


def rate_for(pitch, fabric, courant=2.5):
    c = math.sqrt(fabric.Y / fabric.rho)
    raw = c / (courant * pitch)
    return float(600 * 2 ** max(0, round(math.log2(raw / 600.))))


def make_sim(config, fabric, parts, hz, iters, **kw):
    from . import sim
    if config == "vbd-stock":
        return sim.Sim("vbd", fabric, parts, dt=1. / hz, iterations=iters, gravity_mode="inertia", **kw)
    if config == "vbd-pot":
        return sim.Sim("vbd", fabric, parts, dt=1. / hz, iterations=iters, gravity_mode="spring", **kw)
    if config == "vbd-adapt":
        return sim.Sim("vbd", fabric, parts, dt=1. / hz, iterations=iters, gravity_mode="adaptive", **kw)
    if config == "style3d":
        return sim.Sim("style3d", fabric, parts, dt=1. / hz, iterations=iters, **kw)
    raise ValueError(config)


def emit(test, rows, watch, extra=None):
    os.makedirs(OUT, exist_ok=True)
    tel = watch.summary() if watch is not None else {}
    with open(os.path.join(OUT, test + ".jsonl"), "a") as f:
        for r in rows:
            r = dict(r, test=test, telemetry=tel, stamp=time.strftime("%Y-%m-%dT%H:%M:%S"))
            if extra:
                r.update(extra)
            f.write(json.dumps(r, default=float) + "\n")
            show = {k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()
                    if k not in ("telemetry", "stamp", "trace", "first_bad")}
            print(json.dumps(show, default=float), flush=True)


# --------------------------------------------------------------------------- T1a cantilever


def strip(kind, L, width, h, clamp, y0):
    """Strip with a clamp region x <= 0 and overhang ~L.  Returns (mesh, fixed, tip, L_actual)."""
    if kind in ("diamond", "diamondline"):
        # "diamond": zigzag clamp boundary (what a 45 deg lattice gives a straight jaw);
        # "diamondline": the clamp column is split so the clamp line is a line of mesh edges
        d = h / math.sqrt(2.)
        nc = 2 * max(1, math.ceil(clamp / (2. * d)))
        no = 2 * max(1, round(L / (2. * d)))
        m = meshes.diamond((nc + no) * d, width, h, x0=-nc * d, y0=y0,
                           lines=[0.] if kind == "diamondline" else ())
    else:
        nc = max(2, round(clamp / h))
        no = max(1, round(L / h))
        m = meshes.make(kind, (nc + no) * h, width, h, lines=[0.], x0=-nc * h, y0=y0)
    L_act = float(m.uv[:, 0].max())
    fixed = np.nonzero(m.uv[:, 0] <= 1e-9)[0]
    tip = np.nonzero(m.uv[:, 0] >= L_act - 1e-9)[0]
    return m, fixed, tip, L_act


def cantilever(config, kind, pitch, hz=None, iters=None, fabric=material.COTTON, overhangs=(.03, .05, .08),
               width=.02, clamp=.01, drag=20., t_max=8., clamp_fix=True, watch=None, **kw):
    from . import sim
    h = pitch
    hz = hz or (rate_for(h, fabric) if config != "vbd-stock" else 600.)
    iters = iters or (2 if config in ("vbd-pot", "vbd-adapt") else 20)
    parts, info = [], []
    for k, L in enumerate(overhangs):
        m, fixed, tip, L_act = strip(kind, L, width, h, clamp, k * (width + .012))
        parts.append(sim.Part(m, m.xyz(), fixed=fixed, label="L%g" % (L * 1e3)))
        info.append((tip, L_act))
    s = make_sim(config, fabric, parts, hz, iters, clamp_fix=clamp_fix, **kw)
    s.drag = drag
    block = max(2, int(round(.1 * hz)))
    hist = []
    settled = False
    while s.time < t_max:
        s.step(block)
        if watch:
            watch.check()
        x = s.x()
        drops = [float(-x[s.span(k)][tip, 2].mean()) for k, (tip, _) in enumerate(info)]
        vmax = float(np.abs(s.v()).max())
        hist.append(drops)
        if not np.isfinite(drops).all():
            break
        # velocity noise of one float32 ulp per step is about 1e-4 m/s at these rates
        if len(hist) > 8 and vmax < 2e-3 and np.abs(np.array(hist[-1]) - np.array(hist[-6])).max() < 4e-6:
            settled = True
            break
    rows = []
    for k, (tip, L_act) in enumerate(info):
        ref = elastica.cantilever(L_act, fabric.bend_length)["drop"]
        x = s.x(k)
        st = meshes.strain(x, parts[k].mesh)
        rows.append(dict(config=config, kind=kind, pitch_mm=h * 1e3, hz=hz, iters=iters,
                         fabric=fabric.name, Y=fabric.Y, clamp_fix=clamp_fix,
                         overhang_mm=L_act * 1e3, drop_mm=hist[-1][k] * 1e3, ref_mm=ref * 1e3,
                         rel_err=hist[-1][k] / ref - 1., settled=settled, t_sim=s.time,
                         peak_strain=float(np.abs(st).max()), vertices=parts[k].mesh.n,
                         wall_per_sim=s.wall / s.time, steps=s.steps))
    return rows


# --------------------------------------------------------------------------- T1b release lag


def release(config, pitch, hz, iters, fabric=material.COTTON, L=.05, width=.02, clamp=.01,
            t_end=.6, drag=0., watch=None, kind="hex0", **kw):
    """Release a horizontal 50 mm cantilever; time for the tip to first reach 90 % of the
    elastica drop.  Under-converged implicit steps show up as slow motion."""
    from . import sim
    m, fixed, tip, L_act = strip(kind, L, width, pitch, clamp, 0.)
    s = make_sim(config, fabric, [sim.Part(m, m.xyz(), fixed=fixed)], hz, iters, **kw)
    s.drag = drag
    ref = elastica.cantilever(L_act, fabric.bend_length)["drop"]
    block = max(2, int(round(hz / 240.)))
    block += block % 2
    trace = []
    while s.time < t_end:
        s.step(block)
        trace.append((s.time, float(-s.x()[tip, 2].mean())))
    if watch:
        watch.check()
    t = np.array([a for a, _ in trace])
    d = np.array([b for _, b in trace])
    hit = np.nonzero(d >= .9 * ref)[0]
    t90 = float("nan")
    if len(hit):
        i = hit[0]
        t90 = t[i] if i == 0 else float(np.interp(.9 * ref, d[i - 1:i + 1], t[i - 1:i + 1]))
    return [dict(config=config, kind=kind, pitch_mm=pitch * 1e3, hz=hz, iters=iters, fabric=fabric.name,
                 Y=fabric.Y, t90_s=t90, drop_at_0p1_mm=float(np.interp(.1, t, d)) * 1e3,
                 drop_at_0p3_mm=float(np.interp(.3, t, d)) * 1e3, peak_drop_mm=float(d.max()) * 1e3,
                 ref_mm=ref * 1e3, vertices=m.n, wall_per_sim=s.wall / s.time,
                 iters_per_sim_s=hz * iters)]


# --------------------------------------------------------------------------- T2 hanging sheet


def hang(config, pitch, hz=None, iters=None, fabric=material.COTTON, lx=.3, lz=.4, patch=.01,
         drag=8., t_end=4., kind="hex0", bump=.004, watch=None, save=None, pinch=0., t_move=1., **kw):
    """Sheet in the x-z plane hung from two 10 mm corner clamps on its top edge.

    Start: flat and vertical with a smooth deterministic out-of-plane bump (selects the buckling
    branch of the slack top edge identically for every mesh).  Returns positions at the
    material points of a 10 mm reference lattice for cross-configuration comparison.
    """
    from . import sim
    h = pitch
    hz = hz or rate_for(h, fabric)
    iters = iters or (2 if config in ("vbd-pot", "vbd-adapt") else 20)
    m = meshes.make(kind, lx, lz, h)
    u, v = m.uv[:, 0], m.uv[:, 1]            # v = 0 at the top edge, hangs towards -z
    x = np.stack((u, bump * np.sin(np.pi * u / lx) * np.exp(-v / .1), -v), 1)
    fixed = np.nonzero((v <= patch + 1e-9) & ((u <= patch + 1e-9) | (u >= lx - patch - 1e-9)))[0]
    # pinch > 0: the two clamps are driven towards each other by `pinch` in total during the
    # first `t_move` seconds, so the sheet drapes in folds instead of hanging almost flat
    if pinch > 0.:
        s = make_sim(config, fabric, [sim.Part(m, x, driven=fixed)], hz, iters, **kw)
        g0 = x[fixed].copy()
        side = np.where(g0[:, 0] < lx / 2., 1., -1.)
    else:
        s = make_sim(config, fabric, [sim.Part(m, x, fixed=fixed)], hz, iters, **kw)
    s.drag = drag
    block = max(2, int(round((.1 if pinch <= 0. else .005) * hz)))
    block += block % 2
    peak_strain, vmax = 0., 0.
    # material points of a 10 mm lattice, interpolated barycentrically (any mesh family)
    ref_uv = np.stack(np.meshgrid(np.linspace(0., lx, 31), np.linspace(0., lz, 41),
                                  indexing="ij"), -1).reshape(-1, 2)
    sidx, swts = meshes.sampler(m, ref_uv)

    def sample():
        return (s.x()[sidx] * swts[..., None]).sum(1)
    earlier = None
    history = []
    k = 0
    while s.time < t_end:
        if pinch > 0. and s.time < t_move + 2. * block * s.dt:
            a = min(1., (s.time + block * s.dt) / t_move)
            a = a * a * (3. - 2. * a)
            tgt = g0.copy()
            tgt[:, 0] += side * .5 * pinch * a
            s.set_targets(s.driven, tgt)
        s.step(block)
        k += 1
        if pinch > 0. and k % 20 and s.time > t_move + .01:
            continue
        if watch:
            watch.check()
        peak_strain = max(peak_strain, float(np.abs(s.strain()).max()))
        vmax = float(np.abs(s.v()).max())
        if earlier is None and s.time >= t_end - 1. - 1e-9:
            earlier = sample()
        if abs((s.time * 2.) - round(s.time * 2.)) < .6 * block * s.dt:
            history.append((round(s.time, 3), float(sample()[:, 2].min()) * 1e3))
    xf = s.x()
    final_strain = np.abs(s.strain())
    samples = sample()
    drift = np.linalg.norm(samples - earlier, axis=1) if earlier is not None else np.zeros(1)
    tag = "%s_%s_%s_p%g_hz%g_it%d" % (config, fabric.name, kind, h * 1e3, hz, iters)
    if pinch > 0.:
        tag += "_pinch%g" % (pinch * 1e3)
    os.makedirs(OUT, exist_ok=True)
    np.save(os.path.join(OUT, "hang_" + (save or tag) + ".npy"), samples)
    return [dict(config=config, kind=kind, pitch_mm=h * 1e3, hz=hz, iters=iters, fabric=fabric.name,
                 Y=fabric.Y, pinch_mm=pinch * 1e3, depth_mm=float(np.ptp(samples[:, 1])) * 1e3,
                 vertices=m.n, t_sim=s.time, vmax_end=vmax, peak_strain_run=peak_strain,
                 peak_strain_final=float(final_strain.max()),
                 strain_p99_final=float(np.percentile(final_strain[:, 0], 99)),
                 sag_mid_top_mm=float(-samples[np.argmin(np.abs(ref_uv - [lx / 2, 0.]).sum(1)), 2]) * 1e3,
                 bulge_mid_top_mm=float(samples[np.argmin(np.abs(ref_uv - [lx / 2, 0.]).sum(1)), 1]) * 1e3,
                 bottom_z_mm=float(samples[:, 2].min()) * 1e3, bottom_history=history,
                 drift_last_s_rms_mm=float(np.sqrt((drift ** 2).mean())) * 1e3,
                 drift_last_s_max_mm=float(drift.max()) * 1e3,
                 wall_per_sim=s.wall / s.time, tag=save or tag)]


def compare_hang(tag_a, tag_b):
    a = np.load(os.path.join(OUT, "hang_" + tag_a + ".npy"))
    b = np.load(os.path.join(OUT, "hang_" + tag_b + ".npy"))
    d = np.linalg.norm(a - b, axis=1)
    return dict(a=tag_a, b=tag_b, rms_mm=float(np.sqrt((d ** 2).mean())) * 1e3, max_mm=float(d.max()) * 1e3)


# --------------------------------------------------------------------------- T3 friction


def friction(config, pair="table", mu=None, offsets=(-.05, -.03, -.01, .01, .03, .05, .09, .13), pitch=.005,
             hz=None, iters=None, fabric=material.COTTON, size=.06, t_end=1., eps=1e-3, watch=None, **kw):
    """Slip test with tilted gravity.  pair="table": one patch on the ground plane.
    pair="cloth": a patch on a larger patch whose vertices are all pinned.
    One simulation per tan(theta) (gravity is fixed at construction in the potential mode)."""
    from . import sim
    h = pitch
    hz = hz or rate_for(h, fabric)
    iters = iters or (2 if config in ("vbd-pot", "vbd-adapt") else 20)
    mu_set = (fabric.mu_table if pair == "table" else fabric.mu_self) if mu is None else mu
    rows = []
    for off in offsets:
        tan = mu_set + off
        th = math.atan(tan)
        g = (9.81 * math.sin(th), 0., -9.81 * math.cos(th))
        gap0 = fabric.thickness
        top = meshes.make("hex0", size, size, h)
        if pair == "table":
            parts = [sim.Part(top, top.xyz(origin=(0., 0., .5 * gap0)))]
            mover = 0
            extra = dict(ground=0., self_contact=False)
        else:
            base = meshes.make("hex90", size * 2.5, size * 1.5, h, x0=-size * .25, y0=-size * .25)
            # offset the upper lattice by a fraction of the pitch so vertices do not sit on vertices
            parts = [sim.Part(base, base.xyz(origin=(0., 0., 0.)), fixed=np.arange(base.n)),
                     sim.Part(top, top.xyz(origin=(.37 * h, .21 * h, gap0)))]
            mover = 1
            extra = dict(self_contact=True)
        if pair == "table":
            f = dataclasses.replace(fabric, mu_table=mu_set)
        else:
            f = dataclasses.replace(fabric, mu_self=mu_set)
        s = make_sim(config, f, parts, hz, iters, friction_epsilon=eps, gravity=g, **extra, **kw)
        block = max(2, int(round(hz / 100.)))
        block += block % 2
        tr = []
        while s.time < t_end:
            s.step(block)
            x = s.x(mover)
            tr.append((s.time, float(x[:, 0].mean()), float(x[:, 2].mean())))
        if watch:
            watch.check()
        t, px, pz = (np.array(c) for c in zip(*tr))
        late = t >= t_end - .25
        mid = (t >= t_end - .5) & (t < t_end - .25)
        v_late = float(np.polyfit(t[late], px[late], 1)[0])
        v_mid = float(np.polyfit(t[mid], px[mid], 1)[0])
        half = t >= .5 * t_end
        acc = float(2. * np.polyfit(t[half], px[half], 2)[0])
        slipping = (v_late > 2. * eps) and (v_late > 1.05 * v_mid)
        rows.append(dict(config=config, pair=pair, mu_set=mu_set, tan=tan, hz=hz, iters=iters,
                         pitch_mm=h * 1e3, eps=eps, v_late=v_late, v_mid=v_mid, accel=acc,
                         mu_eff=tan - acc / (9.81 * math.cos(th)), slipping=bool(slipping),
                         accel_expected=9.81 * math.cos(th) * (tan - mu_set),
                         travel_mm=float(px[-1] - px[0]) * 1e3, height_mm=float(pz[-1]) * 1e3,
                         wall_per_sim=s.wall / s.time))
    hold = [r["tan"] for r in rows if not r["slipping"]]
    slip = [r["tan"] for r in rows if r["slipping"]]
    summary = dict(config=config, pair=pair, mu_set=mu_set, summary=True,
                   max_hold=max(hold) if hold else None, min_slip=min(slip) if slip else None)
    if hold and slip and max(hold) < min(slip):
        summary["threshold"] = .5 * (max(hold) + min(slip))
        summary["error"] = summary["threshold"] - mu_set
    rows.append(summary)
    return rows


# --------------------------------------------------------------------------- T4 self collision


EXPLODED = 10 ** 6      # crossing count reported when the mesh is too distorted to audit


def _audit(s, parts_labels=None):
    try:
        return audit.intersections(s.x(), s.tris)
    except audit.Exploded:
        return EXPLODED


def fold(config, pitch=.0025, hz=None, iters=None, fabric=material.COTTON, length=.16, width=.04,
         pressure=1000., watch=None, kind="hex0", speed=.15, **kw):
    """Fold a strip lying on the table in half onto itself by driving one end band over,
    release the band, press the stack, release, settle.  Audited throughout."""
    from . import sim
    h = pitch
    hz = hz or rate_for(h, fabric)
    iters = iters or (2 if config in ("vbd-pot", "vbd-adapt") else 20)
    m = meshes.make(kind, length, width, h)
    z0 = .5 * fabric.thickness
    x0 = m.xyz(origin=(0., 0., z0))
    band = np.nonzero(m.uv[:, 0] >= length - .01 - 1e-9)[0]
    s = make_sim(config, fabric, [sim.Part(m, x0, driven=band)], hz, iters, ground=0.,
                 self_contact=True, **kw)
    s.drag = 2.
    rows, worst, t_log = [], 0, []
    block = max(2, int(round(hz / 200.)))
    block += block % 2

    def run(duration, path=None, force=None, note=""):
        nonlocal worst
        t0 = s.time
        k = 0
        while s.time - t0 < duration - 1e-9:
            a = min(1., (s.time - t0 + block * s.dt) / duration)
            if path is not None:
                s.set_targets(s.driven, path(a))
            if force is not None:
                s.set_force(force(a))
            s.step(block)
            k += 1
            if k % 10 == 0:
                if watch:
                    watch.check()
                n = _audit(s)
                worst = max(worst, n)
                t_log.append((round(s.time, 4), n, note))
        xx, vv = s.x(), s.v()
        phase_log.append(dict(phase=note, t=round(s.time, 4), z_min_mm=float(xx[:, 2].min()) * 1e3,
                              z_max_mm=float(xx[:, 2].max()) * 1e3, x_min_mm=float(xx[:, 0].min()) * 1e3,
                              x_max_mm=float(xx[:, 0].max()) * 1e3, v_max=float(np.abs(vv).max()),
                              strain=float(np.abs(s.strain()).max()), crossings=int(_audit(s)),
                              wall_per_sim=s.wall / max(s.time, 1e-12)))
    phase_log = []
    # settle flat
    run(.1, note="settle")
    # carry the band over on a circular arc about the fold line x = length / 2 (a little raised
    # so the moving layer clears the lower one), keeping the band horizontal after 90 degrees
    xb = x0[band]
    R = xb[:, 0] - length / 2.
    lift = .006

    def arc(a):
        ang = np.pi * a
        p = xb.copy()
        # rotate the band about the line x = length/2, z = z0 + lift * sin(ang/1)
        p[:, 0] = length / 2. + R * np.cos(ang)
        p[:, 2] = z0 + R * np.sin(ang) + (fabric.thickness + lift) * a
        return p
    arc_len = np.pi * R.max()
    run(arc_len / speed, path=arc, note="carry")
    top_end = arc(1.)

    def lower(a):
        p = top_end.copy()
        p[:, 2] = top_end[:, 2] - a * lift
        return p
    run(.15, path=lower, note="lower")
    # release the band: clear the kinematic flag (VBD) / restore mass (Style3D)
    release_driven(s)
    run(.3, note="released")
    # press the overlapped zone with a distributed normal load on the upper layer
    x = s.x()
    # load only the part of the upper layer that already lies on the lower one (not the loop)
    upper = np.nonzero((m.uv[:, 0] > length / 2. + .01) & (x[:, 2] < z0 + 2.5 * fabric.thickness))[0]
    area = m.lumped_area()
    f = np.zeros((len(s.a.particle_q), 3), np.float32)
    f[upper, 2] = -pressure * area[upper]
    # the load is ramped (0.1 s up, 0.2 s hold, 0.1 s down): a step release returns the energy
    # stored in the undamped penalty/barrier contacts and throws the strip off the table
    run(.1, force=lambda a: f * a, note="press-ramp")
    run(.2, force=lambda a: f, note="press")
    height_pressed = float(s.x()[upper, 2].mean())
    pressed_min_z = float(s.x()[:, 2].min())
    run(.1, force=lambda a: f * (1. - a), note="unload")
    s.set_force(0. * f)
    run(.5, note="after")
    x = s.x()
    # layer order on vertical probes inside the overlap, away from the crease and the ends
    # side audit on a 4 mm probe lattice over the footprint (valid wherever the crease ends up)
    px, py = np.meshgrid(np.arange(x[:, 0].min() + .002, x[:, 0].max(), .004),
                         np.arange(x[:, 1].min() + .002, x[:, 1].max(), .004))
    probes = np.stack((px.ravel() + .0003, py.ravel() + .0002), 1)
    order = audit.facing_order(x, s.tris, probes)
    rows.append(dict(config=config, kind=kind, pitch_mm=h * 1e3, hz=hz, iters=iters, vertices=m.n,
                     pressure_Pa=pressure, loaded_vertices=int(len(upper)),
                     max_crossings=int(worst), final_crossings=int(_audit(s)),
                     audits=len(t_log), probes=order["probes"], probes_by_hits=order["by_hits"],
                     layered_probes=order["layered"], order_ok=order["ok"],
                     order_violations=order["violations"],
                     first_bad=order["first_bad"], folded_hinges=audit.folded_hinges(x, s.tris),
                     footprint_mm=[float(x[:, 0].min()) * 1e3, float(x[:, 0].max()) * 1e3],
                     min_z_mm=float(x[:, 2].min()) * 1e3,
                     upper_height_pressed_mm=height_pressed * 1e3, pressed_min_z_mm=pressed_min_z * 1e3,
                     upper_height_final_mm=float(x[upper, 2].mean()) * 1e3,
                     loop_height_mm=float(x[:, 2].max()) * 1e3,
                     peak_strain=float(np.abs(s.strain()).max()),
                     contact=s.self_contact_stats(), t_sim=s.time, wall_per_sim=s.wall / s.time,
                     phases=phase_log,
                     first_crossing=next((t for t in t_log if t[1] > 0), None)))
    return rows


def release_driven(s):
    """Turn driven particles back into free particles."""
    nt, wp = s.nt, s.wp
    flags = s.model.particle_flags.numpy()
    if s.solver_name == "vbd":
        flags[s.driven] &= ~int(nt.ParticleFlags.KINEMATIC)
        s.model.particle_flags.assign(flags)
    else:
        raise NotImplementedError("Style3D has no kinematic particles; pins are zero-mass")
    s.driven_released = True


def stack(config, pitch=.0025, hz=None, iters=None, fabric=material.COTTON, size=.06, layers=4,
          pressure=30000., lift=.04, speed=.1, watch=None, **kw):
    """Four sheets on the table, pinch a 20 mm square at 30 kPa, release, then lift the top
    sheet by a driven 10 mm corner patch.  Audited throughout."""
    from . import sim
    h = pitch
    hz = hz or rate_for(h, fabric)
    iters = iters or (2 if config in ("vbd-pot", "vbd-adapt") else 20)
    kinds = ["hex0", "hex90", "hex30", "hex60"]
    shifts = [(0., 0.), (.4 * h, .3 * h), (.7 * h, -.35 * h), (-.3 * h, .6 * h)]
    parts = []
    gap0 = 1.25 * fabric.thickness
    for k in range(layers):
        m = meshes.make(kinds[k % 4], size, size, h)
        x = m.xyz(origin=(shifts[k % 4][0], shifts[k % 4][1], .5 * fabric.thickness + k * gap0))
        driven = np.zeros(0, int)
        if k == layers - 1:
            driven = np.nonzero((m.uv[:, 0] <= .01 + 1e-9) & (m.uv[:, 1] <= .01 + 1e-9))[0]
        parts.append(sim.Part(m, x, driven=driven, label="sheet%d" % k))
    s = make_sim(config, fabric, parts, hz, iters, ground=0., self_contact=True, **kw)
    s.drag = 2.
    worst, t_log = 0, []
    block = max(2, int(round(hz / 200.)))
    block += block % 2
    top = layers - 1
    grip0 = s.x()[s.driven].copy()

    phase_log = []

    def run(duration, path=None, note="", force=None):
        nonlocal worst
        t0, k = s.time, 0
        while s.time - t0 < duration - 1e-9:
            a = min(1., (s.time - t0 + block * s.dt) / duration)
            if path is not None:
                s.set_targets(s.driven, path(a))
            if force is not None:
                s.set_force(force(a))
            s.step(block)
            k += 1
            if k % 10 == 0:
                if watch:
                    watch.check()
                n = _audit(s)
                worst = max(worst, n)
                t_log.append((round(s.time, 4), n, note))
        xx, vv = s.x(), s.v()
        phase_log.append(dict(phase=note, t=round(s.time, 4), z_min_mm=float(xx[:, 2].min()) * 1e3,
                              z_max_mm=float(xx[:, 2].max()) * 1e3, v_max=float(np.abs(vv).max()),
                              crossings=int(_audit(s)), heights_mm=[float(s.x(j)[:, 2].mean()) * 1e3
                                                                    for j in range(layers)],
                              wall_per_sim=s.wall / max(s.time, 1e-12)))

    tri_label = np.concatenate([np.full(len(p.mesh.tris), k) for k, p in enumerate(parts)])
    px, py = np.meshgrid(np.linspace(.008, size - .008, 9), np.linspace(.008, size - .008, 9))
    probes = np.stack((px.ravel() + .00031, py.ravel() + .00017), 1)

    def heights():
        return [float(s.x(k)[:, 2].mean()) * 1e3 for k in range(layers)]
    # the driven corner patch rests on the stack: let it follow the settling height first
    settle_z = [.5 * fabric.thickness + top * fabric.thickness]

    def hold(a):
        p = grip0.copy()
        p[:, 2] = grip0[:, 2] + a * (settle_z[0] - grip0[:, 2])
        return p
    run(.3, path=hold, note="settle")
    order_rest = audit.layer_order(s.x(), s.tris, tri_label, probes, list(range(layers)))
    h_rest = heights()
    # pinch
    m_top = parts[top].mesh
    area = m_top.lumped_area()
    centre = (np.abs(m_top.uv[:, 0] - size / 2.) <= .01) & (np.abs(m_top.uv[:, 1] - size / 2.) <= .01)
    f = np.zeros((len(s.a.particle_q), 3), np.float32)
    idx = s.offsets[top] + np.nonzero(centre)[0]
    f[idx, 2] = -pressure * area[centre]
    run(.1, path=lambda a: hold(1.), force=lambda a: f * a, note="pinch-ramp")
    run(.2, path=lambda a: hold(1.), force=lambda a: f, note="pinch")
    order_pinch = audit.layer_order(s.x(), s.tris, tri_label, probes, list(range(layers)))
    xt = s.x(top)
    pinch_height = float(xt[centre, 2].mean()) * 1e3
    pinch_min_z = float(s.x()[:, 2].min()) * 1e3
    run(.1, path=lambda a: hold(1.), force=lambda a: f * (1. - a), note="unload")
    s.set_force(0. * f)
    run(.3, path=lambda a: hold(1.), note="unpinch")
    order_after = audit.layer_order(s.x(), s.tris, tri_label, probes, list(range(layers)))
    h_after = heights()
    # lift the top sheet by its corner patch
    g1 = hold(1.)

    def up(a):
        p = g1.copy()
        p[:, 2] += a * lift
        return p
    run(lift / speed, path=up, note="lift")
    run(.3, path=lambda a: up(1.), note="hold")
    x = s.x()
    lower_lift = [float(s.x(k)[:, 2].max()) * 1e3 for k in range(layers - 1)]
    lower_shift = [float(np.linalg.norm((s.x(k) - parts[k].x)[:, :2].mean(0))) * 1e3 for k in range(layers - 1)]
    lab_lower = tri_label[tri_label < top]
    tris_lower = s.tris[tri_label < top]
    order_lower = audit.layer_order(x, tris_lower, lab_lower, probes, list(range(layers - 1)))
    return [dict(config=config, pitch_mm=h * 1e3, hz=hz, iters=iters, layers=layers,
                 vertices=int(sum(p.mesh.n for p in parts)), pressure_Pa=pressure,
                 max_crossings=int(worst), final_crossings=int(_audit(s)), audits=len(t_log),
                 order_rest=[order_rest["ok"], order_rest["probes"]],
                 order_pinch=[order_pinch["ok"], order_pinch["probes"]],
                 order_after=[order_after["ok"], order_after["probes"]],
                 order_lower_after_lift=[order_lower["ok"], order_lower["probes"]],
                 first_bad=order_pinch["first_bad"] or order_after["first_bad"] or order_lower["first_bad"],
                 heights_rest_mm=h_rest, heights_after_mm=h_after, pinch_top_height_mm=pinch_height,
                 pinch_min_z_mm=pinch_min_z, phases=phase_log,
                 top_min_z_after_lift_mm=float(s.x(top)[:, 2].min()) * 1e3,
                 lower_max_z_after_lift_mm=lower_lift, lower_xy_shift_mm=lower_shift,
                 min_z_mm=float(x[:, 2].min()) * 1e3, contact=s.self_contact_stats(),
                 peak_strain=float(max(np.abs(s.strain(k)).max() for k in range(layers))),
                 t_sim=s.time, wall_per_sim=s.wall / s.time,
                 first_crossing=next((t for t in t_log if t[1] > 0), None))]


# --------------------------------------------------------------------------- T5 cost: towel fold


def towel(config, pitch=.0025, hz=None, iters=None, fabric=material.COTTON, lx=.5, ly=.3,
          t_fold=2., watch=None, audit_every=.25, t_settle=.2, t_after=.3, kind="hex0",
          profile="smooth", **kw):
    """Half fold of a 0.5 x 0.3 m towel on a table: the 10 mm band along one short edge is
    carried over the other end and released.  Reports wall time per simulated second per phase."""
    from . import sim
    h = pitch
    hz = hz or rate_for(h, fabric)
    iters = iters or (2 if config in ("vbd-pot", "vbd-adapt") else 20)
    m = meshes.make(kind, lx, ly, h)
    z0 = .5 * fabric.thickness
    x0 = m.xyz(origin=(0., 0., z0))
    band = np.nonzero(m.uv[:, 0] >= lx - .01 - 1e-9)[0]
    t_build = time.perf_counter()
    s = make_sim(config, fabric, [sim.Part(m, x0, driven=band)], hz, iters, ground=0.,
                 self_contact=True, **kw)
    s.drag = 2.
    t_build = time.perf_counter() - t_build
    block = max(2, int(round(hz / 100.)))
    block += block % 2
    phases, worst, audits = [], 0, []
    xb = x0[band]
    R = xb[:, 0] - lx / 2.
    lift = .006

    def arc(a):
        # profile "linear": constant speed with a velocity step at both ends (the first formal
        # run; it tears the towel).  "smooth": smoothstep in time, peak speed 1.5 x the mean.
        if profile == "smooth":
            a = a * a * (3. - 2. * a)
        ang = np.pi * a
        p = xb.copy()
        p[:, 0] = lx / 2. + R * np.cos(ang)
        p[:, 2] = z0 + R * np.sin(ang) + (fabric.thickness + lift) * a
        return p

    def run(duration, path=None, note=""):
        nonlocal worst
        t0, w0, next_audit = s.time, s.wall, s.time + audit_every
        peak = [0., 0.]
        kk = 0
        while s.time - t0 < duration - 1e-9:
            if path is not None:
                a = min(1., (s.time - t0 + block * s.dt) / duration)
                s.set_targets(s.driven, path(a))
            s.step(block)
            kk += 1
            if watch:
                watch.check()
            if kk % 5 == 0:
                peak[0] = max(peak[0], float(np.abs(s.strain()).max()))
                peak[1] = max(peak[1], float(np.abs(s.v()).max()))
            if s.time >= next_audit:
                n = _audit(s)
                worst = max(worst, n)
                audits.append((round(s.time, 3), n, note))
                next_audit += audit_every
        xx = s.x()
        phases.append(dict(phase=note, sim_s=s.time - t0, wall_s=s.wall - w0,
                           wall_per_sim=(s.wall - w0) / max(s.time - t0, 1e-12),
                           strain=float(max(peak[0], np.abs(s.strain()).max())), v_max=float(peak[1]),
                           z_max_mm=float(xx[:, 2].max()) * 1e3, z_min_mm=float(xx[:, 2].min()) * 1e3))
    run(t_settle, note="settle")
    run(t_fold, path=arc, note="carry")
    end = arc(1.)

    def lower(a):
        if profile == "smooth":
            a = a * a * (3. - 2. * a)
        p = end.copy()
        p[:, 2] = end[:, 2] - a * lift
        return p
    run(.15 if profile == "linear" else .3, path=lower, note="lower")
    release_driven(s)
    run(t_after, note="released")
    x = s.x()
    px, py = np.meshgrid(np.arange(x[:, 0].min() + .005, x[:, 0].max(), .01),
                         np.arange(x[:, 1].min() + .005, x[:, 1].max(), .01))
    probes = np.stack((px.ravel() + .0003, py.ravel() + .0002), 1)
    order = audit.facing_order(x, s.tris, probes)
    edge_gap = float(np.abs(x[band, 0].mean() - x0[m.uv[:, 0] <= .01 + 1e-9, 0].mean())) * 1e3
    total_wall = sum(p["wall_s"] for p in phases)
    total_sim = sum(p["sim_s"] for p in phases)
    return [dict(config=config, kind=kind, pitch_mm=h * 1e3, hz=hz, iters=iters, vertices=m.n,
                 triangles=len(m.tris), colors=s.colors, build_s=t_build, phases=phases,
                 wall_per_sim=total_wall / total_sim, sim_s=total_sim, wall_s=total_wall,
                 est_20s_fold_min=20. * total_wall / total_sim / 60.,
                 max_crossings=int(worst), audits=audits, order_ok=order["ok"], probes=order["probes"],
                 probes_by_hits=order["by_hits"], layered_probes=order["layered"],
                 order_violations=order["violations"], first_bad=order["first_bad"],
                 edge_alignment_mm=edge_gap, final_crossings=int(_audit(s)), profile=profile,
                 t_fold=t_fold,
                 footprint_mm=[float(x[:, 0].min()) * 1e3, float(x[:, 0].max()) * 1e3],
                 peak_strain_run=float(max(p["strain"] for p in phases)),
                 peak_speed=float(max(p["v_max"] for p in phases)),
                 loop_height_mm=float(x[:, 2].max()) * 1e3, peak_strain=float(np.abs(s.strain()).max()),
                 contact=s.self_contact_stats(), min_z_mm=float(x[:, 2].min()) * 1e3)]


# --------------------------------------------------------------------------- CLI


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("test", choices=["cantilever", "release", "hang", "friction", "fold", "stack", "towel",
                                    "compare-hang"])
    p.add_argument("--config", default="vbd-pot")
    p.add_argument("--kind", default=None)
    p.add_argument("--pitch", type=float, default=5., help="mm")
    p.add_argument("--hz", type=float, default=None)
    p.add_argument("--iters", type=int, default=None)
    p.add_argument("--fabric", default="cotton")
    p.add_argument("--pair", default="table")
    p.add_argument("--pressure", type=float, default=None)
    p.add_argument("--no-clamp-fix", action="store_true")
    p.add_argument("--tags", nargs="*", default=[])
    p.add_argument("--set", nargs="*", default=[], help="extra Sim keyword arguments key=value")
    p.add_argument("--arg", nargs="*", default=[], help="extra test keyword arguments key=value")
    a = p.parse_args(argv)
    fab = material.FABRICS[a.fabric]

    def parse(items):
        out = {}
        for item in items:
            k, v = item.split("=", 1)
            try:
                out[k] = json.loads(v)
            except ValueError:
                out[k] = v
        return out
    kw, targ = parse(a.set), parse(a.arg)
    if a.test == "compare-hang":
        print(json.dumps(compare_hang(*a.tags)))
        return
    import warp as wp
    wp.config.quiet = True
    h = a.pitch * 1e-3
    with Watch() as watch:
        t0 = time.perf_counter()
        if a.test == "cantilever":
            rows = cantilever(a.config, a.kind or "grid", h, a.hz, a.iters, fab, clamp_fix=not a.no_clamp_fix,
                              watch=watch, **targ, **kw)
        elif a.test == "release":
            rows = release(a.config, h, a.hz, a.iters, fab, watch=watch, kind=a.kind or "hex0",
                           **targ, **kw)
        elif a.test == "hang":
            rows = hang(a.config, h, a.hz, a.iters, fab, kind=a.kind or "hex0",
                        watch=watch, **targ, **kw)
        elif a.test == "friction":
            rows = friction(a.config, a.pair, pitch=h, hz=a.hz, iters=a.iters, fabric=fab, watch=watch,
                            **targ, **kw)
        elif a.test == "fold":
            rows = fold(a.config, h, a.hz, a.iters, fab, kind=a.kind or "hex0", watch=watch,
                        **({"pressure": a.pressure} if a.pressure else {}), **targ, **kw)
        elif a.test == "stack":
            rows = stack(a.config, h, a.hz, a.iters, fab, watch=watch,
                         **({"pressure": a.pressure} if a.pressure else {}), **targ, **kw)
        elif a.test == "towel":
            rows = towel(a.config, h, a.hz, a.iters, fab, watch=watch, **targ, **kw)
        wall = time.perf_counter() - t0
        time.sleep(2.2)      # let the telemetry thread take a final sample
    emit(a.test, rows, watch, extra=dict(run_wall_s=wall, sim_kw=kw, test_kw=targ))


if __name__ == "__main__":
    main()
