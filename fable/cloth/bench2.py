"""Round-2 qualification tests for the globally coupled cloth solver `fable.cloth.ipn`.

    source scripts/gpu-env.sh ; export PYTHONPATH=$PWD
    "$GPU_PYTHON" -m fable.cloth.bench2 cantilever --kind hex0 --pitch 2.5
    "$GPU_PYTHON" -m fable.cloth.bench2 release --dt 2
    "$GPU_PYTHON" -m fable.cloth.bench2 hang --pitch 5 --dt 2
    "$GPU_PYTHON" -m fable.cloth.bench2 friction --pair table
    "$GPU_PYTHON" -m fable.cloth.bench2 fold --pitch 2.5
    "$GPU_PYTHON" -m fable.cloth.bench2 stack --pressure 30000
    "$GPU_PYTHON" -m fable.cloth.bench2 towel --pitch 5 --speed 0.1 --path slack
    "$GPU_PYTHON" -m fable.cloth.bench2 pads --pad wide
    "$GPU_PYTHON" -m fable.cloth.bench2 edge --pitch 2.5
    "$GPU_PYTHON" -m fable.cloth.bench2 drape --fabric F1

Every invocation appends JSON lines to `.local/fable/cloth2/<test>.jsonl` with the solver
statistics and the GPU telemetry of the process.  Geometry and loads of the round-1 tests
(`fable.cloth.bench`) are reproduced so that the gates are the same; only the solver differs.
Evaluation class M (simulation); no fabric was measured by this project.
"""
import argparse
import dataclasses
import json
import math
import os
import time

import numpy as np

from . import audit, elastica, ipn, material, mesh as meshes
from .bench import strip
from .telemetry import Watch

OUT = os.path.join(".local", "fable", "cloth2")
DEVICE = "cuda:0"
EXPLODED = 10 ** 6


def emit(test, rows, watch=None, extra=None):
    os.makedirs(OUT, exist_ok=True)
    tel = watch.summary() if watch is not None else {}
    with open(os.path.join(OUT, test + ".jsonl"), "a") as f:
        for r in rows:
            r = dict(r, test=test, telemetry=tel, stamp=time.strftime("%Y-%m-%dT%H:%M:%S"))
            if extra:
                r.update(extra)
            f.write(json.dumps(r, default=float) + "\n")
            show = {k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()
                    if k not in ("telemetry", "stamp", "trace", "first_bad", "phases", "audits", "stats",
                                 "history", "profile")}
            print(json.dumps(show, default=float), flush=True)


def cost(s):
    st = s.stats
    return dict(wall_per_sim=s.wall / max(s.time, 1e-12), steps=s.steps, vertices=s.n,
                audit_raw_max=getattr(s, "audit_raw_max", 0), audit_raw_events=getattr(s, "audit_raw_events", 0),
                audit_raw_min_separation_mm=(getattr(s, "audit_false_sep_min") * 1e3
                                             if hasattr(s, "audit_false_sep_min") else None),
                newton_per_step=st["newton"] / max(1, s.steps), cg_per_newton=st["cg"] / max(1, st["newton"]),
                stats={k: (float(v) if isinstance(v, float) else v) for k, v in st.items()})


def _audit(s):
    """Crossings of the current state: the round-1 audit (float64 determinants) followed by the
    exact-arithmetic recheck of the pairs it reports (`audit2`).  Returns the exact count; the
    raw count and the smallest separation of the raw pairs are accumulated on the solver object
    (`audit_raw_max`, `audit_raw_events`, `audit_false_sep_min`) and reported by `cost`."""
    from . import audit2
    try:
        raw, exact, sep = audit2.recheck(s.x(), s.tris)
    except audit.Exploded:
        return EXPLODED
    if raw:
        s.audit_raw_max = max(getattr(s, "audit_raw_max", 0), raw)
        s.audit_raw_events = getattr(s, "audit_raw_events", 0) + 1
        if exact < raw and sep is not None:
            s.audit_false_sep_min = min(getattr(s, "audit_false_sep_min", 1e9), sep)
    return exact


def table_shape(fabric, mu=None, **kw):
    return ipn.Shape(ipn.PLANE, mu=fabric.mu_table if mu is None else mu, dhat=5e-4, K=1e4, **kw)


# --------------------------------------------------------------------------- T1a cantilever


def cantilever(kind, pitch, fabric=material.COTTON, overhangs=(.03, .05, .08), width=.02, clamp=.01,
               clamp_fix=True, watch=None, **kw):
    parts, info = [], []
    for k, L in enumerate(overhangs):
        m, fixed, tip, L_act = strip(kind, L, width, pitch, clamp, k * (width + .012))
        parts.append(ipn.Part(m, m.xyz(), fixed=fixed, label="L%g" % (L * 1e3)))
        info.append((tip, L_act))
    s = ipn.Solver(parts, fabric, dt=1e-2, device=DEVICE, clamp_fix=clamp_fix, **kw)
    t0 = time.perf_counter()
    steps = s.settle()
    wall = time.perf_counter() - t0
    rows = []
    for k, (tip, L_act) in enumerate(info):
        ref = elastica.cantilever(L_act, fabric.bend_length)["drop"]
        x = s.x(k)
        drop = float(-x[tip, 2].mean())
        rows.append(dict(config="ipn", kind=kind, pitch_mm=pitch * 1e3, fabric=fabric.name, clamp_fix=clamp_fix,
                         overhang_mm=L_act * 1e3, drop_mm=drop * 1e3, ref_mm=ref * 1e3, rel_err=drop / ref - 1.,
                         settle_steps=steps, wall_s=wall, peak_strain=float(np.abs(s.strain(k)).max()),
                         vertices=parts[k].mesh.n, newton=s.stats["newton"], cg=s.stats["cg"],
                         not_converged=s.stats["not_converged"], ls_fail=s.stats["ls_fail"]))
    return rows


# --------------------------------------------------------------------------- T1b release lag


def release(dt, pitch=.0025, fabric=material.COTTON, L=.05, width=.02, clamp=.01, t_end=.3, kind="hex0",
            watch=None, **kw):
    m, fixed, tip, L_act = strip(kind, L, width, pitch, clamp, 0.)
    s = ipn.Solver([ipn.Part(m, m.xyz(), fixed=fixed)], fabric, dt=dt, device=DEVICE, **kw)
    ref = elastica.cantilever(L_act, fabric.bend_length)["drop"]
    t, d = [0.], [0.]
    while s.time < t_end:
        s.step()
        t.append(s.time)
        d.append(float(-s.x()[tip, 2].mean()))
    t, d = np.array(t), np.array(d)
    hit = np.nonzero(d >= .9 * ref)[0]
    t90 = float("nan")
    if len(hit):
        i = hit[0]
        t90 = float(t[i - 1] + (t[i] - t[i - 1]) * (.9 * ref - d[i - 1]) / (d[i] - d[i - 1]))
    return [dict(config="ipn", kind=kind, pitch_mm=pitch * 1e3, dt=dt, fabric=fabric.name, t90_s=t90,
                 t90_ref_s=.0751, rel_err=t90 / .0751 - 1., peak_drop_mm=float(d.max()) * 1e3,
                 peak_ref_mm=44.43, ref_mm=ref * 1e3, peak_strain=float(np.abs(s.strain()).max()), **cost(s))]


# --------------------------------------------------------------------------- T2 hanging sheet


def hang(pitch, dt=2e-3, fabric=material.COTTON, lx=.3, lz=.4, patch=.01, drag=8., t_end=4., kind="hex0",
         bump=.004, pinch=0., t_move=1., watch=None, save=None, **kw):
    """Round-1 geometry: sheet in the x-z plane hung from two 10 mm corner clamps.  pinch > 0
    moves the clamps together by that amount in t_move (the harder variant)."""
    h = pitch
    m = meshes.make(kind, lx, lz, h)
    u, v = m.uv[:, 0], m.uv[:, 1]
    x = np.stack((u, bump * np.sin(np.pi * u / lx) * np.exp(-v / .1), -v), 1)
    fixed = np.nonzero((v <= patch + 1e-9) & ((u <= patch + 1e-9) | (u >= lx - patch - 1e-9)))[0]
    s = ipn.Solver([ipn.Part(m, x, driven=fixed)], fabric, dt=dt, drag=drag, device=DEVICE, **kw)
    g0 = x[fixed].copy()
    side = np.where(g0[:, 0] < lx / 2., 1., -1.)
    ref_uv = np.stack(np.meshgrid(np.linspace(0., lx, 31), np.linspace(0., lz, 41), indexing="ij"), -1).reshape(-1, 2)
    sidx, swts = meshes.sampler(m, ref_uv)

    def sample():
        return (s.x()[sidx] * swts[..., None]).sum(1)
    peak, earlier, k = 0., None, 0
    while s.time < t_end - 1e-9:
        if pinch > 0. and s.time < t_move + 2. * dt:
            a = min(1., (s.time + dt) / t_move)
            a = a * a * (3. - 2. * a)
            tgt = g0.copy()
            tgt[:, 0] += side * .5 * pinch * a
            s.set_targets(fixed, tgt)
        s.step()
        k += 1
        if k % 10 == 0:
            if watch:
                watch.check()
            peak = max(peak, float(np.abs(s.strain()).max()))
        if earlier is None and s.time >= t_end - 1. - 1e-9:
            earlier = sample()
    samples = sample()
    final = np.abs(s.strain())
    drift = np.linalg.norm(samples - earlier, axis=1)
    tag = save or "ipn_%s_p%g_dt%g%s" % (kind, h * 1e3, dt * 1e3, "_pinch%g" % (pinch * 1e3) if pinch > 0. else "")
    os.makedirs(OUT, exist_ok=True)
    np.save(os.path.join(OUT, "hang_" + tag + ".npy"), samples)
    return [dict(config="ipn", kind=kind, pitch_mm=h * 1e3, dt=dt, fabric=fabric.name, pinch_mm=pinch * 1e3,
                 depth_mm=float(np.ptp(samples[:, 1])) * 1e3, vmax_end=float(np.abs(s.v()).max()),
                 peak_strain_run=max(peak, float(final.max())), peak_strain_final=float(final.max()),
                 bottom_z_mm=float(samples[:, 2].min()) * 1e3,
                 drift_last_s_rms_mm=float(np.sqrt((drift ** 2).mean())) * 1e3,
                 drift_last_s_max_mm=float(drift.max()) * 1e3, tag=tag, **cost(s))]


def compare_hang(a, b):
    xa = np.load(os.path.join(OUT, "hang_" + a + ".npy"))
    xb = np.load(os.path.join(OUT, "hang_" + b + ".npy"))
    d = np.linalg.norm(xa - xb, axis=1)
    return dict(a=a, b=b, rms_mm=float(np.sqrt((d ** 2).mean())) * 1e3, max_mm=float(d.max()) * 1e3)


# --------------------------------------------------------------------------- T3 friction


def friction(pair="table", mu=None, offsets=(-.05, -.03, -.01, .01, .03, .05, .09, .13), pitch=.005, dt=2e-3,
             fabric=material.COTTON, size=.06, t_end=1., eps=1e-3, watch=None, **kw):
    """Slip test with tilted gravity (round-1 protocol).  pair="table": a patch on the plane;
    pair="cloth": a patch on a larger pinned patch (long enough for one second of sliding).
    mu = 0 gives the frictionless slide used for the sliding-acceleration check."""
    h = pitch
    mu_set = (fabric.mu_table if pair == "table" else fabric.mu_self) if mu is None else mu
    rows = []
    for off in offsets:
        tan = mu_set + off
        th = math.atan(tan)
        g = (9.81 * math.sin(th), 0., -9.81 * math.cos(th))
        top = meshes.make("hex0", size, size, h)
        if pair == "table":
            parts = [ipn.Part(top, top.xyz(origin=(0., 0., 5e-4)))]
            s = ipn.Solver(parts, fabric, dt=dt, gravity=g, device=DEVICE, eps_v=eps,
                           shapes=[table_shape(fabric, mu_set)], **kw)
            mover = 0
        else:
            base = meshes.make("hex90", size * 6., size * 1.5, h, x0=-size * .25, y0=-size * .25)
            parts = [ipn.Part(base, base.xyz(), fixed=np.arange(base.n)),
                     ipn.Part(top, top.xyz(origin=(.37 * h, .21 * h, 1e-3)))]
            s = ipn.Solver(parts, fabric, dt=dt, gravity=g, device=DEVICE, eps_v=eps, self_contact=True,
                           mu_self=mu_set, **kw)
            mover = 1
        tr = []
        while s.time < t_end - 1e-9:
            s.step(5)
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
        expected = 9.81 * math.cos(th) * (tan - mu_set)
        rows.append(dict(config="ipn", pair=pair, mu_set=mu_set, tan=tan, dt=dt, pitch_mm=h * 1e3, eps=eps,
                         v_late=v_late, v_mid=v_mid, accel=acc, accel_expected=expected,
                         accel_ratio=acc / expected if expected > 0. else float("nan"),
                         mu_eff=tan - acc / (9.81 * math.cos(th)), slipping=bool(slipping),
                         travel_mm=float(px[-1] - px[0]) * 1e3, height_mm=float(pz[-1]) * 1e3,
                         crossings=_audit(s) if pair == "cloth" else 0, **cost(s)))
    hold = [r["tan"] for r in rows if not r["slipping"]]
    slip = [r["tan"] for r in rows if r["slipping"]]
    summary = dict(config="ipn", pair=pair, mu_set=mu_set, summary=True, dt=dt,
                   max_hold=max(hold) if hold else None, min_slip=min(slip) if slip else None)
    if hold and slip and max(hold) < min(slip):
        summary["threshold"] = .5 * (max(hold) + min(slip))
        summary["error"] = summary["threshold"] - mu_set
    sl = [r for r in rows if r["slipping"]]
    if sl:
        summary["mu_eff_sliding"] = [round(r["mu_eff"], 4) for r in sl]
        summary["accel_ratio_sliding"] = [round(r["accel_ratio"], 4) for r in sl]
    rows.append(summary)
    return rows


# --------------------------------------------------------------------------- T4a strip fold


class Phases:
    """Runs phases of a driven scene with periodic audits (shared by fold, stack and towel)."""

    def __init__(self, s, watch=None, audit_every=.05, strain_every=10):
        self.s, self.watch = s, watch
        self.audit_every, self.strain_every = audit_every, strain_every
        self.worst, self.audits, self.log = 0, [], []
        self.peak_strain = 0.
        self.zmax = []

    def run(self, duration, path=None, force=None, note="", idx=None, each=None):
        s = self.s
        t0, w0, n0 = s.time, s.wall, dict(s.stats)
        next_audit = s.time + self.audit_every
        peak, k, vmax, zmax = 0., 0, 0., -1e9
        while s.time - t0 < duration - 1e-9:
            a = min(1., (s.time - t0 + s.dt) / duration)
            if path is not None:
                s.set_targets(idx, path(a))
            if force is not None:
                s.set_force(force(a))
            if each is not None:
                each(a)
            s.step()
            k += 1
            if k % self.strain_every == 0:
                x = s.x()
                peak = max(peak, float(np.abs(s.strain()).max()))
                vmax = max(vmax, float(np.abs(s.v()).max()))
                zmax = max(zmax, float(x[:, 2].max()))
                if self.watch:
                    self.watch.check()
            if s.time >= next_audit - 1e-9:
                n = _audit(s)
                self.worst = max(self.worst, n)
                self.audits.append((round(s.time, 4), n, note))
                next_audit += self.audit_every
        x = s.x()
        peak = max(peak, float(np.abs(s.strain()).max()))
        zmax = max(zmax, float(x[:, 2].max()))
        self.peak_strain = max(self.peak_strain, peak)
        st = s.stats
        self.log.append(dict(phase=note, sim_s=s.time - t0, wall_s=s.wall - w0,
                             wall_per_sim=(s.wall - w0) / max(s.time - t0, 1e-12), strain=peak, v_max=vmax,
                             z_max_mm=zmax * 1e3, z_min_mm=float(x[:, 2].min()) * 1e3,
                             z_end_max_mm=float(x[:, 2].max()) * 1e3,
                             x_min_mm=float(x[:, 0].min()) * 1e3, x_max_mm=float(x[:, 0].max()) * 1e3,
                             crossings=int(_audit(s)), newton=st["newton"] - n0["newton"], cg=st["cg"] - n0["cg"],
                             not_converged=st["not_converged"] - n0["not_converged"],
                             ls_fail=st["ls_fail"] - n0["ls_fail"], kin_blocked=st["kin_blocked"] - n0["kin_blocked"],
                             steps=k))
        return self.log[-1]


def fold(pitch=.0025, dt=2e-3, fabric=material.COTTON, length=.16, width=.04, pressure=1000., kind="hex0",
         speed=.15, watch=None, **kw):
    """Round-1 T4a: fold a strip in half by driving a 10 mm end band on an arc, release, press
    the supported part of the upper layer (0.1 s ramp, 0.2 s hold, 0.1 s ramp), rest."""
    h = pitch
    m = meshes.make(kind, length, width, h)
    z0 = 5e-4
    x0 = m.xyz(origin=(0., 0., z0))
    band = np.nonzero(m.uv[:, 0] >= length - .01 - 1e-9)[0]
    s = ipn.Solver([ipn.Part(m, x0, driven=band)], fabric, dt=dt, drag=2., device=DEVICE, self_contact=True,
                   shapes=[table_shape(fabric)], **kw)
    ph = Phases(s, watch)
    ph.run(.1, note="settle")
    xb = x0[band]
    R = xb[:, 0] - length / 2.
    lift = .006
    thick = s.dhat

    def arc(a):
        ang = np.pi * a
        p = xb.copy()
        p[:, 0] = length / 2. + R * np.cos(ang)
        p[:, 2] = z0 + R * np.sin(ang) + (thick + lift) * a
        return p
    ph.run(np.pi * R.max() / speed, path=arc, idx=band, note="carry")
    top_end = arc(1.)

    def lower(a):
        p = top_end.copy()
        p[:, 2] = top_end[:, 2] - a * lift
        return p
    ph.run(.15, path=lower, idx=band, note="lower")
    s.set_kinematic(band, False)
    ph.run(.3, note="released")
    x = s.x()
    upper = np.nonzero((m.uv[:, 0] > length / 2. + .01) & (x[:, 2] < z0 + 2.5 * thick))[0]
    area = m.lumped_area()
    f = np.zeros((s.n, 3))
    f[upper, 2] = -pressure * area[upper]
    ph.run(.1, force=lambda a: f * a, note="press-ramp")
    ph.run(.2, force=lambda a: f, note="press")
    height_pressed = float(s.x()[upper, 2].mean())
    pressed_min_z = float(s.x()[:, 2].min())
    ph.run(.1, force=lambda a: f * (1. - a), note="unload")
    s.set_force(0. * f)
    ph.run(.5, note="after")
    x = s.x()
    px, py = np.meshgrid(np.arange(x[:, 0].min() + .002, x[:, 0].max(), .004),
                         np.arange(x[:, 1].min() + .002, x[:, 1].max(), .004))
    probes = np.stack((px.ravel() + .0003, py.ravel() + .0002), 1)
    order = audit.facing_order(x, s.tris, probes)
    return [dict(config="ipn", kind=kind, pitch_mm=h * 1e3, dt=dt, pressure_Pa=pressure,
                 loaded_vertices=int(len(upper)), max_crossings=int(ph.worst), final_crossings=int(_audit(s)),
                 audits=len(ph.audits), probes=order["probes"], probes_by_hits=order["by_hits"],
                 layered_probes=order["layered"], order_ok=order["ok"], order_violations=order["violations"],
                 first_bad=order["first_bad"], folded_hinges=audit.folded_hinges(x, s.tris),
                 footprint_mm=[float(x[:, 0].min()) * 1e3, float(x[:, 0].max()) * 1e3],
                 min_z_mm=float(x[:, 2].min()) * 1e3, upper_height_pressed_mm=height_pressed * 1e3,
                 pressed_min_z_mm=pressed_min_z * 1e3, upper_height_final_mm=float(x[upper, 2].mean()) * 1e3,
                 loop_height_mm=float(x[:, 2].max()) * 1e3, peak_strain=ph.peak_strain,
                 peak_strain_press=max(p["strain"] for p in ph.log if p["phase"].startswith("press")),
                 phases=ph.log, first_crossing=next((t for t in ph.audits if t[1] > 0), None), **cost(s))]


# --------------------------------------------------------------------------- T4b four-layer stack


def stack(pitch=.0025, dt=2e-3, fabric=material.COTTON, size=.06, layers=4, pressure=30000., lift=.04,
          speed=.1, watch=None, **kw):
    """Round-1 T4b: four sheets, pinch a 20 mm square with nodal forces, unload, lift the top
    sheet by a driven 10 mm corner patch."""
    h = pitch
    kinds = ["hex0", "hex90", "hex30", "hex60"]
    shifts = [(0., 0.), (.4 * h, .3 * h), (.7 * h, -.35 * h), (-.3 * h, .6 * h)]
    parts = []
    z0, gap0 = 5e-4, 1.0e-3
    for k in range(layers):
        m = meshes.make(kinds[k % 4], size, size, h)
        x = m.xyz(origin=(shifts[k % 4][0], shifts[k % 4][1], z0 + k * gap0))
        driven = np.zeros(0, int)
        if k == layers - 1:
            driven = np.nonzero((m.uv[:, 0] <= .01 + 1e-9) & (m.uv[:, 1] <= .01 + 1e-9))[0]
        parts.append(ipn.Part(m, x, driven=driven, label="sheet%d" % k))
    s = ipn.Solver(parts, fabric, dt=dt, drag=2., device=DEVICE, self_contact=True,
                   shapes=[table_shape(fabric)], **kw)
    ph = Phases(s, watch)
    top = layers - 1
    drv = s.offsets[top] + parts[top].driven
    grip0 = s.x()[drv].copy()
    tri_label = np.concatenate([np.full(len(p.mesh.tris), k) for k, p in enumerate(parts)])
    px, py = np.meshgrid(np.linspace(.008, size - .008, 9), np.linspace(.008, size - .008, 9))
    probes = np.stack((px.ravel() + .00031, py.ravel() + .00017), 1)

    def heights():
        return [float(s.x(k)[:, 2].mean()) * 1e3 for k in range(layers)]
    ph.run(.3, note="settle")
    order_rest = audit.layer_order(s.x(), s.tris, tri_label, probes, list(range(layers)))
    h_rest = heights()
    m_top = parts[top].mesh
    area = m_top.lumped_area()
    centre = (np.abs(m_top.uv[:, 0] - size / 2.) <= .01) & (np.abs(m_top.uv[:, 1] - size / 2.) <= .01)
    f = np.zeros((s.n, 3))
    f[s.offsets[top] + np.nonzero(centre)[0], 2] = -pressure * area[centre]
    # the driven corner patch (10 mm, outside the pinch square) stays at its height during the pinch
    ph.run(.1, force=lambda a: f * a, note="pinch-ramp")
    ph.run(.2, force=lambda a: f, note="pinch")
    order_pinch = audit.layer_order(s.x(), s.tris, tri_label, probes, list(range(layers)))
    pinch_height = float(s.x(top)[centre, 2].mean()) * 1e3
    pinch_min_z = float(s.x()[:, 2].min()) * 1e3
    pinch_gaps = np.diff([float(s.x(k)[np.linalg.norm(parts[k].mesh.uv - size / 2., axis=1) < .006, 2].mean())
                          for k in range(layers)]) * 1e3
    ph.run(.1, force=lambda a: f * (1. - a), note="unload")
    s.set_force(0. * f)
    ph.run(.3, note="unpinch")
    order_after = audit.layer_order(s.x(), s.tris, tri_label, probes, list(range(layers)))
    h_after = heights()
    before = [s.x(k).copy() for k in range(layers)]

    def up(a):
        p = grip0.copy()
        p[:, 2] += a * lift
        return p
    ph.run(lift / speed, path=up, idx=drv, note="lift")
    ph.run(.3, path=lambda a: up(1.), idx=drv, note="hold")
    x = s.x()
    lower_lift = [float(s.x(k)[:, 2].max()) * 1e3 for k in range(layers - 1)]
    lower_shift = [float(np.linalg.norm((s.x(k) - before[k])[:, :2].mean(0))) * 1e3 for k in range(layers - 1)]
    tris_lower = s.tris[tri_label < top]
    order_lower = audit.layer_order(x, tris_lower, tri_label[tri_label < top], probes, list(range(layers - 1)))
    return [dict(config="ipn", pitch_mm=h * 1e3, dt=dt, layers=layers, pressure_Pa=pressure,
                 max_crossings=int(ph.worst), final_crossings=int(_audit(s)), audits=len(ph.audits),
                 order_rest=[order_rest["ok"], order_rest["probes"]],
                 order_pinch=[order_pinch["ok"], order_pinch["probes"]],
                 order_after=[order_after["ok"], order_after["probes"]],
                 order_lower_after_lift=[order_lower["ok"], order_lower["probes"]],
                 first_bad=order_pinch["first_bad"] or order_after["first_bad"] or order_lower["first_bad"],
                 heights_rest_mm=h_rest, heights_after_mm=h_after, pinch_top_height_mm=pinch_height,
                 pinch_min_z_mm=pinch_min_z, pinch_gaps_mm=[float(g) for g in pinch_gaps], phases=ph.log,
                 top_min_z_after_lift_mm=float(s.x(top)[:, 2].min()) * 1e3,
                 lower_max_z_after_lift_mm=lower_lift, lower_xy_shift_mm=lower_shift,
                 min_z_mm=float(x[:, 2].min()) * 1e3,
                 peak_strain=ph.peak_strain, first_crossing=next((t for t in ph.audits if t[1] > 0), None),
                 **cost(s))]


# --------------------------------------------------------------------------- CLI


def main(argv=None):
    global DEVICE
    ap = argparse.ArgumentParser()
    ap.add_argument("test")
    ap.add_argument("--kind", default="hex0")
    ap.add_argument("--pitch", type=float, default=2.5, help="mm")
    ap.add_argument("--dt", type=float, default=2., help="ms")
    ap.add_argument("--pair", default="table")
    ap.add_argument("--mu", type=float, default=None)
    ap.add_argument("--pressure", type=float, default=1000.)
    ap.add_argument("--pinch", type=float, default=0., help="mm")
    ap.add_argument("--speed", type=float, default=.1)
    ap.add_argument("--path", default="slack")
    ap.add_argument("--pad", default="wide")
    ap.add_argument("--fabric", default="cotton")
    ap.add_argument("--device", default=DEVICE)
    ap.add_argument("--tag", default="")
    ap.add_argument("--opt", default="{}", help="JSON of extra keyword arguments")
    a = ap.parse_args(argv)
    DEVICE = a.device
    kw = json.loads(a.opt)
    h, dt = a.pitch * 1e-3, a.dt * 1e-3
    extra = dict(tag=a.tag) if a.tag else None
    with Watch() as watch:
        if a.test == "cantilever":
            rows = cantilever(a.kind, h, watch=watch, **kw)
        elif a.test == "release":
            rows = release(dt, h, kind=a.kind, watch=watch, **kw)
        elif a.test == "hang":
            rows = hang(h, dt, kind=a.kind, pinch=a.pinch * 1e-3, watch=watch, **kw)
        elif a.test == "friction":
            rows = friction(a.pair, a.mu, pitch=h, dt=dt, watch=watch, **kw)
        elif a.test == "fold":
            rows = fold(h, dt, kind=a.kind, pressure=a.pressure, watch=watch, **kw)
        elif a.test == "stack":
            rows = stack(h, dt, pressure=a.pressure, watch=watch, **kw)
        else:
            from . import bench2b
            rows = bench2b.dispatch(a, h, dt, kw, watch)
    emit(a.test, rows, watch, extra)


if __name__ == "__main__":
    main()
