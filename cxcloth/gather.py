"""cxcloth11. Measure raised material in an authenticated Grip prefix on CPU."""
import argparse
import json
import math
import os
import time
from uuid import uuid4

import numpy as np

from robot import ledger
from .access import HERE, digest
from .coupled_frames import scene, verify
from .coupled_log import now, write_json
from .coupled_setup import BASE, BEGIN, CELLS, GRIP, LIFT, MOVIE, fingerprint, serial
from .moving import longest

OUT = BASE.parent/"cxcloth11"
REFERENCE = (BEGIN+MOVIE-1)//MOVIE*MOVIE
THICKNESS, HALF_SPAN = 4., 32.  # mm


def aperture(tips, radius):
    """Return world center (m), local axes in columns and measured gap (mm)."""
    if tips.shape != (2, 12) or not np.isfinite(tips).all() or radius not in (2, 8):
        raise ValueError("Unexpected end geometry")
    direction = tips[0, :3]-tips[1, :3]
    distance = np.linalg.norm(direction)
    if distance <= 1.e-9:
        raise ValueError("Coincident end axes")
    x = direction/distance
    axes = tips[:, 3:].reshape(2, 3, 3)[:, :, 2]
    y = axes[0]
    if (np.max(abs(axes@x)) > 1.e-8 or abs(abs(y@axes[1])-1.) > 1.e-8
            or np.max(abs(np.linalg.norm(axes, axis=1)-1.)) > 1.e-8):
        raise ValueError("Nonparallel or skew cylinder axes")
    z = np.cross(x, y)
    if abs(z[2]) < math.cos(math.radians(30.)):
        raise ValueError("Hand too far from vertical")
    if z[2] < 0.:
        y, z = -y, -z
    return tips[:, :3].mean(axis=0), np.column_stack((x, y, z)), 1000.*distance-2.*radius


def clip(polygon, axis, limit, sign):
    """Clip an ordered convex polygon including interpolated observation fields."""
    if not len(polygon):
        return []
    result = []
    a = polygon[-1]
    da = sign*(a[axis]-limit)
    for b in polygon:
        db = sign*(b[axis]-limit)
        if (da < 0. < db) or (da > 0. > db):
            result.append(a+(b-a)*(da/(da-db)))
        if db >= 0.:
            result.append(b)
        a, da = b, db
    return result


def area(polygon):
    """Unsigned area in the undeformed chart, stored in the last two columns."""
    if len(polygon) < 3:
        return 0.
    a = polygon[0]
    s = 0.
    b = polygon[1]
    for c in polygon[2:]:
        s += (b[-2]-a[-2])*(c[-1]-a[-1])-(b[-1]-a[-1])*(c[-2]-a[-2])
        b = c
    return .5*abs(s)


def measure(q, faces, gap):
    """Columns in mm are local x y z, world rise, material u v. Integrate triangles."""
    if (q.ndim != 2 or q.shape[1] != 6 or not np.isfinite(q).all() or not np.isfinite(gap)
            or faces.ndim != 2 or faces.shape[1] != 3 or len(faces) == 0
            or faces.min() < 0 or faces.max() >= len(q)):
        raise ValueError("Unexpected top surface")
    throat = center = raised = 0.
    high = rise = -math.inf
    if gap > 0.:
        limits = np.array([.5*gap, HALF_SPAN])
        bounds = q[faces, :2]
        keep = np.all((bounds.min(axis=1) <= limits) & (bounds.max(axis=1) >= -limits), axis=1)
        for tri in q[faces[keep]]:
            part = tri
            for i, half in enumerate(limits):
                part = clip(part, i, -half, 1.)
                part = clip(part, i, half, -1.)
            covered = area(part)
            if covered <= 0.:
                continue
            throat += covered
            high = max(high, max(row[2] for row in part))
            rise = max(rise, max(row[3] for row in part))
            top = clip(part, 2, 0., 1.)
            center += area(top)
            raised += area(clip(top, 3, .5*THICKNESS, 1.))
    if not 0. <= raised <= center+1.e-7 <= throat+2.e-7:
        raise ValueError("Inconsistent nested areas")
    return dict(prism_mm2=throat, center_mm2=center, raised_mm2=raised,
                z_mm=high if throat else None, rise_mm=rise if throat else None)


class Cuff:
    """A passive callback for the existing 25 Hz geometry verifier."""
    def __init__(self, a):
        from mujoco import mjtGeom
        self.ids = [a.m.geom(k+"nose").id for k in a.arm.keys]
        self.radius = a.cell.end
        if (not np.all(a.m.geom_type[self.ids] == mjtGeom.mjGEOM_CYLINDER)
                or a.stack.layers[-1]["thickness"]*1000. != THICKNESS):
            raise ValueError("Different barrel or thickness")
        np.testing.assert_allclose(1000.*a.m.geom_size[self.ids, :2],
                                   [[self.radius, HALF_SPAN]]*2, atol=1.e-9, rtol=0.)
        self.chart = 1000.*a.sheets[-1].vertices[:, :2]
        self.faces = a.sheets[-1].triangles
        self.reference = None
        self.rows = []

    def __call__(self, tick, poses, cloth, stats, loads):
        if tick != REFERENCE and tick < GRIP:
            return
        x = cloth[-len(self.chart):].astype(float)
        if tick == REFERENCE:
            if loads[:, 0].max() > .001 or self.reference is not None:
                raise ValueError("Expected one unloaded reference")
            self.reference = x[:, 2].copy()
            return
        if self.reference is None:
            raise ValueError("Missing reference")
        center, basis, gap = aperture(poses[self.ids], self.radius)
        q = np.column_stack((1000.*(x-center)@basis, 1000.*(x[:, 2]-self.reference), self.chart))
        row = dict(tick=tick, gap_mm=gap, inboard_N=loads[0, 0], outboard_N=loads[1, 0],
                   lower_N=loads[:, 1].max(), **measure(q, self.faces, gap))
        self.rows.append(row)


def summarize(rows):
    """Keep all descriptive counts on Grip. The first Lift sample stands alone."""
    if [r["tick"] for r in rows] != list(range(GRIP, LIFT+1, MOVIE)):
        raise ValueError("Incomplete Grip or missing first Lift")
    grip = rows[:-1]
    def first(flags):
        row = next((r for r, flag in zip(grip, flags, strict=True) if flag), None)
        return {k: row[k] for k in ("tick", "gap_mm")} if row else None
    def peak(key):
        return max((r[key] for r in grip if r[key] is not None), default=None)

    outboard = np.array([r["outboard_N"] > .001 for r in grip])
    both = np.array([min(r["inboard_N"], r["outboard_N"]) >= .05 for r in grip])
    clear = np.array([r["gap_mm"] >= THICKNESS for r in grip])
    patch = np.array([r["raised_mm2"] >= THICKNESS**2 for r in grip])
    combined = both & patch & clear
    return dict(grip_frames=len(grip), first_outboard_mN=first(outboard), outboard_mN=int(outboard.sum()),
                first_bilateral_50mN=first(both), bilateral_50mN=int(both.sum()),
                open=sum(bool(r["gap_mm"] > 0.) for r in grip), nominal_clear=int(clear.sum()),
                occupied=sum(bool(r["prism_mm2"] > 0.) for r in grip),
                peak_z_mm=peak("z_mm"), peak_rise_mm=peak("rise_mm"), peak_center_mm2=peak("center_mm2"),
                peak_raised_mm2=peak("raised_mm2"), peak_lower_N=peak("lower_N"),
                patch_ticks=[r["tick"] for r, flag in zip(grip, patch, strict=True) if flag],
                combined_ticks=[r["tick"] for r, flag in zip(grip, combined, strict=True) if flag],
                consecutive=longest(combined), inspect=longest(combined) >= 2, lift=rows[-1])


def read(name):
    decoded = scene(name, "grip")
    record = decoded.record
    if not record["archive_control_ok"] or record["cell"]["reference_faults"]:
        raise ValueError("Unverified control or infeasible path")
    cuff = Cuff(decoded.a)
    checked = verify(decoded, cuff)
    history = record["grip"]
    closure = dict(exchanges=history["closure_ticks"], bilateral_50mN=history["bilateral_50mN"],
                   acquired_fraction=history["bite"], lower_peak_N=history["lower_peak_N"],
                   interference_tick=record["interference_tick"])
    return dict(input=checked, closure=closure, sampled=summarize(cuff.rows)), cuff.rows


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("cell", choices=CELLS)
    args = cli.parse_args()
    if os.environ.get("CUDA_VISIBLE_DEVICES") != "" or len(os.sched_getaffinity(0)) != 1:
        cli.error("Use cx.cool on one CPU lane")
    if OUT.resolve() != OUT:
        raise ValueError("Redirected output path")
    folder = OUT/f"{args.cell}-{uuid4().hex}"
    folder.mkdir(exist_ok=False, parents=True)
    sources = ("gather.py", "coupled_frames.py", "protocol11.md")
    header = dict(batch="cxcloth11", cell=args.cell, revision=ledger.revision(), utc=now(),
                  source_sha256={k: digest((HERE/k).read_bytes()) for k in sources})
    write_json(folder/"started.json", header)
    start, cpu = time.perf_counter(), time.process_time()
    result, rows = read(args.cell)
    report = dict(**header, **result, reference_tick=REFERENCE, rows_sha256=fingerprint(rows),
                  elapsed_s=time.perf_counter()-start, cpu_s=time.process_time()-cpu)
    write_json(folder/"rows.json", rows)
    write_json(folder/"summary.json", report)
    print(folder.name, json.dumps(serial(report), allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
