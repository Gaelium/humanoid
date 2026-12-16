"""cxcloth04. Static cuff quadrature, approach geometry and archived G3 traces."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import io
import json
from pathlib import Path
import platform
import resource
import subprocess
import time

import numpy as np

from .cuff import clipped, deviations, exact, forces, inward_target, outboard, strip

CHECKPOINT = "0db3004dc9689f8f8f0aa4af2199df5ce8d044ee"
CASES = {
    "pilelift": ["pilelift-0000-acd8cae3", "pilelift-0001-2214c8c0"],
    "pileband": ["pileband-0000-45bf4267", "pileband-0001-08864a30"],
}
HERE = Path(__file__).resolve().parent


def digest(data):
    return hashlib.sha256(data).hexdigest()


def baseline(name):
    return subprocess.check_output(["git", "show", f"{CHECKPOINT}:{name}"])


def material_grid():
    for radius in (2., 8.):
        for placement, aim in (("edge", 1.), ("inward", inward_target(radius, 4.))):
            for item, overlap in (("pile", .125), ("pile", .25), ("pile", .375), ("sock", .85)):
                for tilt in (-8., 0., 8.):
                    for opening in (8., 4., 0.):
                        section = outboard(radius, aim, opening, overlap, tilt)
                        for pitch in (4, 2, 1):
                            uv, tri, old = strip(item, pitch)
                            area = np.ptp(uv[:, 1])
                            ref = exact(section, float(area))
                            row = dict(
                                radius_mm=radius, placement=placement, aim_mm=aim,
                                article=item, overlap_mm=overlap, tilt_deg=tilt, gap_mm=opening,
                                pitch_mm=pitch, exact_N=ref.normal_sum, exact_center_mm=ref.pressure_center,
                            )
                            for method, stencil in (("original", old), ("clipped", clipped(uv, tri, section))):
                                y, _ = forces(uv, stencil, section)
                                errors = deviations(y, ref)
                                row[method+"_N"] = y.normal_sum
                                row[method+"_points"] = len(stencil.ids)
                                for k, v in errors.items():
                                    row[method+"_"+k] = v
                            yield row


def clearance():
    """Unloaded flat section only. Positive band length implies geometric contact."""
    rows = []
    for radius in (2., 8.):
        for placement, aim in (("edge", 1.), ("inward", inward_target(radius, 4.))):
            for error in (-2., 0., 2.):
                for d in (.125, .25, .375):
                    contact = outboard(radius, aim+error, 4., d, 0.)
                    lo, hi = contact.support
                    rows.append(dict(radius_mm=radius, placement=placement, aim_mm=aim,
                                     position_error_mm=error, overlap_mm=d,
                                     width_mm=hi-lo, touches=bool(hi>lo)))
    return rows


def clips(folder):
    records = json.loads(baseline("evidence/contactfilm.json"))
    output = {}
    for row in records:
        if row["source"] not in CASES["pilelift"]:
            continue
        data = (folder/Path(row["trace"]).name).read_bytes()
        if digest(data) != row["trace_sha256"]:
            raise ValueError("Archived pile clip differs from its index")
        frames = list(csv.DictReader(io.StringIO(data.decode())))
        if len(frames) != row["frames"]:
            raise ValueError("Missing clip observation")
        output[row["source"]] = (row["trace_sha256"], {
            round(float(f["t"]), 5): float(f["top_z"])*1000.+2. for f in frames})
    if set(output) != set(CASES["pilelift"]):
        raise ValueError("Incomplete archived clip pair")
    return output


def observations(local=None):
    """Read public 5 Hz TCP and 20 Hz load traces, plus optional local top-height bounds."""
    local = {} if local is None else clips(local)
    result = []
    # 274 mm base article, 74% top length, yaw .13 and 8/-14 mm top offsets.
    u = np.array([np.cos(.13), np.sin(.13)])
    v = np.array([-u[1], u[0]])
    edge = np.array([.54+.31+.008, -.014]) - .5*.274*.74*u
    for batch, names in CASES.items():
        source = baseline(f"evidence/runs/{batch}.0000.jsonl")
        records = [json.loads(line) for line in source.splitlines()]
        for name in names:
            row, = [r for r in records if r["id"] == name]
            m, c = row["metrics"], row["initial"]
            if (c["mode"] != "M" or c["task"] != "pile" or c["cell"] != "nominal"
                    or c["compression"] != .00085 or c["order"] != 2 or c["stiffness"] != 5e7):
                raise ValueError("Changed conditions")
            radius = 2. if c["short_end"] else 8.
            before = row["event_s"]["collision"]
            jaws = {round(r[0], 5): r for r in m["jaw_trace"]}
            paired = []
            for sample in m["trace"]:
                t = round(sample[0], 5)
                if sample[1] not in ("Touch", "Grip") or t >= before:
                    continue
                xy = np.array(sample[2:4])
                aim = float(1000.*(xy-edge) @ u)
                nominal_nose = (sample[4]-.783)*1000.-29.
                j = jaws[t]
                frame = dict(t_s=t, phase=sample[1], along_mm=aim,
                             across_mm=float(1000.*(xy-edge) @ v),
                             upright_nose_mm=nominal_nose, ideal_overlap_mm=9.-nominal_nose,
                             inner_half_gap_mm=j[4], outer_half_gap_mm=j[5],
                             inner_N=j[2], outer_N=j[3])
                if name in local:
                    upper = local[name][1][t]
                    frame.update(upper_surface_mm=upper, overlap_bound_mm=upper-nominal_nose)
                paired.append(frame)
            if not paired:
                raise ValueError("Missing pre-collision grip records")
            touched = [r for r in m["jaw_trace"] if r[1] in ("Touch", "Grip") and r[0]<before]
            result.append(dict(
                id=name, shard_sha256=digest(source), radius_mm=radius, pitch_mm=c["focus_mm"],
                collision_s=before, first_contact_s=m["contact_s"], peak_N=m["peak_contact_N"],
                clip_sha256=local[name][0] if name in local else None,
                pre_collision_peak_inner_N=max(r[2] for r in touched),
                pre_collision_peak_outer_N=max(r[3] for r in touched), paired=paired,
            ))
    return result


def metrics(rows):
    result = {}
    for label in ("original", "clipped"):
        active = [r for r in rows if r["exact_N"]>0.]
        detached = [r for r in rows if r["exact_N"]==0.]
        result[label] = dict(
            n=len(rows), passed=sum(r[label+"_passed"] for r in rows),
            active=len(active), active_pass=sum(r[label+"_passed"] for r in active),
            detached=len(detached), ghost=sum(r[label+"_N"]>=1e-12 for r in detached),
            missed=sum(r[label+"_N"]==0. for r in active),
            worst_abs_N=max(r[label+"_abs_N"] for r in rows),
            worst_vector_N=max(r[label+"_vector_error_N"] for r in rows),
            worst_center_mm=max((r[label+"_center_error_mm"] or 0.) for r in rows),
            threshold_disagreements=sum((r["exact_N"]>=.05)!=(r[label+"_N"]>=.05) for r in rows),
        )
    result["gains"] = sum(not r["original_passed"] and r["clipped_passed"] for r in rows)
    result["losses"] = sum(r["original_passed"] and not r["clipped_passed"] for r in rows)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--clips", type=Path, help="Only for separate optional remeasurement")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    start = time.perf_counter()
    out = args.out
    out.mkdir(exist_ok=False, parents=True)
    source = {name: digest((HERE/name).read_bytes()) for name in ("cuff.py", "access.py", "protocol04.md")}
    data = dict(batch="cxcloth04", utc=datetime.now(timezone.utc).isoformat(), source_sha256=source,
                checkpoint=CHECKPOINT, cpu_workers=1, python=platform.python_version(), numpy=np.__version__,
                revision=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip())
    if args.clips is not None:
        data.update(optional_clip_check=observations(args.clips))
    else:
        for name in ("robot/quadrature.py", "robot/textile.py"):
            if (HERE.parent/name).read_bytes() != baseline(name):
                raise ValueError("Changed control source")
        rows = list(material_grid())
        csv_path = out/"cxcloth04.csv"
        with csv_path.open("x", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
        data.update(records_sha256=digest(csv_path.read_bytes()),
                    scores=metrics(rows), clearance=clearance(), public_observations=observations())
    data.update(wall_s=time.perf_counter()-start, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    with (out/("cxcloth04_local.json" if args.clips else "cxcloth04.json")).open("x") as f:
        json.dump(data, f, allow_nan=False, indent=2)
        f.write("\n")


if __name__ == "__main__":
    main()
