"""cxcloth07. Fixed material sampling on settled cuffs at recorded hand poses.

Each sample is a separate zero-velocity pressure calculation. The archived
dynamic response is retained as a diagnostic only. No simulation stepping.
"""
import argparse
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import time

import numpy as np

from .access import CASES, CHECKPOINT, HERE, digest
from .material_sites import Clipped, contact_sites, pressure
from .reaction import journal, public_row, save
from .transport import frame

RULES = ("nodes", "orbit12", "aligned12", "stagger12", "aligned24", "stagger24", "aligned48", "stagger48")


def errors(result, ref, *, check=False):
    """Convergence is checked independently of the proposed rules."""
    scalar = abs(result.load-ref.load)
    vector = float(np.linalg.norm(result.vector-ref.vector))
    limit = max(.000025, .005*ref.load) if check else max(.00025, .10*ref.load)
    hit = result.load > 1.e-12
    active = ref.load > 1.e-12
    resolved = ref.load > .001
    dx, dy = None, None
    if hit and active:
        dx, dy = map(float, np.abs(result.center[:2]-ref.center[:2]))
    if active:
        passed = max(scalar, vector) <= limit
        if resolved:
            passed = passed and hit and dx <= (.02 if check else .10) and dy <= (.25 if check else 2.)
    else:
        passed = max(result.load, vector) <= 1.e-12
    return dict(scalar_N=scalar, vector_N=vector, center_x_mm=dx, center_y_mm=dy,
                missed=resolved and not hit, ghost=not active and hit, passed=bool(passed))


def overview(rows):
    reference = [r for r in rows if r["rule"] == "nodes"]
    converged = all(r["ref_ok"] for r in reference)
    answer = {}
    for kind in RULES:
        data = [r for r in rows if r["rule"] == kind]
        resolved = [r for r in data if r["reference_N"] > .001]
        positive = [r for r in data if r["reference_N"] > 1.e-12]
        detached = len(data)-len(positive)
        if len(data) != len(reference) or not resolved or not detached:
            raise ValueError("Insufficient reference coverage")
        gain = sum(r["passed"] and not q["passed"] for r, q in zip(data, reference, strict=True))
        loss = sum(not r["passed"] and q["passed"] for r, q in zip(data, reference, strict=True))
        positive_pass = sum(r["passed"] for r in positive)
        missed = sum(r["missed"] for r in data)
        ghost = sum(r["ghost"] for r in data)
        point_ratio = data[0]["sites_total"]/reference[0]["sites_total"]
        answer[kind] = dict(
            passed=sum(r["passed"] for r in data), active=len(positive), active_pass=positive_pass,
            resolved=len(resolved), missed=missed, detached=detached, ghost=ghost,
            max_N=max(r["scalar_N"] for r in data), max_vector_N=max(r["vector_N"] for r in data),
            mean_active_error_N=float(np.mean([r["scalar_N"] for r in positive])),
            gains_vs_nodes=gain, losses_vs_nodes=loss,
            top_sites=data[0]["sites_top"], all_sites=data[0]["sites_total"], site_ratio=point_ratio,
            cleared=bool(converged and positive_pass >= .95*len(positive)
                         and not (missed or ghost) and point_ratio <= 1.5))
    # Same body poses and historical observed loads across all rules.
    blank = [r for r in reference if r["pad"] == "inboard" and r["dynamic_N"] == 0.
             and r["reference_N"] > .001]
    return dict(poses=len(reference), reference_failures=sum(not r["ref_ok"] for r in reference),
                max_reference_N=max(r["ref_delta_N"] for r in reference),
                max_reference_vector_N=max(r["ref_vector_N"] for r in reference),
                stationary_resolved_dynamic_zero=len(blank),
                also_zero_in_original_rule=sum(r["missed"] for r in blank), rules=answer)


def sample_ticks(times, dt, thresholds, stop_s):
    stop = round(stop_s/dt)
    regular = list(range(round(10.20/dt), stop, round(.020/dt)))
    if len(regular) != 63 or len(thresholds) != 3 or not all(x["reached"] for x in thresholds):
        raise ValueError("Unexpected registered closing window")
    gaps = {round(a["at_s"]/dt): int(a["threshold_mm"]) for a in thresholds}
    if sorted(gaps.values()) != [0, 4, 8] or max(gaps) != stop:
        raise ValueError("Unmatched gap crossings")
    for tick in sorted(set(regular).union(gaps)):
        index = int(tick-times[0])
        if not 0 <= index < len(times) or times[index] != tick:
            raise ValueError("Missing registered pose")
        yield index, gaps.get(tick)


def collect(folder, progress, case):
    from robot import coupled_room, home_layout

    row, shard = public_row(CASES["pilelift"][case])
    c, metrics = row["initial"], row["metrics"]
    path = folder/f"cxcloth05_{case}"
    encoded = (path/f"cxcloth05_{case}.json").read_bytes()
    report = json.loads(encoded)
    pose_file = path/"positions.npz"
    meta, arrays, hashes = journal(progress, row)
    if (report["id"] != row["id"] or report["checkpoint"] != CHECKPOINT
            or report["status"] != "complete" or not report["replay"]["passed"]
            or report["journal"] != hashes or report["shard_sha256"] != shard
            or report["local_sha256"] != digest(pose_file.read_bytes())
            or report["replay"]["state_sha256"] != meta["rigid"] or c["stiffness"] != 5.e7):
        raise ValueError("Require a verified reaction replay and original contact parameters")
    z = dict(room=home_layout.nominal("pile"), grasp="a", compression=c["compression"])
    stack, combined, _, origin, sheets = coupled_room.pile(z, c["focus_mm"])
    if combined.hash() != metrics["mesh_sha256"] or [s.hash() for s in sheets] != metrics["sheet_sha256"]:
        raise ValueError("Material charts changed")
    sheet = sheets[-1]
    top = stack.layers[-1]
    basis = frame(top["yaw"])
    radius = report["analysis"]["radius_mm"]
    if top["thickness"] != .004 or radius != (2. if c["short_end"] else 8.):
        raise ValueError("Different skin or barrel")
    with np.load(pose_file, allow_pickle=False) as raw:
        if (not np.array_equal(origin, raw["origin"])
                or not np.array_equal(raw["ticks"], np.arange(meta["steps"])+meta["activate"])):
            raise ValueError("Mismatched journal and positions")

        def local(points):
            return 1000.*(points-origin)@basis+[500.*top["size"][0], 0., 0.]

        ticks = raw["ticks"]
        centers = local(raw["centers"])
        axes = raw["axes"]@basis
        toward_palm = raw["packet"][:, :, 3]@basis
    pos = local(arrays["w_before"][-len(sheet.vertices):])
    control = Clipped(sheet, pos)
    lower_sites = sum(len(g.vertices)+len(g.edges) for g in sheets[:-1])
    rules = {name: contact_sites(sheet, name) for name in RULES}
    sites = {key: (rule.points(pos), 1.e6*rule.area) for key, rule in rules.items()}
    if len(rules["nodes"].ids) != len(sheet.vertices)+len(sheet.edges):
        raise ValueError("Original sampling changed")
    info = dict(id=row["id"], radius_mm=radius, replay_sha256=digest(encoded),
                original_revision=row["revision"], sheet_sha256=sheet.hash(),
                before_sha256=digest(pos.astype("<f8").tobytes()))
    rows = []
    for i, gap in sample_ticks(ticks, c["dt"], report["analysis"]["opening_samples"],
                               report["replay"]["first_pad_s"]):
        for k, pad in enumerate(("inboard", "outboard")):
            center, axis = centers[i, k], axes[i, k]
            if (abs(axis@axis-1.) > 1.e-10 or np.max((pos-center)@toward_palm[i, k]) >= 0.):
                raise ValueError("Material outside the distal half assumption")
            coarse = control.integrate(center, axis, radius, 32, 16)
            fine = control.integrate(center, axis, radius, 64, 32)
            check = errors(coarse, fine, check=True)
            for name, (points, area) in sites.items():
                result = pressure(points, area, center, axis, radius)
                rows.append(dict(
                    case=case, radius_mm=radius, tick=int(ticks[i]), crossing_mm=gap,
                    pad=pad, rule=name, sites_top=len(area), sites_total=len(area)+lower_sites,
                    dynamic_N=float(arrays["journal"][i, k, 2, 0]), reference_N=fine.load,
                    ref_delta_N=check["scalar_N"], ref_vector_N=check["vector_N"], ref_ok=check["passed"],
                    result_N=result.load, **errors(result, fine)))
    return dict(**info, **overview(rows)), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replays", type=Path, required=True)
    parser.add_argument("--progress", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if (len(os.sched_getaffinity(0)) != 1 or os.environ.get("CUDA_VISIBLE_DEVICES") != ""
            or os.environ.get("MUJOCO_GL") != "disable" or os.environ.get("OPENBLAS_NUM_THREADS") != "1"):
        raise RuntimeError("Use a single CPU worker, disabled rendering and no GPU")
    subprocess.run(["git", "diff", "--quiet", CHECKPOINT, "--", "robot"], check=True)
    start = time.monotonic()
    args.out.mkdir(exist_ok=False, parents=True)
    out = dict(batch="cxcloth07", checkpoint=CHECKPOINT, utc=datetime.now(timezone.utc).isoformat(),
               revision=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
               source_sha256={k: digest((HERE/k).read_bytes()) for k in
                             ("site_replay.py", "material_sites.py", "transport.py", "access.py",
                              "reaction.py", "protocol07.md")},
               python=platform.python_version(), numpy=np.__version__, cpu_workers=1, gpu=False)
    save(args.out/"started.json", out)
    entries = []
    path = args.out/"cxcloth07.csv"
    with path.open("x", newline="") as stream:
        for case in (0, 1):
            entry, rows = collect(args.replays, args.progress, case)
            save(args.out/f"case_{case}.json", entry)
            entries.append(entry)
            writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
            if case == 0:
                writer.writeheader()
            for row in rows:
                writer.writerow({k: format(v, ".10g") if isinstance(v, float) else v
                                 for k, v in row.items()})
            stream.flush()
    cleared = [rule for rule in RULES if all(record["rules"][rule]["cleared"] for record in entries)]
    out.update(cases=entries, cleared=cleared, table_sha256=digest(path.read_bytes()),
               wall_s=time.monotonic()-start, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    save(args.out/"cxcloth07.json", out)


if __name__ == "__main__":
    main()
