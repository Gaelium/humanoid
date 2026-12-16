"""A public development challenge for a handle hidden behind a mug."""
import argparse
import csv
from itertools import combinations
import json
from math import atan2, cos, degrees, pi, radians, sin
import sys
import time

import numpy as np

from robot import depth, depth_pose, home, home_domain, home_layout, home_view
from robot.ledger import canonical

from . import mug, optics, study
from .stats import elapsed, wilson

BATCH = "cxangle01"
ANGLES = (-135, -90, -67.5, -45, -22.5, 0, 22.5, 45, 67.5, 90, 135, 180)
# Layout name, top, x, y, drive, mug diameter, height, mass, wall taper variant, return sign.
LAYOUTS = {"table": (.705, .513, .120, .231, .074, .089, .245, False, 0),
           "bench": (.815, .561, .086, .365, .080, .100, .285, True, -1),
           "counter": (.940, .595, -.052, .305, .087, .104, .320, True, 1),
           "bar": (1.090, .608, .178, .351, .095, .102, .375, False, 0)}
METHODS = ("S", "D", "B", "BT", "BV")
EXTRA = {"BT": "R2", "BV": "L"}


def wrap(a):
    return atan2(sin(a), cos(a))


def scene(layout, offset):
    """The scorer knows this design. The estimator receives only images and calibration."""
    z, x, y, drive, diameter, height, mass, variant, skirt = LAYOUTS[layout]
    eye = home_view.calibration("right").eye
    bearing = atan2(y-eye[1], x+drive-eye[0])
    yaw = wrap(bearing+radians(offset)-(pi if variant else 0.))
    neighbors = [[.136, -.13, 0.]] if skirt else []
    world = dict(home_layout.nominal("mug"), x=x, y=y, z=z, drive=drive, yaw=yaw,
                 dims=[diameter, diameter, height, mass], aisle=1.18, skirt=skirt,
                 shape="variant" if variant else "standard", layout="development",
                 neighbors=neighbors, clutter=len(neighbors))
    if min(home_domain.support(world)) <= 0.:
        raise ValueError("Invalid support geometry")
    seed = int(study.digest((BATCH+"/"+layout).encode())[:8], 16)
    return dict(task="mug", seed=seed, mode="A", camera_mount="right"), world


def choose(frames, method):
    start, cpu = time.perf_counter(), time.process_time()
    calls = []

    def acquire():
        calls.append(EXTRA[method])
        return frames[calls[-1]]

    try:
        if method in ("S", "D"):
            room, info = mug.estimate("mug", frames["R"], method)
        else:
            room, info = mug.reobserve(frames["R"], acquire if method in EXTRA else None)
    except depth_pose.Unseen as exc:
        room, info = None, dict(refusal=str(exc))
    if len(calls) > 1:
        raise ValueError("Additional optical acquisition exceeded its bound")
    return room, dict(wall_s=round(time.perf_counter()-start, 6), cpu_s=round(time.process_time()-cpu, 6),
                      extra_s=round(info.get("extra_s", 0.), 6), extra_cpu_s=round(info.get("extra_cpu_s", 0.), 6),
                      second=calls[0] if calls else None, direction=info.get("direction"),
                      accepted=room is not None, refusal=info.get("refusal"), correct=False, target=False)


def screen(layout, offset):
    case, world = scene(layout, offset)
    with optics.rig("pair"):
        _, model, data, xml = home_view.initial(case, world)
    state = home.state_hash(data)
    frames = {slot: optics.observe(model, data, case["seed"], slot, "nominal") for slot in optics.SLOTS}
    decisions = {method: choose(frames, method) for method in METHODS}
    # Only the scorer sees object IDs. Recast rays after every choice is fixed.
    visible = {}
    ids = [model.geom("handle"+str(i)).id for i in range(4)]
    for slot in ("R", "L"):
        f = frames[slot]
        sensor = depth.Synthetic(f.camera, case["seed"] + (13571 if slot == "L" else 0))
        labels = home_view.labels(model, data, sensor, False)
        visible[slot] = int(np.sum((f.image > 0) & np.isin(labels, ids)))
    if state != home.state_hash(data):
        raise ValueError("Observation altered the scene")
    reports = {}
    for method, (room, rec) in decisions.items():
        if room is not None:
            quality = study.quality(world, room)
            truth = world["yaw"] + (pi if world["shape"] == "variant" else 0.)
            error = abs(degrees(wrap(room["yaw"]-truth)))
            rec.update(correct=error <= 15., target=quality["target"], error_deg=round(error, 4),
                       estimate_deg=round(degrees(room["yaw"]), 5), pose=quality["pose"])
        reports[method] = rec
    return dict(layout=layout, offset=offset, seed=case["seed"], state=state,
                model_sha256=study.digest(xml.encode()), room_sha256=study.digest(canonical(world).encode()),
                frames={k: f.digest for k, f in frames.items()}, visible=visible, methods=reports)


def jobs():
    return {f"{layout}/{offset}": (layout, offset) for layout in LAYOUTS for offset in ANGLES}


def metadata():
    spec = dict(layouts={k: list(v) for k, v in LAYOUTS.items()}, angles=list(ANGLES), methods=list(METHODS))
    paths = [study.ROOT/"cxsense"/p for p in ("mug.py", "handle.py", "angles.py", "mug_protocol.md")]
    result = study.identity(BATCH, spec, paths)
    result["cases_sha256"] = study.digest(study.compact(spec).encode())
    return result


def read():
    path = study.SCRATCH/BATCH
    manifest = json.loads((path/"manifest.json").read_text())
    data = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, data.splitlines()))
    if manifest["identity"] != metadata() or [r["id"] for r in rows] != list(jobs()):
        raise ValueError("Incomplete or incompatible panel")
    for r in rows:
        c, d = scene(r["layout"], r["offset"])
        if (r["seed"] != c["seed"] or r["room_sha256"] != study.digest(canonical(d).encode())
                or set(r["methods"]) != set(METHODS)):
            raise ValueError("Unmatched layout")
    return manifest, study.digest(data), rows


def indistinguishable(rows):
    """Report all incompatible heading pairs sharing bit-identical optical input."""
    result = []
    for a, b in combinations(rows, 2):
        if a["layout"] != b["layout"] or a["frames"]["R"] != b["frames"]["R"]:
            continue
        if abs(degrees(wrap(radians(a["offset"]-b["offset"])))) <= 30.:
            continue
        result.append(dict(layout=a["layout"], offsets=[a["offset"], b["offset"]],
                           repeat_identical=a["frames"]["R2"] == b["frames"]["R2"],
                           other_post_identical=a["frames"]["L"] == b["frames"]["L"]))
    return result


def summarize(rows):
    out = {}
    for method in METHODS:
        values = [r["methods"][method] for r in rows]
        n, k = len(values), sum(v["target"] for v in values)
        direct = sum(v["correct"] for v in values)
        accepted = sum(v["accepted"] for v in values)
        calls = [v for v in values if v["second"]]
        out[method] = dict(n=n, directed=direct, target=k, wrong_angle=accepted-direct, wrong_target=accepted-k,
                           refused=n-accepted, second=len(calls), wilson95=wilson(k, n),
                           cpu_s=elapsed([v["cpu_s"] for v in values]),
                           wall_s=elapsed([v["wall_s"] for v in values]),
                           extra_cpu_s=elapsed([v["extra_cpu_s"] for v in calls]) if calls else None,
                           extra_s=elapsed([v["extra_s"] for v in calls]) if calls else None)
    return out


def report(manifest, fingerprint, rows):
    out = {k: v for k, v in manifest["identity"].items() if k != "files"}
    out.update(commit=manifest["commit"], start=manifest["start"], rows_sha256=fingerprint,
               cpu_s=round(sum(r["cpu_s"] for r in rows), 3),
               wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
               max_rss_kib=max(r["max_rss_kib"] for r in rows), all=summarize(rows),
               aliases=indistinguishable(rows))
    for key, group in (("hidden", [r for r in rows if not r["visible"]["R"]]),
                       ("exposed", [r for r in rows if r["visible"]["R"]])):
        out[key] = summarize(group) if group else {}
    return out


def export(rows, stream):
    fields = ("accepted", "refusal", "direction", "second", "correct", "target", "error_deg",
              "estimate_deg", "pose", "cpu_s", "wall_s", "extra_cpu_s", "extra_s")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(("layout", "offset_deg", "seed", "R_sha256", "R2_digest16", "L_digest16",
                     "visible_R", "visible_L", "method", *fields))
    for row in rows:
        for method in METHODS:
            r = row["methods"][method]
            values = [r.get(k) for k in fields]
            writer.writerow((row["layout"], row["offset"], row["seed"], row["frames"]["R"],
                             row["frames"]["R2"][:16], row["frames"]["L"][:16],
                             row["visible"]["R"], row["visible"]["L"], method,
                             *(int(x) if isinstance(x, bool) else x for x in values)))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    args = ap.parse_args()
    if args.command in ("run", "resume"):
        study.checked_log(metadata(), args.command == "resume", jobs(), screen)
    else:
        manifest, fingerprint, rows = read()
        if args.command == "report":
            print(json.dumps(report(manifest, fingerprint, rows), indent=2, sort_keys=True, allow_nan=False))
        else:
            export(rows, sys.stdout)


if __name__ == "__main__":
    main()
