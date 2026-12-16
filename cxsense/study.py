"""Predeclared optical screen for G8. One CPU process. No Fable imports or hardware."""
import argparse
import csv
from datetime import datetime, timezone
import fcntl
from hashlib import sha256
import json
from math import atan2, cos, degrees, pi, sin
import os
import platform
import resource
import subprocess
import sys
import time

import mujoco
import numpy as np
import scipy
from scipy.optimize import linear_sum_assignment

from robot import depth_pose, home, home_percept, home_view, side_view
from robot.ledger import canonical

from . import optics, policy
from .audit import CHECKPOINT, ROOT, checkpoint, git_file
from .stats import elapsed, paired, wilson

SCRATCH = ROOT / ".local" / "cxsense"
BATCH = "cxview01"
SOURCES = ("audit.py", "optics.py", "policy.py", "study.py", "stats.py", "protocol.md", "__init__.py")
PAIRS = (("S", "R"), ("R0", "R"), ("R", "L"), ("R", "RR"), ("R", "RL"), ("RR", "RL"))


def digest(data):
    return sha256(data).hexdigest()


def compact(data):
    def convert(value):
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(f"Unexpected value {type(value)}")
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False, default=convert)


def requests():
    inputs = json.loads(git_file(CHECKPOINT, "scenes/sightmove.json"))
    cases = [dict(c, **inputs["common"], mode="A") for c in inputs["cases"]]
    if (len(cases) != 75 or len({(c["task"], c["cell"]) for c in cases}) != 75
            or any("cohort" in c or "room_spec" in c for c in cases)):
        raise ValueError("Expected exactly the public G8 panel")
    return cases


def profiles(case):
    return [p for p in optics.PROFILES if p != "glass" or case["task"] in optics.GLASS_TASKS]


def identity(batch, spec, extra=()):
    """Record the exact dependency tree used, including untracked changes if any."""
    sources = [ROOT/"cxsense"/name for name in SOURCES]
    sources.extend(sorted((ROOT/"robot").glob("*.py")))
    sources.extend(extra)
    files = {str(p.relative_to(ROOT)): digest(p.read_bytes()) for p in sources}
    return dict(batch=batch, checkpoint=CHECKPOINT, spec=spec,
                cases_sha256=digest(compact(requests()).encode()),
                files_sha256=digest(compact(files).encode()),
                files=files, python=platform.python_version(),
                packages=dict(numpy=np.__version__, mujoco=mujoco.__version__, scipy=scipy.__version__),
                threads={k: os.environ.get(k) for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS")})


def checked_log(meta, resume, jobs, run):
    """Append one complete case at a time. Explicit resumes require identical inputs."""
    name = meta["batch"]
    if not name.startswith("cx") or not name.isalnum():
        raise ValueError("Only local cx batches are allowed")
    path = SCRATCH/name
    SCRATCH.mkdir(parents=True, exist_ok=True)
    if any(n != "1" for n in meta["threads"].values()):
        raise ValueError("Source the isolated project environment for a single worker")
    with (SCRATCH/"worker.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        logs = path/"rows.jsonl"
        manifest = path/"manifest.json"
        if resume:
            prior = json.loads(manifest.read_text())
            if prior["identity"] != meta:
                raise ValueError("Cannot resume with different source, versions or protocol")
            previous = logs.read_bytes()
            if previous and not previous.endswith(b"\n"):
                raise ValueError("Truncated log. Preserve it for inspection.")
            done = [json.loads(line)["id"] for line in previous.splitlines()]
            if done != list(jobs)[:len(done)]:
                raise ValueError("Unexpected, missing or repeated requests")
        else:
            path.mkdir()
            commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
            start = datetime.now(timezone.utc).isoformat()
            manifest.write_text(compact(dict(identity=meta, commit=commit, start=start))+"\n")
            logs.touch(exist_ok=False)
            done = []
        with logs.open("a", encoding="utf-8") as out:
            for i, (key, job) in enumerate(jobs.items(), 1):
                if i <= len(done):
                    continue
                t, cpu = time.perf_counter(), time.process_time()
                result = run(*job)
                result.update(id=key, elapsed_s=round(time.perf_counter()-t, 5),
                              cpu_s=round(time.process_time()-cpu, 5),
                              max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
                print(compact(result), file=out, flush=True)
                if i % 10 == 0 or i == len(jobs):
                    print(f"{name} completed {i}/{len(jobs)}", file=sys.stderr, flush=True)


def neighbor_check(world, room):
    def xyz(d):
        return np.array([[d["drive"]+d["x"]+x, d["y"]+y, d["z"]+z]
                         for x, y, z in d.get("neighbors", ())]).reshape(-1, 3)
    a, b = xyz(world), xyz(room)
    if not len(a) or len(a) != len(b):
        return len(a) == len(b)
    delta = a[:, None, :] - b[None, :, :]
    ok = (np.linalg.norm(delta[:, :, :2], axis=-1) <= .015) & (abs(delta[:, :, 2]) <= .010)
    return bool(ok[linear_sum_assignment(~ok)].all())


def quality(world, room):
    """Scoring only. Never call in the estimator or with an unfixed choice."""
    pose = home_percept.pose_score(world, room)
    panels = side_view.score(world, room)
    missed = sum(not t["found"] for t in panels["faces"])
    gap = max([t.get("unmodeled_mm", 0.) for t in panels["faces"]] or [0.])
    sides = not missed and not panels["false"] and gap <= 5.
    neighbors = neighbor_check(world, room)
    angle = None
    if world["item"] == "mug":
        reference = world["yaw"] + (pi if world.get("shape") == "variant" else 0.)
        error = room["yaw"]-reference
        angle = abs(degrees(atan2(sin(error), cos(error))))
    target = bool(pose["meets"] and (angle is None or angle <= 15.))
    return dict(pose=bool(pose["meets"]), target=target, scene=bool(target and sides and neighbors),
                xy_mm=round(pose["xy_mm"], 4), dz_mm=round(pose["dz_mm"], 4),
                width_mm=round(pose["width_error_mm"], 4), height_mm=round(pose["size_error_mm"][2], 4),
                yaw_deg=round(pose["angle_deg"], 3), handle_deg=None if angle is None else round(angle, 3),
                neighbors=neighbors, sides=bool(sides), missed=missed, extra=panels["false"],
                uncovered_mm=round(gap, 3))


def choose(task, frames, method):
    selected = tuple(frames[name] for name in policy.METHODS[method])
    t = time.perf_counter()
    try:
        room, notes = policy.estimate(task, selected, baseline=method == "S", correction=method != "R0")
    except depth_pose.Unseen as exc:
        room, notes = None, dict(refusal=str(exc))
    return room, notes, round(time.perf_counter()-t, 6)


def screen(case, profile):
    task = case["task"]
    world = home_view.environment(case)
    with optics.rig("pair"):
        _, model, data, xml = home_view.initial(case, world)
    frames = {}
    render = {}
    state = home.state_hash(data)
    for slot in optics.SLOTS:
        start = time.perf_counter()
        f = optics.observe(model, data, case["seed"], slot, profile)
        frames[slot] = f
        render[slot] = dict(render_s=round(time.perf_counter()-start, 6), sha256=f.digest,
                            valid=int(np.count_nonzero(f.image)))
    if home.state_hash(data) != state:
        raise RuntimeError("Frame acquisition altered the stowed state")
    # Every policy fixes its estimate before any access to scoring information.
    outputs = {k: choose(task, frames, k) for k in policy.METHODS}
    measurement = {}
    for method, (room, note, seconds) in outputs.items():
        report = dict(seconds=seconds, accepted=room is not None, refusal=note.get("refusal"),
                      pose=False, target=False, scene=False, observed=note.get("observed"),
                      levelled=sum(v["levelled"] for v in note.get("calibration", ())))
        if room is not None:
            report.update(quality(world, room))
            report["estimate_sha256"] = digest(compact(room).encode())
        measurement[method] = report
    return dict(task=task, cell=case["cell"], profile=profile, seed=case["seed"],
                room_sha256=digest(canonical(world).encode()), initial_sha256=state,
                xml_sha256=digest(xml.encode()), render=render, methods=measurement)


def jobs():
    return {f"{c['task']}/{c['cell']}/{p}": (c, p) for c in requests() for p in profiles(c)}


def metadata():
    return identity(BATCH, dict(package="pair", profiles=list(optics.PROFILES),
                                methods={k: list(v) for k, v in policy.METHODS.items()}))


def read():
    path = SCRATCH/BATCH
    manifest = json.loads((path/"manifest.json").read_text())
    data = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, data.splitlines()))
    if manifest["identity"] != metadata() or [r["id"] for r in rows] != list(jobs()):
        raise ValueError("Incomplete or incompatible batch")
    ref = checkpoint()
    for r, (c, profile) in zip(rows, jobs().values()):
        key = c["task"], c["cell"], "A"
        if ((r["task"], r["cell"], r["seed"], r["profile"]) != (*key[:2], c["seed"], profile)
                or r["room_sha256"] != ref[key]["room"] or r["initial_sha256"] != ref[key]["state"]
                or set(r["methods"]) != set(policy.METHODS) or set(r["render"]) != set(optics.SLOTS)):
            raise ValueError(f"Invalid linkage for {key}")
    return manifest, digest(data), rows


def summarize(rows):
    n = len(rows)
    report = dict(cases=n, methods={}, paired={})
    for method in policy.METHODS:
        values = [r["methods"][method] for r in rows]
        npose, ntarget, nscene = [sum(z[metric] for z in values) for metric in ("pose", "target", "scene")]
        accepted = sum(z["accepted"] for z in values)
        used = [z for z in values if z["accepted"]]
        report["methods"][method] = dict(
            pose=npose, target=ntarget, scene=nscene, target_wilson95=wilson(ntarget, n),
            refusal=n-accepted, wrong_target=accepted-ntarget, wrong_scene=accepted-nscene,
            missed_sides=sum(z["missed"] for z in used), false_sides=sum(z["extra"] for z in used),
            used_floor=sum(z["levelled"] > 0 for z in used),
            estimator_s=elapsed([z["seconds"] for z in values]),
            accepted_xy_mm=elapsed([z["xy_mm"] for z in used]) if used else None)
    for old, new in PAIRS:
        def series(m, metric):
            return {(r["task"], r["cell"]): r["methods"][m][metric] for r in rows}
        report["paired"][old+"->"+new] = {}
        for metric in ("target", "scene"):
            values = paired(series(new, metric), series(old, metric))
            report["paired"][old+"->"+new][metric] = {k: v for k, v in values.items()
                                                        if k in ("gains", "losses", "delta_pp", "task_mix95_pp")}
    return report


def report(manifest, log_hash, rows):
    ref = checkpoint()
    matches = sum(r["render"]["R"]["sha256"] == ref[r["task"], r["cell"], "A"]["image"]
                  for r in rows if r["profile"] == "nominal")
    identity = {k: v for k, v in manifest["identity"].items() if k != "files"}
    return dict(identity, start=manifest["start"], commit=manifest["commit"], rows_sha256=log_hash,
                wall_s=round(sum(r["elapsed_s"] for r in rows), 2), cpu_s=round(sum(r["cpu_s"] for r in rows), 2),
                max_rss_kib=max(r["max_rss_kib"] for r in rows), matching_checkpoint_images=matches,
                results={p: summarize([r for r in rows if r["profile"] == p]) for p in optics.PROFILES})


def export(rows, stream):
    fields = ("accepted", "refusal", "pose", "target", "scene", "xy_mm", "dz_mm", "width_mm", "height_mm",
              "yaw_deg", "handle_deg", "neighbors", "sides", "missed", "extra", "uncovered_mm", "observed",
              "levelled", "seconds")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(("task", "cell", "profile", "method", "frame_digest16", "estimate_digest16", *fields))
    for r in rows:
        for method, slots in policy.METHODS.items():
            rec = r["methods"][method]
            images = [r["render"][s]["sha256"] for s in slots]
            abbreviation = digest(compact(images).encode())[:16]
            values = [rec.get(k) for k in fields]
            writer.writerow((r["task"], r["cell"], r["profile"], method, abbreviation,
                             rec.get("estimate_sha256", "")[:16],
                             *(int(x) if isinstance(x, bool) else x for x in values)))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    args = ap.parse_args()
    if args.command in ("run", "resume"):
        checked_log(metadata(), args.command == "resume", jobs(), screen)
    else:
        manifest, fingerprint, rows = read()
        if args.command == "report":
            print(json.dumps(report(manifest, fingerprint, rows), indent=2, sort_keys=True, allow_nan=False))
        else:
            export(rows, sys.stdout)


if __name__ == "__main__":
    main()
