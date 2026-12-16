"""cxrefresh01. Stationary single-camera worktop recheck with blinded late changes."""
import argparse
from collections import Counter
import csv
import json
from math import hypot
import sys
import time

import numpy as np

from robot import home, home_domain, home_view
from robot.ledger import canonical

from . import fixture_store, fresh, optics, study
from .stats import elapsed, paired, wilson

BATCH = "cxrefresh01"
OUT = study.SCRATCH/BATCH
TASKS = ("cup", "mug", "bowl", "plate", "spoon", "block", "scrubber", "palmbrush")
CELLS = ("nominal", "same", "item", "room", "both")
VISIBLE = ("forward", "lateral", "can")
STATIC = ("repeat", "dusk", "glare", "drift")
LATE = {"late_lateral": "lateral", "late_can": "can"}
EXPOSURES = ("repeat", *VISIBLE, *STATIC[1:], "outage")
SCENARIOS = (*EXPOSURES, *LATE)
METHODS = ("N", "F", "D", "V")


def jobs():
    cases = {(c["task"], c["cell"]): c for c in study.requests() if c["task"] in TASKS}
    if set(cases) != {(t, cell) for t in TASKS for cell in CELLS}:
        raise ValueError("Missing worktop request")
    return {f"{t}/{cell}": (cases[t, cell],) for t in TASKS for cell in CELLS}


def metadata():
    spec = dict(requests=list(jobs()), methods=list(METHODS), exposures=list(EXPOSURES),
                aliases=LATE, visible=list(VISIBLE), package="checkpoint")
    files = [study.ROOT/"cxsense"/p for p in ("refresh.py", "fresh.py", "refresh_protocol.md", "fixture_store.py")]
    return study.identity(BATCH, spec, files)


def perturb(room, condition):
    """Scenery construction only. Existing neighbors are stationary in the chassis frame."""
    if condition not in VISIBLE or room["item"] not in TASKS:
        raise ValueError("Unsupported perturbation")
    dx, dy = (.020 if condition == "forward" else 0.), (-.020 if condition == "lateral" else 0.)
    neighbors = [[x-dx, y-dy, z] for x, y, z in room.get("neighbors", [])]
    if len(neighbors) != room["clutter"]:
        raise ValueError("Inconsistent scene")
    if condition == "can":
        if any(hypot(x, y+.210) <= .058 for x, y, _ in neighbors):
            raise ValueError("New obstacle overlaps an existing canister")
        neighbors.append([0., -.210, 0.])
    result = dict(room, x=room["x"]+dx, y=room["y"]+dy, neighbors=neighbors, clutter=len(neighbors))
    if min(home_domain.support(result)) <= 0.:
        raise ValueError("Out-of-support article")
    return result


def render(case):
    """Only normalized depth and camera calibration will reach either recheck."""
    world = home_view.environment(case)
    if case["camera_mount"] != "right" or min(home_domain.support(world)) <= 0.:
        raise ValueError("Unsupported worktop control")
    _, model, data, xml = home_view.initial(case, world)
    state = home.state_hash(data)
    original = optics.observe(model, data, case["seed"], "R", "nominal")
    frames = {name: optics.observe(model, data, case["seed"], "R2", "nominal" if name == "repeat" else name)
              for name in STATIC}
    frames["outage"] = optics.Frame(original.camera, np.zeros_like(original.image))
    scenes = {}
    for key in VISIBLE:
        changed = perturb(world, key)
        _, other, pose, shape = home_view.initial(case, changed)
        # Guard against unintentionally moving other clutter with the target.
        for i in range(world["clutter"]):
            name = f"neighbor{i}"
            if not np.allclose(pose.geom(name).xpos, data.geom(name).xpos, rtol=0., atol=2.e-6):
                raise ValueError("Existing canister moved")
        article = other.body_rootid[other.geom_bodyid] == other.body("article").id
        for g1, g2 in pose.contact.geom:
            if ((article[g1] and other.geom(g2).name.startswith("neighbor")) or
                    (article[g2] and other.geom(g1).name.startswith("neighbor"))):
                raise ValueError("New article-to-canister contact")
        before = home.state_hash(pose)
        frames[key] = optics.observe(other, pose, case["seed"], "R2", "nominal")
        if home.state_hash(pose) != before:
            raise ValueError("Rendering altered the scene")
        scenes[key] = dict(room=study.digest(canonical(changed).encode()), state=before,
                           model=study.digest(shape.encode()))
    if home.state_hash(data) != state:
        raise ValueError("Observation changed the initial state")
    control = dict(task=case["task"], cell=case["cell"], seed=case["seed"],
                   state=state, room=study.digest(canonical(world).encode()), model=study.digest(xml.encode()),
                   image=original.digest, changes=scenes)
    return original, frames, control


def timed(function, *args):
    start, cpu = time.perf_counter(), time.process_time()
    value = function(*args)
    return value, dict(wall_s=round(time.perf_counter()-start, 6), cpu_s=round(time.process_time()-cpu, 6))


def evaluate(task, first, original, second):
    """No scene, timing signal, labels, seeds, scenario or future observations."""
    direct, d = timed(fresh.direct, original, second)
    fitted, f = timed(fresh.refit, task, first, second)
    return dict(frame=second.digest, D={**direct, **d}, F={**fitted, **f}, N="pass",
                V=fresh.veto(fitted, direct))


def screen(case):
    original, frames, control = render(case)
    (first, refusal), duration = timed(fresh.fit, case["task"], original)
    decisions = {name: evaluate(case["task"], first, original, frames[name]) for name in EXPOSURES}
    # The alternative futures use the very same bytes and prior choices.
    for name in LATE:
        decisions[name] = dict(decisions["repeat"], alias="repeat")
    estimate = study.digest(study.compact(first).encode()) if first is not None else None
    archive = fixture_store.save(OUT/"frames", original, frames, EXPOSURES)
    return dict(control, fit=duration, refusal=refusal, estimate=estimate, scenarios=decisions, archive=archive)


def result(row, name, method):
    d = row["scenarios"][name]
    return d[method] if method in ("N", "V") else d[method]["result"]


def verify(row, case, ref):
    key = case["task"], case["cell"], "S"
    target = ref[key]
    if ((row["task"], row["cell"], row["seed"]) != (*key[:2], case["seed"]) or
            any(row[k] != target[k] for k in ("seed", "image", "state", "room")) or
            (row["estimate"] is None) != bool(row["refusal"]) or
            set(row["changes"]) != set(VISIBLE) or set(row["scenarios"]) != set(SCENARIOS)):
        raise ValueError("Unmatched checkpoint or incomplete scenarios")
    for name, d in row["scenarios"].items():
        if d["N"] != "pass" or d["V"] != fresh.veto(d["F"], d["D"]):
            raise ValueError("Inconsistent decision")
        if name in LATE:
            if d != dict(row["scenarios"]["repeat"], alias="repeat"):
                raise ValueError("A post-check event leaked into the decision")
        elif d.get("alias") or d["frame"] == row["image"]:
            raise ValueError("Expected a new image")
    camera = home_view.calibration("right")
    if row["scenarios"]["outage"]["frame"] != study.digest(bytes(camera.width*camera.height*2)):
        raise ValueError("Outage pixels changed")


def read():
    meta = json.loads((OUT/"manifest.json").read_text())
    raw = (OUT/"rows.jsonl").read_bytes()
    records = list(map(json.loads, raw.splitlines()))
    pending = jobs()
    if meta["identity"] != metadata() or [r["id"] for r in records] != list(pending):
        raise ValueError("Incomplete or incompatible batch")
    ref = study.checkpoint()
    for row, (case,) in zip(records, pending.values(), strict=True):
        verify(row, case, ref)
        fixture_store.load(OUT/"frames", row, EXPOSURES)
    return meta, study.digest(raw), records


def counts(rows, name, method):
    n = len(rows)
    values = Counter(result(r, name, method) for r in rows)
    return dict(n=n, changed=values["changed"], unknown=values["unknown"], unflagged=values["pass"])


def metric(name):
    if name in VISIBLE:
        return "changed", "changed"
    if name == "outage":
        return "unknown", "unknown"
    if name in STATIC:
        return "pass", "unflagged"
    raise ValueError("No independent late-change trials")


def summary(rows, name):
    by_method = {m: counts(rows, name, m) for m in METHODS}
    if name in LATE:
        return dict(shared_with="repeat", detectable_events=0, counts=by_method)
    required, field = metric(name)
    for z in by_method.values():
        z["wilson95"] = wilson(z[field], z["n"])
    def series(method):
        return {(r["task"], r["cell"]): result(r, name, method) == required for r in rows}
    return dict(endpoint=field, counts=by_method, D_vs_F=paired(series("D"), series("F")))


def gate(eligible, cpu_s):
    n = len(eligible)
    fails = []
    if n < 35:
        fails.append("few_initial_estimates")
    for name in VISIBLE:
        if counts(eligible, name, "D")["changed"]*10 < 9*n:
            fails.append(name)
    if counts(eligible, "outage", "D")["unknown"] != n:
        fails.append("outage")
    if counts(eligible, "repeat", "D")["unflagged"]*20 < 19*n:
        fails.append("false_pause")
    if cpu_s > .050:
        fails.append("cpu")
    return dict(retain=not fails, failures=fails)


def report(meta, digest, rows):
    eligible = [r for r in rows if r["estimate"] is not None]
    costs = {m: {k: elapsed([r["scenarios"][name][m][k] for r in rows for name in EXPOSURES])
                 for k in ("cpu_s", "wall_s")} for m in ("F", "D")}
    costs["initial"] = {k: elapsed([r["fit"][k] for r in rows]) for k in ("cpu_s", "wall_s")}
    timing = [r["scenarios"][k]["D"]["cpu_s"] for r in rows for k in EXPOSURES]
    info = {k: v for k, v in meta["identity"].items() if k != "files"}
    info.update(commit=meta["commit"], start=meta["start"], rows_sha256=digest,
                wall_s=round(sum(r["elapsed_s"] for r in rows), 3), cpu_s=round(sum(r["cpu_s"] for r in rows), 3),
                max_rss_kib=max(r["max_rss_kib"] for r in rows), cost=costs,
                refusals=[r["id"] for r in rows if not r["estimate"]], eligible=len(eligible),
                decision=gate(eligible, float(np.quantile(timing, .95))),
                results={k: summary(eligible, k) for k in SCENARIOS} if eligible else {},
                all_direct={k: counts(rows, k, "D") for k in EXPOSURES})
    return info


def export(rows, stream):
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(("task", "cell", "refusal", "scenario", "N", "F", "D", "V", "F_reason", "F_refusal",
                     "center_mm", "axis_deg", "D_reason", "before", "pairs", "most_lost", "peak",
                     "F_cpu_s", "F_wall_s", "D_cpu_s", "D_wall_s", "first_sha16", "last_sha16", "alias"))
    for r in rows:
        for name in SCENARIOS:
            d = r["scenarios"][name]
            fit, direct = d["F"], d["D"]
            cost = [d[m][k] for m in ("F", "D") for k in ("cpu_s", "wall_s")] if "alias" not in d else [""]*4
            writer.writerow((r["task"], r["cell"], r["refusal"], name,
                             *(result(r, name, m) for m in METHODS),
                             *(fit.get(k) for k in ("reason", "refusal", "center_mm", "axis_deg")),
                             *(direct.get(k) for k in ("reason", "before", "pairs", "most_lost", "peak")),
                             *cost, r["image"][:16], d["frame"][:16], d.get("alias")))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    command = ap.parse_args().command
    if command in ("run", "resume"):
        study.checked_log(metadata(), command == "resume", jobs(), screen)
        return
    meta, digest, rows = read()
    if command == "report":
        print(json.dumps(report(meta, digest, rows), indent=2, sort_keys=True, allow_nan=False))
    else:
        export(rows, sys.stdout)


if __name__ == "__main__":
    main()
