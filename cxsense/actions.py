"""Camera-only execution pilot on the unchanged G8 plant and frozen solver."""
import argparse
import csv
import gc
from io import StringIO
import json
import sys
import time

from cx import frozen
from robot import depth_pose
from robot.ledger import canonical

from . import audit, handle, optics, policy, study, tape
from .stats import elapsed, paired

BATCH = "cxview02"
PANEL = (("mug", "both"), ("mug", "nominal"), ("mug", "same"), ("mug", "item"),
         ("mug", "room"), ("plate", "room"), ("bin", "both"), ("bowl", "nominal"), ("shelf", "room"))
METHODS = ("A", "S", "R", "H")
SOURCES = ("cxsense/actions.py", "cxsense/handle.py", "cxsense/tape.py", "cxsense/action_protocol.md",
           "cx/__init__.py", "cx/frozen.py", "cx/reference.py", "scripts/transfer_set.py",
           "scripts/house_trials.py", "scripts/challenges.py", "scenes/sightmove.json", "scenes/sidescan.json")


def metadata(fingerprint):
    for scene in ("sightmove", "sidescan"):
        path = f"scenes/{scene}.json"
        if (study.ROOT/path).read_bytes() != audit.git_file(audit.CHECKPOINT, path):
            raise ValueError("Modified G8 requests")
    spec = dict(package="checkpoint", methods=list(METHODS), panel=[list(k) for k in PANEL],
                fable=audit.FABLE, reviewed_modules_sha256=fingerprint)
    return study.identity(BATCH, spec, [study.ROOT/p for p in SOURCES])


def archived():
    data = audit.git_file(audit.FABLE, "fable/evidence/fxsight07.csv").decode()
    return audit.unique(csv.DictReader(StringIO(data)), ("task", "cell", "mode"))


def load_jobs(sight):
    by_key = {(c["task"], c["cell"]): c for c in sight.requests()}
    return {f"{task}/{cell}": (by_key[task, cell],) for task, cell in PANEL}


def adaptive(sight, case, method, prior=None):
    """Separate generation from the policy, then use the frozen planning boundary."""
    c = sight.inherited(case, "A")
    task = c["task"]
    world = sight.view.environment(c)
    record = dict(task=task, cell=case["cell"], seed=c["seed"], mode=method,
                  run=f"{BATCH}-{task}-{case['cell']}-{method}", room=study.digest(canonical(world).encode()),
                  passed=0, executed=0, screen_mm=None)
    observation = sight.observe(c, world)
    frame = optics.Frame(observation["camera"], observation["image"])
    record.update(image_sha256=frame.digest, initial_sha256=observation["initial_sha256"],
                  frame_assets_sha256=observation["assets_sha256"])
    start = time.perf_counter()
    try:
        estimator = policy.estimate if method == "R" else handle.estimate
        room, notes = estimator(task, (frame,))
    except depth_pose.Unseen as exc:
        return sight.stage(dict(record, events=["range_"+str(exc)], plan_s=0.,
                                estimation_s=round(time.perf_counter()-start, 5)))
    record.update(estimation_s=round(time.perf_counter()-start, 5), observation=notes, estimate=room)
    if (prior is not None and prior.get("estimate") is not None
            and study.compact(room) == study.compact(prior["estimate"])):
        # Exact matching of independent optical outputs only. A copied
        # outcome never selects a different optical decision or new plan.
        return dict(prior, run=record["run"], mode=method, estimation_s=record["estimation_s"],
                    reused_from=prior["run"])
    brief = sight.brief(c)
    if (set(brief) - {"task", "camera_mount", "design", "load_audit", "dt", "variant", "mode", "seed"}
            or brief["seed"] != 0 or brief["mode"] != "M"):
        raise ValueError("Expanded planning boundary")
    _, prog, info = sight.plan(brief, room, {})
    # Physical truth is used from here on for scoring and execution only.
    record.update(info)
    record.update(sight.score(world, room, sides=True))
    if prog is None:
        record.update(events=["refused"])
    else:
        record.update(true_room=sight.true_clearance(prog, world), effort_N=prog.effort)
        record.update(sight.execute_row(prog, "A", c["seed"], world=world))
    return sight.g7.plain(sight.stage(record))


def check(rows, old, ref):
    if tuple(r["mode"] for r in rows) != METHODS:
        raise ValueError("Unexpected methods or order")
    frame = rows[0]["frame_assets_sha256"]
    for row in rows:
        if "error" in row.get("events", []) or isinstance(row.get("error"), str):
            raise ValueError("Incomplete controller attempt")
        key = row["task"], row["cell"], ("A" if row["mode"] == "A" else "S")
        prior = ref[key]
        if (row["seed"] != prior["seed"] or row["room"] != prior["room"]
                or row["frame_assets_sha256"] != frame or row["initial_sha256"] != prior["state"]
                or row["image_sha256"] != prior["image"]):
            raise ValueError("Unmatched panel, asset, state or image")
        if row["executed"] and row["metrics"].get("initial_sha256") != prior["state"]:
            raise ValueError("Execution initial state differs")
        if audit.score(row) != row["credited"]:
            raise ValueError("Independent scorer discrepancy")
        if row["mode"] in ("A", "S"):
            row["archive_credited"] = audit.score(old[key])
        if row.get("reused_from"):
            a = rows[0] if row["mode"] == "S" else rows[2]
            if (row["mode"] not in ("S", "H") or row["reused_from"] != a["run"] or
                    any(row.get(k) != a.get(k) for k in ("estimate", "metrics", "events", "credited",
                                                          "path_sha256", "plan_s", "sim_s"))):
                raise ValueError("Invalid copied outcome")


def direction(row):
    """Post-choice provenance. An axial estimate alone cannot supply handle sign."""
    if row["task"] != "mug":
        return None
    if "estimate" not in row:
        return "unknown_refused"
    if row["mode"] in ("A", "S"):
        return "unknown_axis_prior" if row["estimate"]["yaw"] == 0. else "unknown_axis_only"
    note = row["observation"]
    if "handle_votes" in note:
        return "signed_votes"
    if "handle_exclusion" in note:
        return "inferred_sign_prior_axis"
    raise ValueError("Missing mug-handle provenance")


def pilot(case):
    from fable import execute, sight

    name = f"{case['task']}-{case['cell']}"
    with tape.record(execute, study.SCRATCH/BATCH/"tapes", name) as recordings:
        rows = sight.attempt((case, ["A", "S"], {}, BATCH))
        rows.append(adaptive(sight, case, "R"))
        rows.append(adaptive(sight, case, "H", prior=rows[2]))
    check(rows, archived(), audit.checkpoint())
    world = sight.view.environment(sight.inherited(case, "A"))
    captures = iter(recordings)
    summary = {}
    for r in rows:
        if r["executed"]:
            source = rows[0] if r["mode"] == "S" else rows[2]
            r["tape"] = source["tape"] if r.get("reused_from") else next(captures)
            if not r["tape"]:
                raise ValueError("Incomplete capture")
        r["direction"] = direction(r)
        if r["task"] == "mug" and "estimate" in r:
            r["handle_error_deg"] = study.quality(world, r["estimate"])["handle_deg"]
        summary[r["mode"]] = r
    if next(captures, None) is not None:
        raise ValueError("Unexpected extra capture")
    gc.collect()
    return dict(task=case["task"], cell=case["cell"], methods=summary)


def read():
    path = study.SCRATCH/BATCH
    manifest = json.loads((path/"manifest.json").read_text())
    data = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, data.splitlines()))
    if (manifest["identity"] != metadata(frozen.digest(frozen.sources()))
            or [(r["task"], r["cell"]) for r in rows] != list(PANEL)):
        raise ValueError("Incomplete or incompatible panel")
    old, ref = archived(), audit.checkpoint()
    for r in rows:
        values = [r["methods"][k] for k in METHODS]
        if any((v["task"], v["cell"]) != (r["task"], r["cell"]) for v in values):
            raise ValueError("Mismatched request")
        check(values, old, ref)
    return manifest, study.digest(data), rows


def report(manifest, log_hash, rows):
    summary = {k: v for k, v in manifest["identity"].items() if k != "files"}
    summary.update(start=manifest["start"], commit=manifest["commit"], rows_sha256=log_hash,
                   cpu_s=round(sum(r["cpu_s"] for r in rows), 2),
                   wall_s=round(sum(r["elapsed_s"] for r in rows), 2),
                   max_rss_kib=max(r["max_rss_kib"] for r in rows), outcomes={}, paired={})
    series = {}
    for method in METHODS:
        values = [r["methods"][method] for r in rows]
        series[method] = {(r["task"], r["cell"]): r["credited"] for r in values}
        out = dict(credits=sum(series[method].values()), raw=sum(r["passed"] for r in values),
                   refused=sum(1-r["executed"] for r in values), interventions=0,
                   collisions=sum("collision" in r["events"] for r in values),
                   support_excesses=sum((r.get("peak_N") or 0.) > 10. for r in values),
                   copied=sum(bool(r.get("reused_from")) for r in values),
                   plan_s=elapsed([r["plan_s"] for r in values]))
        for key in ("duration", "sim_s", "estimation_s"):
            samples = [r[key] for r in values if key in r]
            if samples:
                out[key] = elapsed(samples)
        out["handle_unknown_refused"] = sum(r.get("direction") == "unknown_refused" for r in values)
        out["handle_prior_or_axial"] = sum((r.get("direction") or "").startswith("unknown_axis") for r in values)
        out["handle_exclusion"] = sum(r.get("direction") == "inferred_sign_prior_axis" for r in values)
        if method in ("A", "S"):
            control = {(r["task"], r["cell"]): r["archive_credited"] for r in values}
            out["vs_archive"] = paired(series[method], control)
        summary["outcomes"][method] = out
    for old, new in (("A", "S"), ("A", "R"), ("S", "R"), ("S", "H"), ("R", "H")):
        summary["paired"][old+"->"+new] = paired(series[new], series[old])
    return summary


def export(rows, stream):
    fields = ("task", "cell", "mode", "seed", "credited", "archive_credited", "stage", "executed",
              "passed", "screen_mm", "peak_N", "estimation_s", "plan_s", "duration", "sim_s",
              "effort_N", "direction", "handle_error_deg", "reused_from", "room", "image_sha256", "initial_sha256", "path_sha256")
    metrics = ("initial_sha256", "final_sha256", "delay_ms", "frames_lost", "drift_mm", "duty_ratio",
               "tip_mm", "wrist_Nm", "wrist_N")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow((*fields, "events", *("execution_"+k for k in metrics), "frames", "tape_sha256"))
    for r in rows:
        for method in METHODS:
            row = r["methods"][method]
            writer.writerow((*(row.get(k) for k in fields), " ".join(row["events"]),
                             *(row.get("metrics", {}).get(k) for k in metrics),
                             row.get("tape", {}).get("frames"), row.get("tape", {}).get("sha256")))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    args = ap.parse_args()
    if args.command in ("run", "resume"):
        fingerprint = frozen.activate()
        from fable import sight
        study.checked_log(metadata(fingerprint), args.command == "resume", load_jobs(sight), pilot)
    else:
        manifest, fingerprint, rows = read()
        if args.command == "report":
            print(json.dumps(report(manifest, fingerprint, rows), indent=2, sort_keys=True, allow_nan=False))
        else:
            export(rows, sys.stdout)


if __name__ == "__main__":
    main()
