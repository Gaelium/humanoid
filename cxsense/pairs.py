"""Second optical development screen, including motion reversals and selective fusion."""
import argparse
import csv
import gc
import json
import os
import sys
import time

from robot import depth_pose, home, home_view
from robot.ledger import canonical

from . import fusion, optics, policy, reverse, study
from .stats import elapsed, paired, wilson

BATCH = "cxview03"
VARIANTS = (*optics.PROFILES, *reverse.VARIANTS)
HISTORY = study.ROOT/"cxsense"/"cxview01.csv"
SOURCES = ("fusion.py", "reverse.py", "pairs.py", "pairs_protocol.md", "handle.py")
PAIRS = (("S", "H"), ("R", "H"), ("R0", "R"), ("H", "T"), ("H", "V"),
         ("T", "TV"), ("T", "V"), ("V", "TV"), ("RR", "T"), ("RL", "V"))
CONDITIONS = ("S", "R0", "R")


def methods(profile):
    return (*fusion.METHODS, *CONDITIONS) if profile in reverse.VARIANTS else tuple(fusion.METHODS)


def metadata():
    spec = dict(package="pair", profiles=list(VARIANTS),
                motion={k: list(v) for k, v in reverse.VARIANTS.items()},
                methods={k: list(v) for k, v in fusion.METHODS.items()})
    extra = [study.ROOT/"cxsense"/p for p in SOURCES]
    return study.identity(BATCH, spec, [HISTORY, *extra])


def jobs():
    inventory = {f"{c['task']}/{c['cell']}/{p}": (c, p) for c in study.requests()
                 for p in (*study.profiles(c), *reverse.VARIANTS)}
    if len(inventory)!=710 or sum(len(methods(p)) for _,p in inventory.values())!=3740:
        raise ValueError("Changed development inventory")
    return inventory


def select(task, frames, method):
    if method not in fusion.METHODS:
        return study.choose(task, frames, method)
    views = tuple(frames[k] for k in fusion.METHODS[method])
    start = time.perf_counter()
    try:
        room, note = fusion.estimate(task, views)
    except depth_pose.Unseen as exc:
        room, note = None, dict(refusal=str(exc))
    return room, note, round(time.perf_counter()-start, 6)


def screen(case, profile):
    task = case["task"]
    world = home_view.environment(case)
    with optics.rig("pair"):
        _, model, data, xml = home_view.initial(case, world)
    state = home.state_hash(data)
    frames = {s: reverse.capture(model, data, case["seed"], s, profile) for s in optics.SLOTS}
    if home.state_hash(data) != state:
        raise RuntimeError("Acquisition changed the state")
    reports = score(world, task, frames, methods(profile))
    gc.collect()
    return dict(task=task, cell=case["cell"], seed=case["seed"], profile=profile,
                initial_sha256=state, room_sha256=study.digest(canonical(world).encode()),
                xml_sha256=study.digest(xml.encode()), frames={k: f.digest for k, f in frames.items()},
                reports=reports)


def score(world, task, frames, labels):
    """Commit proposals using camera data before reading any physical scoring fields."""
    outputs = {m: select(task, frames, m) for m in labels}
    reports = {}
    for method, (room, info, seconds) in outputs.items():
        out = dict(seconds=seconds, refusal=info.get("refusal"), accepted=room is not None,
                   pose=False, target=False, scene=False, source=info.get("target_source"),
                   observed=info.get("observed"), shifts=info.get("shift_m"),
                   sign_by_exclusion=bool(info.get("handle_exclusion")))
        if room is not None:
            out.update(study.quality(world, room))
            out["estimate_sha256"] = study.digest(study.compact(room).encode())
        reports[method] = out
    return reports


def image_key(row, slots):
    hashes = [row["frames"][k] for k in slots]
    return study.digest(study.compact(hashes).encode())[:16]


def history(rows):
    """Join cxview01 only if all per-method input digests still match."""
    table = {(r["task"], r["cell"], r["profile"]): r for r in rows if r["profile"] in optics.PROFILES}
    with HISTORY.open() as f:
        for item in csv.DictReader(f):
            row = table[item["task"], item["cell"], item["profile"]]
            m = item["method"]
            if m in row["reports"] or image_key(row, policy.METHODS[m]) != item["frame_digest16"]:
                raise ValueError("Changed frame or duplicate historical record")
            if any(item[k] not in ("0", "1") for k in ("target", "scene", "accepted")):
                raise ValueError("Invalid archived endpoint")
            rec = {k: bool(int(item[k])) for k in ("target", "scene", "accepted")}
            row["reports"][m] = dict(rec, refusal=item["refusal"], seconds=float(item["seconds"]))
    expected = set(policy.METHODS) | set(fusion.METHODS)
    if any(set(r["reports"]) != expected for r in table.values()):
        raise ValueError("Missing historical controls")


def read():
    path = study.SCRATCH/BATCH
    manifest = json.loads((path/"manifest.json").read_text())
    data = (path/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, data.splitlines()))
    inventory = jobs()
    if manifest["identity"] != metadata() or [r["id"] for r in rows] != list(inventory):
        raise ValueError("Incomplete or incompatible batch")
    old = study.checkpoint()
    for r, (case, profile) in zip(rows, inventory.values()):
        ref = old[case["task"], case["cell"], "A"]
        if ((r["task"], r["cell"], r["profile"], r["seed"]) !=
                (case["task"], case["cell"], profile, case["seed"])
                or r["initial_sha256"] != ref["state"] or r["room_sha256"] != ref["room"]
                or set(r["reports"]) != set(methods(profile)) or set(r["frames"]) != set(optics.SLOTS)):
            raise ValueError("Incompatible case or incomplete report")
    history(rows)
    return manifest, study.digest(data), rows


def summarize(rows):
    n = len(rows)
    result = dict(n=n, methods={}, paired={})
    by_method = {m: {(r["task"], r["cell"]): r["reports"][m] for r in rows} for m in rows[0]["reports"]}
    for method, table in by_method.items():
        records = list(table.values())
        if len(table)!=n or any(not (0<=s["scene"]<=s["target"]<=s["accepted"]<=1) or
                                bool(s["refusal"])==bool(s["accepted"]) for s in records):
            raise ValueError("Duplicate observation or incompatible acceptance and scores")
        k = sum(s["target"] for s in records)
        j = sum(s["scene"] for s in records)
        accepted = sum(s["accepted"] for s in records)
        pause = sum(s["refusal"] == "background_motion" for s in records)
        no_ref = sum(s["refusal"] == "no_static_reference" for s in records)
        result["methods"][method] = dict(target=k, scene=j, wrong_target=accepted-k,
                                          wrong_scene=accepted-j, refusals=n-accepted,
                                          motion_pause=pause, reference_missing=no_ref,
                                          target_wilson95=wilson(k, n), scene_wilson95=wilson(j, n),
                                          seconds=elapsed([s["seconds"] for s in records]))
    for a, b in PAIRS:
        if a not in by_method or b not in by_method:
            continue
        out = {}
        for metric in ("target", "scene"):
            after = {key: r[metric] for key, r in by_method[b].items()}
            before = {key: r[metric] for key, r in by_method[a].items()}
            delta = paired(after, before)
            out[metric] = {k: delta[k] for k in ("gains", "losses", "delta_pp", "task_mix95_pp")}
        result["paired"][a+"->"+b] = out
    return result


def decisions(results):
    """A positive optical decision permits further simulation only."""
    def cells(profile):
        return results[profile]["methods"]
    travel = ("moving","reverse","right_turn","back_left")
    if any(results[k]["n"]!=(35 if k=="glass" else 75) for k in VARIANTS):
        raise ValueError("Unmatched profile size")
    motion = {m:dict(travel={k:cells(k)[m]["motion_pause"] for k in travel},
                     nominal=cells("nominal")[m]["motion_pause"],
                     vibration=cells("vibration")[m]["motion_pause"])
              for m in ("T","TV")}
    fail = {m:[k for k,n in counts["travel"].items() if n<72]+
              (["nominal"] if counts["nominal"]>2 else []) for m,counts in motion.items()}
    changes = {}
    for k in ("dusk","nominal"):
        current = cells(k)
        changes[k] = {key:current["TV"][key]-current["T"][key] for key in ("scene","wrong_target")}
    # Wrong glass acceptance includes a plausible target with unsafe surroundings.
    wrong_glass = cells("glass")["TV"]["wrong_scene"]
    return dict(motion=motion,failed_profiles=fail,stationarity=not any(fail.values()),
                second_camera_delta=changes,wrong_glass=wrong_glass,
                consider_static_action=(changes["dusk"]["scene"]>=5 and changes["nominal"]["scene"]>=0
                    and all(v["wrong_target"]<=0 for v in changes.values()) and wrong_glass==0))


def report(manifest, fingerprint, rows):
    out = {k: v for k, v in manifest["identity"].items() if k != "files"}
    out.update(start=manifest["start"], commit=manifest["commit"], rows_sha256=fingerprint,
               history_sha256=study.digest(HISTORY.read_bytes()), cpu_s=round(sum(r["cpu_s"] for r in rows), 3),
               wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
               max_rss_kib=max(r["max_rss_kib"] for r in rows),
               results={p: summarize([r for r in rows if r["profile"] == p]) for p in VARIANTS})
    out["gates"] = decisions(out["results"])
    return out


def export(rows, stream):
    fields = ("accepted", "refusal", "pose", "target", "scene", "xy_mm", "dz_mm", "width_mm", "height_mm",
              "handle_deg", "neighbors", "sides", "missed", "extra", "uncovered_mm", "source", "observed",
              "sign_by_exclusion", "seconds")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(("task", "cell", "profile", "method", "frame_digest16", "estimate_digest16", *fields))
    slots = {**policy.METHODS, **fusion.METHODS}
    for row in rows:
        for m in methods(row["profile"]):
            rec = row["reports"][m]
            values = [rec.get(k) for k in fields]
            writer.writerow((row["task"], row["cell"], row["profile"], m, image_key(row, slots[m]),
                             rec.get("estimate_sha256", "")[:16],
                             *(int(x) if isinstance(x, bool) else x for x in values)))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv"))
    args = ap.parse_args()
    if (os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1
            or study.mujoco.__version__!="3.3.7"):
        ap.error("Use the guarded 3.3.7 native optical reference")
    if args.command in ("run", "resume"):
        study.checked_log(metadata(), args.command == "resume", jobs(), screen)
    else:
        manifest, fingerprint, rows = read()
        if args.command == "report":
            print(json.dumps(report(manifest, fingerprint, rows), sort_keys=True, indent=2, allow_nan=False))
        else:
            export(rows, sys.stdout)


if __name__ == "__main__":
    main()
