"""cxangle02. Controlled mug-axis comparison on the unchanged cxangle01 images."""
import argparse
from collections import Counter
import csv
import json
from math import degrees, pi
import sys
import time

from robot import depth_pose, home, home_view
from robot.ledger import canonical

from . import angles, optics, rim, study
from .stats import elapsed, paired, wilson

BATCH = "cxangle02"
OUT = study.SCRATCH/BATCH
CONTROLS = ("S", "B", "BT", "BV")
EXTRA = {"UT": "R2", "UV": "L"}
METHODS = ("S", "U0", "B", "U", "BT", "UT", "BV", "UV")
CONTRASTS = (("B", "U"), ("S", "U0"), ("U0", "U"), ("BT", "UT"), ("BV", "UV"),
             ("U", "UT"), ("UT", "UV"))
FILES = ("axis.py", "rim.py", "axis_protocol.md", "angles.py", "mug.py", "handle.py", "mug_protocol.md",
         "cxangle01.csv", "cxangle01.json")


def metadata():
    old = json.loads((study.ROOT/"cxsense/cxangle01.json").read_text())
    if old["batch"] != angles.BATCH or old["spec"] != angles.metadata()["spec"]:
        raise ValueError("The 48 requests differ from cxangle01")
    spec = dict(prior=old["spec"], controls=list(CONTROLS), methods=list(METHODS), yaw_limit=rim.AXIS_LIMIT)
    extra = [study.ROOT/"cxsense"/p for p in FILES]
    result = study.identity(BATCH, spec, extra)
    result["cases_sha256"] = old["cases_sha256"]
    return result


def archived():
    result = {}
    with (study.ROOT/"cxsense/cxangle01.csv").open() as f:
        for rec in csv.DictReader(f):
            key = rec["layout"], float(rec["offset_deg"]), rec["method"]
            if key in result:
                raise ValueError("Duplicate prior decision")
            result[key] = rec
    expected = {(layout, offset, method) for layout, offset in angles.jobs().values() for method in angles.METHODS}
    if set(result) != expected:
        raise ValueError("Incomplete reference")
    return result


def control_check(old, row):
    """Link each decision and image to the public register. Times are measured anew."""
    for method in CONTROLS:
        ref = old[row["layout"], row["offset"], method]
        r = row["methods"][method]
        frames = row["frames"]
        if (int(ref["seed"]) != row["seed"] or ref["R_sha256"] != frames["R"]
                or ref["R2_digest16"] != frames["R2"][:16] or ref["L_digest16"] != frames["L"][:16]):
            raise ValueError("Optical frame or noise draw changed")
        for k in ("refusal", "second", "direction"):
            if (ref[k] or None) != r.get(k):
                raise ValueError("Control decision changed")
        for k in ("accepted", "correct", "target", "pose", "error_deg", "estimate_deg"):
            expected = None if not ref[k] else float(ref[k])
            if expected != r.get(k):
                raise ValueError("Control score changed")


def treatment(frames, method):
    """One first frame. Access a second image only through an explicit request."""
    if method not in ("shadow", "U0", "U", *EXTRA):
        raise ValueError("Unknown comparison")
    calls = []

    def acquire():
        if calls:
            raise ValueError("Second exposure bound exceeded")
        calls.append(EXTRA[method])
        return frames[calls[0]]

    info = {}
    start, cpu = time.perf_counter(), time.process_time()
    try:
        first = frames["R"]
        room = rim.body(first, info, gated=method == "shadow")
        if method in ("shadow", "U0"):
            info["direction"] = "axis_only" if room["yaw"] != 0. else "axis_prior"
        else:
            room = rim.direct(first, room, info, acquire if method in EXTRA else None)
    except depth_pose.Unseen as exc:
        room = None
        info["refusal"] = str(exc)
    result = dict(accepted=room is not None, correct=False, target=False, second=calls[0] if calls else None,
                  wall_s=round(time.perf_counter()-start, 6), cpu_s=round(time.process_time()-cpu, 6),
                  extra_s=round(info.get("extra_s", 0.), 6), extra_cpu_s=round(info.get("extra_cpu_s", 0.), 6),
                  direction=info.get("direction"), refusal=info.get("refusal"), votes=info.get("votes"))
    return (room, result), info


def describe(native, unrestricted, first, other):
    """Distinguish an isolated heading rejection from every earlier or later rejection."""
    if first.get("candidates") != other.get("candidates"):
        raise ValueError("Candidate fits differed")
    old, new = first.get("selected"), other.get("selected")
    candidates = first.get("candidates", [])
    if native["refusal"] == "no_object":
        if new is None:
            cause = "no_eligible_geometry"
        elif unrestricted["accepted"]:
            cause = "angle_only"
        else:
            cause = "angle_then_layout"
    elif not native["accepted"]:
        cause = "layout_or_plane"
    else:
        cause = "winner_changed" if old != new else "winner_retained"
    if cause.startswith("angle") and candidates[new]["gate"] != "axis":
        raise ValueError("Changed body without a yaw rejection")
    return dict(cause=cause, old=old, new=new, candidates=candidates)


def choose(frames):
    """Every optical choice is fixed before the scorer sees the simulated room."""
    choices, notes = {}, {}
    for method in METHODS:
        if method in CONTROLS:
            choices[method] = angles.choose(frames, method)
        else:
            choices[method], notes[method] = treatment(frames, method)
    (room, rec), first = treatment(frames, "shadow")
    control, old = choices["S"]
    if study.compact(room) != study.compact(control) or rec["refusal"] != old["refusal"]:
        raise ValueError("The reconstructed gated mug fit differs from S")
    diagnosis = describe(old, choices["U0"][1], first, notes["U0"])
    for method in ("U", "UT", "UV"):
        if notes[method].get("selected") != diagnosis["new"]:
            raise ValueError("The handle rule changed the body fit")
    if diagnosis["cause"] == "winner_retained":
        for a, b in zip(CONTROLS, ("U0", "U", "UT", "UV"), strict=True):
            if (study.compact(choices[a][0]) != study.compact(choices[b][0]) or
                    any(choices[a][1][k] != choices[b][1][k] for k in ("refusal", "second", "direction"))):
                raise ValueError("Decision changed on an unchanged winner")
    return choices, diagnosis


def score(world, choices):
    truth = world["yaw"] + (pi if world["shape"] == "variant" else 0.)
    results = {}
    for method, (room, stats) in choices.items():
        rec = dict(stats)
        if room is not None:
            report = study.quality(world, room)
            error = abs(degrees(angles.wrap(room["yaw"]-truth)))
            rec.update(correct=error <= 15., target=report["target"], pose=report["pose"],
                       error_deg=round(error, 4), estimate_deg=round(degrees(room["yaw"]), 5),
                       estimate_sha256=study.digest(study.compact(room).encode()))
        results[method] = rec
    return results


def screen(layout, offset):
    case, world = angles.scene(layout, offset)
    with optics.rig("pair"):
        _, model, data, xml = home_view.initial(case, world)
    state = home.state_hash(data)
    frames = {slot: optics.observe(model, data, case["seed"], slot, "nominal") for slot in optics.SLOTS}
    choices, diagnosis = choose(frames)
    if home.state_hash(data) != state:
        raise ValueError("Exposure changed the initial state")
    row = dict(layout=layout, offset=offset, seed=case["seed"], state=state,
               room_sha256=study.digest(canonical(world).encode()), model_sha256=study.digest(xml.encode()),
               frames={k: v.digest for k, v in frames.items()}, methods=score(world, choices), **diagnosis)
    control_check(archived(), row)
    return row


def read():
    manifest = json.loads((OUT/"manifest.json").read_text())
    data = (OUT/"rows.jsonl").read_bytes()
    rows = list(map(json.loads, data.splitlines()))
    if manifest["identity"] != metadata() or [r["id"] for r in rows] != list(angles.jobs()):
        raise ValueError("Missing cases or incompatible source")
    controls = archived()
    for r, key in zip(rows, angles.jobs().values(), strict=True):
        case, world = angles.scene(*key)
        if (key != (r["layout"], r["offset"]) or case["seed"] != r["seed"] or
                set(r["methods"]) != set(METHODS) or r["room_sha256"] != study.digest(canonical(world).encode())):
            raise ValueError("Unmatched case")
        control_check(controls, r)
    return manifest, study.digest(data), rows


def contrasts(rows):
    values = {m: {(r["layout"], r["offset"]): int(r["methods"][m]["target"]) for r in rows} for m in METHODS}
    changes = {}
    for a, b in CONTRASTS:
        pair = paired(values[b], values[a])
        pair["layout_mix95_pp"] = pair.pop("task_mix95_pp")
        changes[a+"->"+b] = pair
    return changes


def summary(samples):
    n = len(samples)
    accepted = sum(r["accepted"] for r in samples)
    target = sum(r["target"] for r in samples)
    second = [r for r in samples if r["second"]]
    return dict(n=n, accepted=accepted, targets=target, refusals=n-accepted, second=len(second),
                wrong_heading=accepted-sum(r["correct"] for r in samples), wrong_target=accepted-target,
                bad_body=sum(r["accepted"] and not r["pose"] for r in samples),
                wilson95=wilson(target, n), cpu_s=elapsed([r["cpu_s"] for r in samples]),
                wall_s=elapsed([r["wall_s"] for r in samples]),
                extra_cpu_s=elapsed([r["extra_cpu_s"] for r in second]) if second else None,
                extra_s=elapsed([r["extra_s"] for r in second]) if second else None)


def gates(scores, pairs):
    u, uv, ut = scores["U"], scores["UV"], scores["UT"]
    primary = pairs["B->U"]
    second = pairs["UT->UV"]
    return dict(single_candidate=primary["gains"] >= 5 and not primary["losses"]
                and not u["wrong_target"] and u["cpu_s"]["p95"] <= .050,
                dual_followup=second["gains"]-second["losses"] >= 5
                and uv["wrong_target"] <= ut["wrong_target"]
                and bool(uv["second"]) and uv["extra_s"]["p95"]+.0333 <= .1)


def report(manifest, fingerprint, rows):
    by_method = {m: summary([r["methods"][m] for r in rows]) for m in METHODS}
    pairs = contrasts(rows)
    layout = {}
    for name in angles.LAYOUTS:
        group = [r for r in rows if r["layout"] == name]
        layout[name] = dict(causes=dict(Counter(r["cause"] for r in group)),
                            targets={m: sum(r["methods"][m]["target"] for r in group) for m in METHODS})
    meta = {k: v for k, v in manifest["identity"].items() if k != "files"}
    meta.update(commit=manifest["commit"], start=manifest["start"], rows_sha256=fingerprint,
                cpu_s=round(sum(r["cpu_s"] for r in rows), 3), wall_s=round(sum(r["elapsed_s"] for r in rows), 3),
                max_rss_kib=max(r["max_rss_kib"] for r in rows), outcomes=by_method, layout=layout,
                contrasts=pairs, gates=gates(by_method, pairs), causes=dict(Counter(r["cause"] for r in rows)),
                candidate_gates=dict(Counter(c["gate"] for r in rows for c in r["candidates"])))
    return meta


def export(rows, stream, candidates):
    writer = csv.writer(stream, lineterminator="\n")
    header = ("layout", "offset_deg", "seed", "cause", "old", "new")
    if candidates:
        fields = ("pixels", "gate", "axis_deg", "diameter_mm", "height_mm", "rank")
        writer.writerow((*header, "component", *fields))
    else:
        fields = ("accepted", "refusal", "direction", "second", "correct", "target", "error_deg",
                  "estimate_deg", "pose", "votes", "cpu_s", "wall_s", "extra_cpu_s", "extra_s")
        writer.writerow((*header, "R_sha256", "method", *fields))
    for r in rows:
        prefix = (r["layout"], r["offset"], r["seed"], r["cause"], r["old"], r["new"])
        if candidates:
            for i, trial in enumerate(r["candidates"]):
                writer.writerow((*prefix, i, *(trial.get(k) for k in fields)))
        else:
            for method in METHODS:
                sample = r["methods"][method]
                vals = [sample.get(k) for k in fields]
                writer.writerow((*prefix, r["frames"]["R"], method,
                                 *(int(v) if isinstance(v, bool) else v for v in vals)))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=("run", "resume", "report", "csv", "candidates"))
    command = ap.parse_args().command
    if command in ("run", "resume"):
        study.checked_log(metadata(), command == "resume", angles.jobs(), screen)
        return
    manifest, digest, rows = read()
    if command == "report":
        print(json.dumps(report(manifest, digest, rows), sort_keys=True, indent=2, allow_nan=False))
    else:
        export(rows, sys.stdout, command == "candidates")


if __name__ == "__main__":
    main()
