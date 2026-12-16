"""Independently compare completed CPU trials with the registered development evidence.

No policy or simulator call occurs during analysis. The only Fable operation
is to enumerate the previously reviewed development comparison requests.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import asdict
import json
from math import isfinite
from pathlib import Path

from .archive import (KINDS, baseline, bit, classify, comparison, historical, key, match,
                      recovery_key, recovery_score, recovery_table, require, timing, unique)
from .frozen import activate
from .launch import export
from .studies import STUDIES, jobs
from .reference import (CHECKPOINT, FABLE, G7, HARDWARE, RECOVERY, ROOT, committed, saved, sha)
from .stats import paired
from .worker import compact


def audit_job(job, record, batch, subset):
    require(record.get("job") == job.key and "error" not in record and
            compact(asdict(job)) == compact(record["request"]), f"Blocked or mismatched {job.key}")
    require(record["human_interventions"] == 0 and record["peak_kib"] > 0 and
            all(isfinite(record[m]) and record[m] >= 0 for m in ("cpu_s", "wall_s")), "Missing costs")
    rows = record["rows"]
    require(tuple(r["mode"] for r in rows) == job.modes, "Incomplete or reordered modes")
    for r in rows:
        require(all(r[k] == job.case[k] for k in ("seed", "cell", "task", "index"))
                and "error" not in r, "Trial identity changed")
        if batch == "cxplan01":
            from .plan_bench import audit_plan
            audit_plan(job, r, subset)
            continue
        if job.disturbance:
            require(r["batch"] == batch and r["kind"] == job.disturbance and
                    r["code"] == subset[:12] and r["policy"] == job.variant and
                    r["source"] == "stale" and r["decisions"] == recovery_score(r),
                    "Recovery policy or decisions changed")
            continue
        hardware = {"C":"flatmixed", "D":"flatmixed", "J":"cxforward"}.get(job.variant)
        source = "codex-checkpoint-01" if job.variant in ("A", "C", "J") else subset[:12]
        require(r["configuration"] == job.variant and r["batch"] == batch+"-"+job.variant
                and r["source"] == source and r["variant"] == hardware and
                r["block"] == job.case["block"], "Controller or hardware mismatch")
        classify(r, preflight=True)
        if r["executed"]:
            obs = r["metrics"]
            require((not r["events"]) == bool(r["passed"]) and
                    r["reset_sha256"] == obs["initial_sha256"] and
                    all(len(x) == 64 for x in (r["room"], r["path_sha256"], r["assets_sha256"],
                                               obs["initial_sha256"], obs["final_sha256"])),
                    "Mismatch in events or measured execution")
            require("interference" in obs, "Missing first-contact field")
        for k in ("plan_s", "room", "reset_sha256", "preflight_assets", "executed", "screen_mm"):
            require(r[k] == rows[0][k], f"Changed shared plan or preflight {k}")
    return rows


def read_panel(folder, batch, full, subset):
    """Read exactly the scheduled subset, including failures. Require matching attempt records."""
    plan, first = jobs(batch)
    root = folder/batch
    info = json.loads((root/"manifest.json").read_text())
    src = json.loads((root/"source.json").read_text())
    require(info["batch"] == batch and info["fable"] == FABLE and info["fable_subset"] == subset and
            info["jobs_sha256"] == sha(compact([asdict(j) for j in plan]).encode()) and
            info["diagnostic"] == first and info["n"] == len(plan) and
            info["gpu"] is False and info["split"] == "development" and
            all(info[k] == v for k, v in src.items()), "Source or request manifest mismatch")
    require((root/"source").is_dir() and export(info["revision"], root/"source") == info["source_sha256"],
            "Invalid source snapshot")
    chosen = plan if full else plan[:first]
    files = {p.stem for p in (root/"completed").glob("*.json")}
    require(files <= {j.key for j in plan} and files >= {j.key for j in chosen},
            f"Unexpected extra or incomplete panel in {batch}")
    launches = {}
    groups = defaultdict(list)
    digests = {}
    for job in chosen:
        data = (root/"completed"/(job.key+".json")).read_bytes()
        record = json.loads(data)
        audit_job(job, record, batch, subset)
        tag = record["execution"]
        if tag not in launches:
            launch = json.loads((root/"launches"/(tag+".json")).read_text())
            launches[tag] = launch
        start = json.loads((root/"starts"/(job.key+"-"+tag+".json")).read_text())
        require(job.key in launches[tag]["jobs"] and start["request"] == record["request"],
                "Mismatched launch or start")
        digests[job.key] = sha(data)
        groups[job.variant].append(record)
    summary = dict(manifest=info, panel="full" if full or first == len(plan) else "diagnostic",
                   completed=len(chosen), completed_sha256=sha(compact(digests).encode()),
                   workers=sorted({v["workers"] for v in launches.values()}),
                   starts=sum(p.stem.rsplit("-", 1)[0] in digests for p in (root/"starts").glob("*.json")),
                   human_interventions=0, costs={})
    for name, records in groups.items():
        summary["costs"][name] = dict(cpu=timing(records, "cpu_s"), worker_wall=timing(records, "wall_s"),
                                      peak_process_kib=max(r["peak_kib"] for r in records))
    return {name:[row for r in group for row in r["rows"]] for name,group in groups.items()}, summary


def g7_measurements(r):
    """Comparable observables. Report missing evidence explicitly."""
    old = r.get("program") is not None
    if old:
        return dict(stage=r["stage"], credit=bit(r["credited"]), ran=bit(r["executed"]),
                    passed=bit(r["passed"]), start=r["initial_state"] or None,
                    end=r["final_state"] or None, path=r["trajectory"] or None)
    m = r.get("metrics", {})
    score = classify(r, preflight="valid" in r)
    return dict(stage=score["stage"], credit=bool(score["credited"]), ran=bit(r["executed"]),
                passed=bit(r["passed"]), start=m.get("initial_sha256"), end=m.get("final_sha256"),
                assets=r.get("assets_sha256"), path=r.get("path_sha256"),
                events=r["events"], event_s=r.get("event_s"), screen=r.get("screen_mm"),
                peak_N=r.get("peak_N"), duration=r.get("duration"), first_pair=m.get("interference"))


def agreement(left, right, measure):
    """Count exactly matched fields on pairs with comparable evidence."""
    counts = defaultdict(Counter)
    changes = {}
    for k, r in sorted(right.items()):
        ref = left[k]
        require(r["room"] == ref["room"], "Scene hash mismatch")
        a, b = measure(ref), measure(r)
        for field, value in a.items():
            if field not in b:
                continue
            if field in ("start", "end", "path", "assets", "duration", "screen", "peak_N") and value is None:
                continue
            if field == "first_pair" and "interference" not in ref.get("metrics", {}):
                continue
            count = counts[field]
            count["compared"] += 1
            count["matched"] += int(value == b[field])
            if value != b[field]:
                changes.setdefault(r["run"], []).append(field)
    return dict(n=len(right), counts=dict(counts), changed=changes)


def sensitivity(rows):
    """Independently apply a zero unauthorized touch screen without changing original credit."""
    ran = [r for r in rows if r["executed"]]
    touched = [r for r in ran if r["metrics"]["interference"]]
    credited = [r for r in rows if r["credited"]]
    extras = [r for r in touched if r["credited"]]
    return dict(n=len(rows), stages=dict(Counter(r["stage"] for r in rows)),
                credit=len(credited), executed=len(ran), touches=len(touched),
                collision_events=sum("collision" in r["events"] for r in rows),
                credited_touches=len(extras), no_touch_credit=len(credited)-len(extras),
                credited_contact_pairs=dict(Counter("/".join(r["metrics"]["interference"]) for r in extras)),
                path_below_four=sum(r["screen_mm"] < 4. for r in credited),
                over_ten=sum((r.get("peak_N") or 0.) > 10. for r in ran),
                plan=timing(rows, "plan_s"),
                planned_motion=timing(ran, "duration") if ran else None,
                simulation=timing(ran, "sim_s") if ran and "sim_s" in ran[0] else None)


def g7(groups, local, hashes, diagnostic):
    old = baseline(hashes)
    mixed, _ = historical(old, hashes)
    reference = {"A": old}
    if local:
        reference["C"] = match(old, saved(local, HARDWARE, hashes), preflight=True)
        reference["B"] = match(old, [r for batch in G7 for r in saved(local, batch, hashes)])
    results = {}
    sets = {}
    for name, rows in groups.items():
        ids = set(key(r) for r in rows)
        sets[name] = match({k:old[k] for k in ids}, rows, preflight=True)
    for name, data in sets.items():
        modes = {k[2] for k in data}
        result = {m:sensitivity([r for k,r in sorted(data.items()) if k[2] == m]) for m in modes}
        if name in reference:
            result["exact"] = agreement(reference[name], data, g7_measurements)
        if diagnostic:
            result["observations"] = [
                dict(seed=k[3], task=k[0], mode=k[2], stage=r["stage"], arm=r.get("arm"),
                     screen_mm=r["screen_mm"], screen_pair=r.get("screen_pair"),
                     contact=r.get("metrics", {}).get("interference"),
                     events=r["events"], peak_N=r.get("peak_N"), plan_s=r["plan_s"],
                     duration=r.get("duration")) for k,r in sorted(data.items())]
        results[name] = result
    a, b = ("A","C") if "A" in groups else ("B","D")
    require(sets[a].keys() == sets[b].keys(), "Crossed requests unmatched")
    for k, r in sets[a].items():
        other = sets[b][k]
        require(r["room"] == other["room"] and r["reset_sha256"] == other["reset_sha256"],
                f"Different room or starting state {k}")
    contrasts = {a+"->"+b:comparison(sets[a], sets[b])}
    if a == "B":
        keys = sets["B"].keys()
        for label, original, target in (("A", old, "B"), ("historical", mixed, "B"),
                                        ("C", reference.get("C"), "D"), ("A", old, "D")):
            if original is not None:
                contrasts[label+"->"+target] = comparison({k: original[k] for k in keys}, sets[target])
        for name in "BD":
            for k, r in sets[name].items():
                if r["executed"] and old[k]["initial_state"]:
                    require(r["metrics"]["initial_sha256"] == old[k]["initial_state"],
                            f"Reset differs from checkpoint {k}")
    return dict(methods=results, matched=len(sets[a]), contrasts=contrasts)


def recovery_measurements(r):
    d = recovery_score(r)
    return dict(**d, condition=r["condition"], assets=r["assets_sha256"],
                start=r["physical"]["initial_sha256"], end=r["final_sha256"],
                images=[e["image_sha256"] for e in r["log"] if e["what"]=="look"],
                plans=[e.get("path_sha256") for e in r["log"] if e["what"]=="plan"],
                strict_events=r["strict_events"], attempts=r["attempts"], sim_s=r["sim_s"])


def clocks(row):
    """Keep the original score. Account for plans omitted from the simulation clock.

    For the stale camera the initial two seconds can at best overlap a plan.
    Watch explicitly holds after a new observation. Retry starts planning
    immediately after observing, with no corresponding hold. The original
    check of all replans against two seconds is retained for comparison.
    """
    plans = row["plan_s"]
    require(all(x >= 0 and isfinite(x) for x in plans), "Invalid plan times")
    delay = 2. if row["policy"] == "watch" else 0.
    excess = sum(max(0., t-delay) for t in plans[1:])
    first = max(0., plans[0]-2.) if plans else 0.
    return dict(initial_over=first > 0., replans=len(plans[1:]),
                over_two=sum(t > 2. for t in plans[1:]),
                over_hold=sum(t > delay for t in plans[1:]), extra_s=first+excess,
                optimistic_s=row["sim_s"]+first+excess, strict_with_replan_time=bool(
                    row["strict"] and not excess), right_with_replan_time=bool(
                    row["decisions"]["right"] and not excess))


def recovery(groups, local, hashes, diagnostic):
    joined = unique([r for rows in groups.values() for r in rows], recovery_key)
    ref = committed("fxrecover07", "csv", hashes)
    published = unique(ref, recovery_key)
    roots = sorted({k[0] for k in joined})
    kinds = ("none", *KINDS)
    expected = {(i,kind,p) for i in roots for kind in kinds for p in ("watch","retry")}
    require(len(roots) == (4 if diagnostic else 28) and joined.keys() == expected,
            "Missing paired recovery outcomes")
    out = {}
    for i in roots:
        for kind in kinds:
            x, y = (recovery_measurements(joined[i,kind,p]) for p in ("watch","retry"))
            require(joined[i,kind,"watch"]["room"] == joined[i,kind,"retry"]["room"] and all(
                    x[k] == y[k] for k in ("condition", "start", "assets")) and
                    x["images"][0] == y["images"][0], "Mismatched disturbances or initial frames")
    out["matched"] = len(roots)*len(kinds)
    out["vs_published_watch"] = [r["run"] for k,r in joined.items() if k[-1]=="watch"
                                 and recovery_score(published[k]) != r["decisions"]]
    if local:
        raw = unique([r for name in RECOVERY for r in saved(local, name, hashes)], recovery_key)
        out["exact"] = {p:agreement(raw, {k:r for k,r in joined.items() if k[-1]==p}, recovery_measurements)
                        for p in groups}
    out["contrasts"] = {}
    for group, scene_list in (("disturbed", KINDS), ("kept", tuple(k for k in KINDS if k!="removed")),
                              ("removed", ("removed",)), ("undisturbed", ("none",))):
        cases = [(i, k) for i in roots for k in scene_list]
        for p in ("watch","retry"):
            actual = [joined[i,k,p] for i,k in cases]
            elapsed = [clocks(r) for r in actual]
            plans = [dict(t=t) for r in actual for t in r["plan_s"]]
            out[group+"/"+p] = dict(n=len(actual), sim=timing(actual,"sim_s"),
                                    plan=timing(plans,"t") if plans else None,
                                    over_budget=sum(e["optimistic_s"]>140. for e in elapsed),
                                    replan_time_failures=sum(e["over_hold"]>0 for e in elapsed),
                                    **{m:sum(e[m] for e in elapsed) for m in elapsed[0]},
                                    **{m:sum(r["decisions"][m] for r in actual) for m in actual[0]["decisions"]})
        for metric in ("right","completed","placed","delivered","strict","silent"):
            a,b = ([joined[i,k,p]["decisions"][metric] for i,k in cases] for p in ("retry","watch"))
            out["contrasts"][group+"/"+metric] = paired(a,b)
    if not diagnostic:
        out["clustered"] = recovery_table(list(joined.values()), ("retry","watch"))
    return out


def analyze(batch, folder, local=None, full=False):
    subset = activate()
    groups, result = read_panel(folder, batch, full, subset)
    hashes = {}
    if batch == "cxplan01":
        from .plan_bench import compare as runner
    elif batch == "cxcase02":
        from .forward import compare as runner
    elif batch == "cxrooms02":
        from .rooms import compare as runner
    else:
        runner = recovery if batch == "cxrecover01" else g7
    data = runner(groups, local, hashes, result["panel"]=="diagnostic" or batch=="cxcontrol01")
    return dict(**result, checkpoint=CHECKPOINT, observations_sha256=hashes, **data)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch", choices=STUDIES)
    p.add_argument("--full", action="store_true")
    p.add_argument("--jobs", type=Path, default=ROOT/".local/cxjobs")
    p.add_argument("--observations", type=Path, help="Optional read-only development records")
    args = p.parse_args()
    print(json.dumps(analyze(args.batch,args.jobs,args.observations,args.full),
                     allow_nan=False, sort_keys=True, indent=2))
