"""Verify native plans against paired historical requests and summarize CPU and CUDA screens."""
import json
from math import isfinite
from statistics import median

from . import frozen, plan_bench, panel, reach_bench as study
from .reference import ROOT, sha

PANEL = ROOT/".local/cxjobs/cxplan01/completed"


def read(path):
    return json.loads(path.read_bytes())


def changed(a, b, strict=True):
    fields = (*plan_bench.SAME, "source", "seed", "task", "block", "index", "cell", "mode")
    if strict:
        fields += ("checks", "cache")
    return [key for key in fields if a[key] != b[key]]


def row_check(row, key, seed):
    if (row["configuration"] != key or row["seed"] != seed or
            any(not (isfinite(row[t]) and row[t] > 0) for t in ["wall", "cpu"])):
        raise ValueError("Invalid timing or source")
    if key == "V":
        return True
    audit, stats = row["audit"], row["screening"]
    if (stats.get("requested", 0) != row["search"]["tried"] or
            stats.get("skipped", 0) > row["search"]["stages"].get("reach", 0) or
            stats.get("screened", 0) > stats.get("predictions", 0) or
            stats.get("screened", 0) != max(row["search"]["tried"]-4, 0) or
            audit["packets"] != (stats.get("batches", 0) if key == "G" else 0)):
        raise ValueError("Invalid selection counts")
    return not (audit["skip_changed"] or audit["unsafe_skip"] or audit["changed"]
                or not 0. <= audit["max_error"] <= 1.e-9)


def compare(rows, a, b):
    pairs = [dict(task=row["task"], B=row[a], V=row[b]) for row in rows]
    return dict(wall=plan_bench.ratio(pairs, "wall"), cpu=plan_bench.ratio(pairs, "combined_cpu"),
                median_complete_delta_s=median(r[b]["wall"]-r[a]["wall"] for r in rows[:7]),
                faster=sum(r[b]["wall"] < r[a]["wall"] for r in rows),
                slower=[r["seed"] for r in rows if r[b]["wall"] > r[a]["wall"]])


def summarize():
    manifest = read(study.OUT/"manifest.json")
    digest = frozen.activate()
    jobs, first = panel.jobs("cxplan01")
    cases = {j.case["seed"]:j for j in jobs[:first] if j.variant == "V"}
    import os
    # Native results can be read on the original CPU lane with no device bound.
    if os.environ.get("CUDA_VISIBLE_DEVICES") != "":
        raise RuntimeError("Use native guard")
    if manifest != json.loads(json.dumps(study.identity(digest, cases, report=True))):
        raise ValueError("Changed panel or software")
    complete = study.OUT/"completed"
    if {f.stem for f in complete.glob("*.json")} != {f"{m}-{s}" for s,m in study.order()}:
        raise ValueError("Expected full diagnostic")
    timeline = []
    audit_hashes = {}
    launches = {}
    for path in sorted(study.OUT.glob("run-*.json")):
        record = read(path)
        if (sum(r["lines"] for r in record["smoke"]) != 604 or
                any(r["changed"] or r["skip_changed"] or r["max_error"] > 1.e-9 for r in record["smoke"])):
            raise ValueError("Invalid smoke")
        launches[path.stem[4:]] = record["revision"]
    rows = []
    for seed in study.SEEDS:
        b, v = [read(PANEL/f"{m}-{seed}.json")["rows"][0] for m in ("B","V")]
        result = dict(seed=seed, task=b["task"], planned=b["planned"], calls=b["calls"],
                      tried=b["search"]["tried"], program=b["program"], changes=changed(b, v, False),
                      numeric=True)
        for m in study.METHODS:
            path = complete/f"{m}-{seed}.json"
            rec = read(path)
            key = rec["attempt"]
            marker = read(study.OUT/"starts"/f"{m}-{seed}-{key}.json")
            if (key not in launches or not all(marker[k] == rec[k] for k in marker) or
                    rec["finished"] <= rec["started"] or rec["method"] != m or rec["seed"] != seed):
                raise ValueError("Inconsistent run identity")
            timeline.append((rec["started"],rec["finished"],seed,m))
            audit_hashes[path.stem] = sha(path.read_bytes())
            row = rec["result"]
            good = row_check(row, m, seed)
            result["numeric"] &= good
            result["changes"].extend(f"{m}/{k}" for k in changed(v,row))
            result[m] = {k:row[k] for k in ("cpu","wall","screening","audit","checks")}
            result[m].update(combined_cpu=row["cpu"]+row["screening"].get("service_cpu_s", 0.),
                             peak_kib=rec["peak_kib"])
        if result["N"]["screening"].get("skipped",0) != result["G"]["screening"].get("skipped",0):
            result["changes"].append("skipped")
        rows.append(result)
    timeline.sort()
    if ([(s,m) for _,_,s,m in timeline] != study.order()
            or any(q[0]<p[1] for p,q in zip(timeline, timeline[1:]))):
        raise ValueError("Reordered or overlapping tasks")
    metrics = {a+b:compare(rows,a,b) for a,b in ("VN", "VG", "NG")}
    valid = all(r["numeric"] and not r["changes"] for r in rows)
    advance = {m:valid and metrics["V"+m]["wall"]["speedup"] >= 1./.90 and
               metrics["V"+m]["median_complete_delta_s"] <= .05 for m in "NG"}
    return dict(batch=study.BATCH, fable=manifest["fable"], revisions=sorted(set(launches.values())),
                attempts=len(launches), starts=len(list((study.OUT/"starts").glob("*.json"))),
                results=audit_hashes, comparison=metrics, valid=valid, advance=advance,
                prefer_gpu=advance["G"] and metrics["NG"]["wall"]["speedup"] >= 1./.95, rows=rows)


if __name__ == "__main__":
    print(json.dumps(summarize(), sort_keys=True, indent=2, allow_nan=False))
