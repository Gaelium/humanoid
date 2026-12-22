"""Reconcile original G8/G9 readbacks, exact execution evidence and pacing, separately."""
from collections import defaultdict
import json
from statistics import median
import sys

from . import frozen, interactions, join_read, join_recovery, join_watch_read, twin
from .co_report import read
from .co_run import require
from .reference import CHECKPOINT, FABLE, sha

PANEL = {"view": join_read, "watch": join_watch_read}
REPEATS = {"view": ("ui",), "watch": ("sv", "ri")}


def digest(obj):
    return sha(json.dumps(obj, sort_keys=True, allow_nan=False, separators=(",", ":")).encode())


def pacing(record):
    guard = record["guard"]
    if "schedule" in guard:
        require(guard["schedule"] == "isolated-1:7" and guard["native"] is None)
        return guard["schedule"]
    require(guard["native"] is not None)
    return "pre-reboot-overlap-1:7"


def physics(raw, panel):
    """G8 sim_s is elapsed execution time. G9 sim_s is simulated motion and is retained."""
    require(panel in PANEL)
    data = dict(raw)
    if panel == "view":
        data.pop("plan_s", None)
        data.pop("sim_s", None)
    else:
        data.pop("plan_s")
        data.pop("wall_s")
        data["log"] = [{k:v for k, v in r.items() if k not in ("estimate_s", "plan_s")}
                       for r in data["log"]]
    return data


def projection(r, raw, panel):
    """Discard profiling and cache accounting only. Keep the entire recorded contact history."""
    calls = []
    for plan in r["plans"]:
        cache = plan["cache"]
        reused = cache.get("point_hits", 0)+cache.get("checks_reused_in_lines", 0)
        require(plan["machine"] == r["binding"]["machine"] and
                0 <= plan["physical"] <= plan["calls"] == plan["physical"]+reused and
                all(isinstance(n, int) and n >= 0 for n in cache.values()),
                "Unreconciled planner checks")
        calls.append({k:v for k,v in plan.items() if k not in ("cache", "physical", "wall_s", "cpu_s")})
    return dict(inputs=[r["index"], r["case"], r["binding"]], plans=calls,
                values={k:v for k,v in r["values"].items() if k not in
                        ("plan_wall_s", "plan_cpu_s", "plan_overruns")},
                tape={k:v for k,v in r["tape"].items() if k != "file"} if r["tape"] else None,
                scoring=r.get("scoring"), pre_motion=r.get("pre_motion"), observation=physics(raw, panel))


def compare(a, b, panel, get_raw):
    pair = a["code"]+b["code"]
    require(pair in REPEATS[panel] and a["index"] == b["index"] in interactions.EXTRA[panel])
    conform = interactions.match(panel, a, b)
    require(conform["same_body"] and conform["same_image"])
    projected = [projection(r, get_raw(r), panel) for r in (a, b)]
    mismatch = [k for k in projected[0] if projected[0][k] != projected[1][k]]
    def counts(r):
        return dict(calls=sum(q["calls"] for q in r["plans"]), physical=sum(q["physical"] for q in r["plans"]),
                    plans=len(r["plans"]), candidates=sum(q["candidates"] for q in r["plans"]),
                    plan_cpu_s=r["values"]["plan_cpu_s"], plan_wall_s=r["values"]["plan_wall_s"])
    original, fast = counts(a), counts(b)
    require(original["physical"] == original["calls"] and all(not p["cache"] for p in a["plans"]))
    same_pace = pacing(a) == pacing(b)
    timing = {}
    if not mismatch and original["plans"] and fast["plan_cpu_s"] > 0:
        timing["process_ratio"] = original["plan_cpu_s"]/fast["plan_cpu_s"]
        if same_pace:
            timing["elapsed_ratio"] = original["plan_wall_s"]/fast["plan_wall_s"]
    return dict(pair=pair, index=a["index"], exact=not mismatch, mismatch=mismatch,
                digests=list(map(digest, projected)), tape_checked=bool(a["tape"] and b["tape"]),
                same_pace=same_pace, original=original, accelerated=fast, **timing)


def observation(row):
    raw = read(twin.BASE/row["guard"]["folder"]/"observation.json")
    require(sha(raw) == row["observation"])
    return json.loads(raw)["raw"]


def exact(rows, panel, get_raw=observation):
    groups = {}
    for pair in REPEATS[panel]:
        a, b = pair
        pairs = [compare(rows[i,a], rows[i,b], panel, get_raw) for i in interactions.EXTRA[panel]
                 if (i,a) in rows and (i,b) in rows]
        complete = len(pairs) == len(interactions.EXTRA[panel])
        verified = complete and all(r["exact"] for r in pairs)
        totals = {}
        if verified:
            planned = [r for r in pairs if "process_ratio" in r]
            matched = [r for r in planned if r["same_pace"]]
            for label, cases, measure in (("process", planned, "plan_cpu_s"),
                                          ("elapsed", matched, "plan_wall_s")):
                if cases:
                    a_s, b_s = (sum(r[k][measure] for r in cases) for k in ("original", "accelerated"))
                    totals[label] = dict(indices=[r["index"] for r in cases], seconds=[a_s, b_s], ratio=a_s/b_s)
        groups[pair] = dict(complete=complete, all_exact=verified, pairs=pairs, planning=totals)
    return groups


def cost(r):
    guard, v = r["guard"], r["values"]
    require(r["peak_kib"] > 0 and r["human_interventions"] == 0 and
            0 <= v["plan_cpu_s"] <= r["cpu_s"] and 0 <= v["plan_wall_s"] <= r["wall_s"])
    return dict(guard_s=guard["elapsed_s"], worker_wall_s=r["wall_s"], worker_cpu_s=r["cpu_s"],
                plan_cpu_s=v["plan_cpu_s"], plan_wall_s=v["plan_wall_s"],
                other_worker_cpu_s=r["cpu_s"]-v["plan_cpu_s"],
                other_worker_wall_s=r["wall_s"]-v["plan_wall_s"], peak_kib=r["peak_kib"],
                duty_pct=guard["unsuspended_pct"], package_C=guard["peak_package_C"],
                lane_C=guard["peak_worker_C"], gap_ms=guard["max_gap_ms"])


def action(r, panel):
    v = r["values"]
    outcome = {k:q for k,q in v.items() if k not in ("plan_cpu_s", "plan_wall_s", "metrics", "path",
                                                       "image", "final")}
    metrics = v.get("metrics", {})
    if panel == "view":
        outcome.update({k:metrics.get(k) for k in ("end_mm", "tilt_deg", "rise_mm", "drift_mm", "free",
                                                   "supported_s", "speed_m_s", "frames_lost")})
    else:
        outcome["pre_motion"] = r["pre_motion"]
        outcome["archive"] = r["archive"]
        outcome["process_overruns"] = sum(p["cpu_s"] > (2. if i else 3.5) for i,p in enumerate(r["plans"]))
    return dict(name=r["name"], index=r["index"], case=r["case"], code=r["code"], outcome=outcome,
                schedule=pacing(r), cost=cost(r), native=r["guard"]["native"],
                image_sha256=v["image"], machine_sha256=r["binding"]["machine"],
                result_sha256=r["guard"]["hashes"]["result.json"], observation_sha256=r["observation"],
                tape_sha256=r["tape"]["sha256"] if r["tape"] else None,
                frames=r["tape"]["frames"] if r["tape"] else 0)


def paired(rows, panel, indices, contrast):
    from .stats import paired as score
    a, b = contrast
    keys = [j for j in indices if (j,a) in rows and (j,b) in rows]
    result = dict(indices=keys, expected=len(indices), complete=len(keys) == len(indices))
    if not keys:
        return result
    warnings, matches = {}, {}
    for j in keys:
        first, second = rows[j,a], rows[j,b]
        matches[str(j)] = interactions.match(panel, first, second)
        labels = interactions.safety(first["values"], second["values"])
        if any(labels.values()):
            warnings[str(j)] = labels
    def field(c, name):
        return [rows[j,c]["values"][name] for j in keys]
    before, after = field(a,"strict"), field(b,"strict")
    result.update(gains=[j for i,j in enumerate(keys) if after[i] and not before[i]],
                  losses=[j for i,j in enumerate(keys) if before[i] and not after[i]],
                  warnings=warnings, matches=matches)
    if result["complete"]:
        result.update(strict=score(before, after), contact=score(field(a,"contact"), field(b,"contact")))
        if panel == "watch":
            moving = [j for j in keys if join_recovery.CASES[j][1] != "still"]
            if moving:
                medians = {c:median(rows[i,c]["values"]["sim_s"] for i in moving) for c in contrast}
                result.update(disturbed=moving, median_motion_s=medians,
                              reduction=1.-medians[b]/medians[a] if medians[a] else None)
        if len(keys) == 4:
            result["linked"] = interactions.linked([int(v)-int(u) for u,v in zip(before, after, strict=True)])
    return result


def review(data, panel):
    """Apply the preregistered direction of each contrast. Never combine the task scores."""
    items = data["rows"]
    subset = frozen.digest(frozen.sources())
    require(all(r["source"]["subset"] == subset and r["source"]["fable"] == FABLE and
                r["source"]["checkpoint"] == CHECKPOINT for r in items))
    lookup = {(r["index"], r["code"]):r for r in items}
    require(len(lookup) == data["n"] == len(items))
    actions = [action(r, panel) for r in items]
    checks = exact(lookup, panel)
    main = {"layouts":range(8)} if panel == "view" else {"nominal":range(9), "side":range(9,13)}
    components = ("su", "ui", "im", "mf") if panel == "view" else ("sv", "ri", "sr", "vi", "im", "mf")
    contrasts = {k:{pair:paired(lookup, panel, ids, pair) for pair in ("ks","ki","si")}
                 for k,ids in main.items()}
    contrasts["components"] = {pair:paired(lookup, panel, interactions.EXTRA[panel], pair)
                               for pair in components}
    if panel == "view":
        for group in contrasts.values():
            for pair, rec in group.items():
                base = data["effects"][pair]
                if rec["complete"]:
                    require(base["strict"] == rec["strict"])
                    rec["layout95"] = base["layout95"]
    schedules = defaultdict(list)
    for r in actions:
        condition = "layouts" if panel == "view" else "nominal" if r["index"] < 9 else "side"
        schedules["/".join((condition, r["schedule"], r["code"]))].append(r)
    timing = {}
    for label, group in schedules.items():
        timing[label] = dict(names=[r["name"] for r in group],
                             **{k:sum(r["cost"][k] for r in group)
                                for k in ("guard_s", "worker_wall_s", "worker_cpu_s", "plan_cpu_s", "plan_wall_s")})
    return dict(batch=data["batch"], completed=data["n"], expected=data["expected"], complete=data["complete"],
                checkpoint=CHECKPOINT, fable=FABLE, subset=subset, exact=checks, contrasts=contrasts,
                rows=actions, timing=timing, human_interventions=0, physical_qualification=False)


if __name__ == "__main__":
    choice, = sys.argv[1:]
    require(choice in PANEL)
    print(json.dumps(review(PANEL[choice].read_all(), choice), sort_keys=True, indent=2, allow_nan=False))
