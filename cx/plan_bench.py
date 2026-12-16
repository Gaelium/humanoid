"""Paired, planning-only CPU trial on a frozen development panel.

Variant B uses the reviewed Fable module unchanged. V keeps all logical
charges, detection thresholds and candidate ordering. Pair identity is
tested after recording, so a changed answer is retained as a failure.
"""
import gc
from math import isfinite
import os
from statistics import median
from time import perf_counter, process_time

import numpy as np

from .archive import require
from .panel import PLAN
from .reference import G7, committed, sha

# Compare every observable planning decision, tag, counter and array.
SAME = ("room", "assets", "search", "witnesses", "calls", "planned", "program",
        "duration", "effort", "gap", "screen", "notes", "rng")
FAMILIES = ("cup", "mug", "shelf", "sink", "rack", "block", "spoon")


def plan_trial(job):
    from cxsense.loads import command, encode
    from fable import g7, skills
    from robot import home_domain
    from robot.ledger import canonical
    from .motion import accelerate

    case = dict(job.case, mode="M")
    room = home_domain.conditions(case)
    info = {k: case[k] for k in ("seed", "task", "cell", "index", "block")}
    info.update(mode="plan", configuration=job.variant, source=os.environ["FABLE_SOURCE"],
                room=sha(canonical(room).encode()))
    gc.collect()
    t, cpu = perf_counter(), process_time()
    skill = g7.skill_for(case, room, {})
    if type(skill) is not skills.PickPlace or skill.w.tied:
        raise ValueError("Single arm free placement only")
    if job.variant == "V":
        accelerate(skill)
    elif job.variant != "B":
        raise ValueError("Unregistered planner")
    program = skill.plan()
    info.update(cpu=process_time()-cpu, wall=perf_counter()-t)
    assets = sha(skill.w.xml.encode())
    binding = dict(case=case, room=info["room"], assets=assets)
    info.update(search=skill.summary(), witnesses=sha(encode(skill.witness)),
                rng=sha(encode(skill.p.rng.bit_generator.state)), calls=skill.p.calls,
                checks=skill.w.checks, assets=assets, planned=program is not None,
                program=None if program is None else command(program, binding),
                cache={} if job.variant == "B" else dict(skill.static_checks.stats))
    for key in ("duration", "effort", "gap", "screen", "notes"):
        info[key] = getattr(program, key, None)
    return [g7.plain(info)]


def audit_plan(job, row, subset):
    require(row["mode"] == "plan" and row["configuration"] == job.variant and
            row["source"] == subset and row["block"] == job.case["block"] and
            row["seed"] in PLAN and row["task"] in FAMILIES, "Unexpected plan or controller")
    require(all(isfinite(row[k]) and row[k] > 0 for k in ("wall", "cpu")) and
            all(type(row[k]) is int and row[k] >= 0 for k in ("calls", "checks")),
            "Invalid plan accounting")
    require(all(isinstance(row[k], str) and len(row[k]) == 64
                for k in ("room", "assets", "rng", "witnesses")), "Missing planning identity")
    require(type(row["planned"]) is bool and
            all((row[k] is not None) == row["planned"]
                for k in ("duration", "gap", "screen", "notes", "effort", "program")),
            "Incomplete outcome")
    if row["planned"]:
        require(len(row["program"]) == 64 and all(isfinite(row[k]) for k in
                                                 ("duration", "effort", "gap", "screen")),
                "Invalid program")
    cache = row["cache"]
    if job.variant == "B":
        require(cache == {} and row["checks"] == row["calls"], "Caching in baseline")
    else:
        require(job.variant == "V" and all(type(v) is int and v >= 0 for v in cache.values()),
                "Invalid cache count")
        # Fable's grasp_fits visits w.clearance directly. These checks are
        # uncached and count once in both checks and calls.
        require(row["checks"] >= cache.get("point_misses", 0) and
                row["calls"] == row["checks"] + cache.get("point_hits", 0)
                + cache.get("checks_reused_in_lines", 0),
                "Logical check count changed")


def panel(hashes):
    """Cross-check against the original evidence independently of the selection order."""
    rows = [r for r in committed(G7[0], "csv", hashes) if r["mode"] == "E"]
    selected = {}
    for task in FAMILIES:
        for stage in ("complete", "path"):
            row = min((r for r in rows if r["task"] == task and r["stage"] == stage),
                      key=lambda r: int(r["seed"]))
            selected[int(row["seed"])] = row
    require(set(selected) == set(PLAN), "Registered plan sample changed")
    return selected


def ratio(pairs, measure, draws=20000):
    """Resample families together. One descriptive sensitivity interval per clock."""
    clusters = {}
    for p in pairs:
        key = p["task"]
        if key not in clusters:
            clusters[key] = np.zeros(2)
        clusters[key] += (p["B"][measure], p["V"][measure])
    sums = np.asarray(list(clusters.values()))
    rng = np.random.default_rng(16122026)
    indices = rng.integers(0, len(sums), size=(draws, len(sums)))
    a, b = sums[indices].sum(axis=1).T
    base, variant = map(float, sums.sum(axis=0))
    return dict(base=base, variant=variant, speedup=base/variant,
                family_mix95=np.quantile(a/b, (.025, .975)).tolist())


def assess(pairs, diagnostic):
    short = [p["V"]["cpu"]-p["B"]["cpu"] for p in pairs if p["historical"] == "complete"]
    require(short and len(pairs) == (9 if diagnostic else 14), "Missing planning pairs")
    delta = median(short)
    cpu = ratio(pairs, "cpu")
    changed = sum(bool(p["changed"]) for p in pairs)
    eligible = (not diagnostic and not changed and cpu["speedup"] >= 1.5 and delta <= .1)
    return dict(cpu=cpu, wall=ratio(pairs, "wall"), median_complete_cpu_delta_s=delta,
                faster=sum(p["V"]["cpu"] < p["B"]["cpu"] for p in pairs),
                changed=changed, eligible=eligible, n=len(pairs), pairs=pairs)


def compare(groups, local, hashes, diagnostic):
    selected = panel(hashes)
    seeds = PLAN[:9] if diagnostic else PLAN
    require(set(groups) == {"B", "V"} and
            all([r["seed"] for r in rows] == list(seeds) for rows in groups.values()),
            "Incomplete or reordered planning comparison")
    pairs = []
    for b, v in zip(groups["B"], groups["V"], strict=True):
        row = selected[b["seed"]]
        require(b["room"] == v["room"] == row["room"] and b["task"] == v["task"] == row["task"]
                and b["cell"] == v["cell"] == row["cell"], "Different development conditions")
        p = dict(seed=b["seed"], task=b["task"], historical=row["stage"],
                 changed=[k for k in SAME if b[k] != v[k]], room=b["room"], cache=v["cache"])
        for key, rec in (("B", b), ("V", v)):
            p[key] = {k: rec[k] for k in ("cpu", "wall", "checks", "calls", "program", "planned",
                                          "duration", "screen", "effort")}
        pairs.append(p)
    return assess(pairs, diagnostic)
