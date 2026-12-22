"""Apply a verified permutation only at its proposed base position."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import sys
from unittest.mock import patch

from . import combine, forward, frozen, grasp_order as order, join, join_read
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha


# The interrupted original comparison printed these four complete, warm elapsed
# totals. Its private records were never saved. Never infer path hashes from times.
PREFIX = (2.8737395720017958,68.88270504499815,3.2510298020060873,3.2506916070051375)
LOG = "cx.grasp_order-355f129ed60344fc85725dd2a851281c.csv"
DIGEST = "5207282b0871e92db026626e1152283f6c6323325aa71d21cb95af97efeb3c10"
MATCH = ("command","duration","force_N","gap_m","screen_mm")


def select(skill,options,item,screen,trace):
    """Leave every other stop and every subsequent search in its original order."""
    if trace:
        return options
    skipped = int(skill.log["stop"])
    require(skipped >= 0)
    trace.update(skipped=skipped,applied=skipped == 0)
    if skipped:
        return options
    return order.prioritize(options,screen["order"],item["labels"])


@contextmanager
def installed(item,screen):
    from fable import skills
    require(item["name"] == screen["name"] and item["labels"] == screen["labels"])
    original = skills.PickPlace.grasps
    trace = {}
    def ranked(skill,origin,goal,theta):
        return select(skill,list(original(skill,origin,goal,theta)),item,screen,trace)
    with patch.object(skills.PickPlace,"grasps",ranked):
        yield trace


def plan(item,screen):
    from fable import sight
    param = item["parameters"]
    with forward.installed(), combine.plans(param["machine"],fast=True) as plans, installed(item,screen) as trace:
        _,program,info = sight.plan(param["brief"],param["room"],{})
    require(trace and len(plans) == 1 and plans[0]["calls"] == info["checks"])
    return dict(**plans[0],feasible=program is not None and bool(program.check["feasible"])),trace


def verify_reference(item):
    from fable import g7
    from robot.ledger import canonical
    param = item["parameters"]
    end, = join.twin.BASE.glob(item["name"]+"-*/end.json")
    row = join_read.verified(end.parent)
    ref, = row["plans"]
    require(row["values"]["strict"] and param["machine"] == ref["machine"]
            and param["brief"] == ref["brief"] and row["values"]["image"] == param["image"]
            and ref["input_sha256"] == sha(canonical(g7.plain(param["room"])).encode()))
    return ref,row["guard"].get("schedule") == "isolated-1:7"


def costs(rows):
    used = [r for r in rows if r["same_pace"]]
    before = sum(r["original"]["wall_s"] for r in used)
    warm,cold = [sum(r[k] for r in used) for k in ("warm_s","cold_s")]
    require(0. < before and 0. < warm <= cold)
    return dict(matched=[r["name"] for r in used],original_s=before,warm_s=warm,cold_s=cold,
                improvement_warm=1.-warm/before,improvement_cold=1.-cold/before)


def compare(key):
    import mujoco as mj
    require(mj.__version__ == "3.3.7" and sha(read(JOBS/"thermals"/LOG)) == DIGEST)
    frozen.activate()
    inputs,screen = order.gate(key)
    observed = []
    code = sha(read(ROOT/"cx/grasp_dispatch.py"))
    for i,(item,row) in enumerate(zip(inputs,screen["rows"],strict=True)):
        name = item["name"]
        result = dict(name=name,preparation_s=item["preparation_s"],gpu_s=row["selection_s"],
                      setup_s=row["setup_s"])
        if name != "novel":
            ref,matched = verify_reference(item)
            result.update(original=ref,same_pace=matched)
        if i < len(PREFIX):
            # Only the first grasp, first arm and first branch were needed.
            # Reordering the unvisited suffix cannot affect this particular command.
            require(name == f"join{i}i" and ref["candidates"] == 1 and row["order"][0] == 0
                    and all(k in ref for k in MATCH))
            result.update(exact=True,proof="unchanged first candidate",warm_s=PREFIX[i],
                          timing="console",guard_sha256=DIGEST)
        else:
            record,trace = plan(item,row)
            result.update(plan=record,dispatch=trace,timing="record",
                          warm_s=item["preparation_s"]+row["selection_s"]+record["wall_s"])
            if name != "novel":
                require(ref["input_sha256"] == record["input_sha256"] and ref["machine"] == record["machine"])
                result.update(exact=record["feasible"] and all(record.get(k) == ref[k] for k in MATCH))
        result["cold_s"] = result["warm_s"]+row["setup_s"]
        save(order.OUT/f"checked-{name}.json",dict(result,device=key,source=code))
        observed.append(result)
        print(name,result.get("dispatch"),result.get("exact"),result["warm_s"],flush=True)
    bars = costs(observed[6:8])
    exact = all(r["exact"] for r in observed[:8])
    eligible = (exact and bars["matched"] == ["join6i","join7i"] and bars["improvement_warm"] >= .10
                and observed[-1]["plan"]["feasible"] and observed[-1]["dispatch"]["applied"])
    summary = dict(batch=order.OUT.name,device=key,source=code,rows=observed,bars=bars,easy=costs(observed[:6]),
                   all_exact=exact,eligible_for_review=eligible)
    save(order.OUT/"comparison.json",summary)
    print(json.dumps({k:v for k,v in summary.items() if k != "rows"}))


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
            os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv"
            and re.fullmatch("warp-[0-9a-f]{32}",args[-1]))
    if len(args) == 1:
        cool.MODULES += ("cx.grasp_dispatch",)
        sys.argv[1:] = ["--light","cx.grasp_dispatch","compare",*args]
        cool.main()
    else:
        action,key = args
        require(action == "compare")
        compare(key)
