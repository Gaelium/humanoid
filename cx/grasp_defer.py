"""Keep plausible grips together, delaying work until the first grip fails."""
from contextlib import contextmanager, nullcontext
import json
import os
from pathlib import Path
import re
import sys
from unittest.mock import patch

from . import combine, forward, frozen, grasp_dispatch as dispatch, grasp_order as order, join
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxorder02"
FILES = ("GRASP_DEFER.md","grasp_defer.py","grasp_dispatch.py",*order.FILES)


def permutation(screen,n):
    """Keep the native order within both sequences and keep grip zero first."""
    tiers = screen["counts"]
    require(len(tiers) == 4 and all(type(v) is int and v >= 0 for v in tiers) and sum(tiers) == n
            and n > 0 and all(type(i) is int for i in screen["order"])
            and sorted(screen["order"]) == list(range(n)))
    split = sum(tiers[:3])
    earlier = set(screen["order"][:split])
    return [0]+[k for use in (True,False) for k in range(1,n) if (k in earlier) == use]


def choices(raw,skipped,item,screen,trace):
    """A return after the first grasp never needs a ranking or an input hash."""
    if trace or skipped:
        if not trace:
            trace.update(skipped=skipped,applied=False)
        yield from raw
        return
    require(len(raw) > 0)
    trace.update(skipped=0,applied=False)
    yield raw[0]
    indices = permutation(screen,len(raw))
    options = order.prioritize(raw,indices,item["labels"])
    trace.update(applied=True,leading=indices[1:5],deferred=screen["counts"][3] -
                 int(0 in screen["order"][sum(screen["counts"][:3]):]))
    yield from options[1:]


@contextmanager
def installed(item,screen):
    from fable import skills
    require(item["name"] == screen["name"] and item["labels"] == screen["labels"])
    original = skills.PickPlace.grasps
    trace = {}
    def deferred(skill,origin,goal,theta):
        raw = original(skill,origin,goal,theta)
        return choices(raw,int(skill.log["stop"]),item,screen,trace)
    with patch.object(skills.PickPlace,"grasps",deferred):
        yield trace


def plan(item,screen=None):
    from fable import sight
    param = item["parameters"]
    resolver = installed(item,screen) if screen is not None else nullcontext({})
    with forward.installed(), combine.plans(param["machine"],fast=True) as plans, resolver as trace:
        _,program,info = sight.plan(param["brief"],param["room"],{})
    require(len(plans) == 1 and plans[0]["calls"] == info["checks"])
    return dict(**plans[0],feasible=program is not None and bool(program.check["feasible"])),trace


def matches(ref,observed):
    return observed["feasible"] and all(k in ref and observed.get(k) == ref[k]
            for k in ("brief","machine","input_sha256",*dispatch.MATCH))


def sources():
    return dict(join.sources(join.FILES),subset=frozen.digest(frozen.sources()),
                trial={k:sha(read(ROOT/"cx"/k)) for k in FILES})


def permitted(rows):
    require([r["name"] for r in rows] == [f"join{i}i" for i in range(8)]+["novel"])
    bars = dispatch.costs(rows[6:8]) if all(r["same_pace"] for r in rows[6:8]) else None
    exact = all(r["exact"] for r in rows)
    eligible = bool(exact and bars and bars["improvement_warm"] >= .10 and rows[-1]["dispatch"]["applied"])
    return dict(bars=bars,all_exact=exact,eligible_for_review=eligible)


def compare(key):
    import mujoco as mj
    require(mj.__version__ == "3.3.7")
    frozen.activate()
    inputs,screen = order.gate(key)
    source = sources()
    OUT.mkdir(mode=0o700,exist_ok=False)
    rows = []
    for i,(item,row) in enumerate(zip(inputs,screen["rows"],strict=True)):
        name = item["name"]
        if name == "novel":
            ref,_ = plan(item)
            same = True
        else:
            ref,same = dispatch.verify_reference(item)
        result = dict(name=name,original=ref,same_pace=same)
        if i < 6:
            require(ref["candidates"] == 1 and all(k in ref for k in dispatch.MATCH)
                    and permutation(row,item["grasps"])[0] == 0)
            result.update(exact=True,proof="native prefix only",measured=False)
        else:
            observed,trace = plan(item,row)
            require(trace)
            warm = observed["wall_s"]
            if trace["applied"]:
                warm += item["preparation_s"] + row["selection_s"]
            result.update(exact=matches(ref,observed),plan=observed,dispatch=trace,measured=True,
                          warm_s=warm,cold_s=warm+(row["setup_s"] if trace["applied"] else 0.))
        save(OUT/f"checked-{name}.json",dict(result,device=key,source=source))
        rows.append(result)
        print(name,result["exact"],result.get("dispatch"),result.get("warm_s"),flush=True)
    review = permitted(rows)
    save(OUT/"comparison.json",dict(batch=OUT.name,device=key,source=source,rows=rows,**review))
    print(json.dumps(review))


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
            os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv"
            and re.fullmatch("warp-[0-9a-f]{32}",args[-1]))
    if len(args) == 1:
        cool.MODULES += ("cx.grasp_defer",)
        sys.argv[1:] = ["--light","cx.grasp_defer","compare",*args]
        cool.main()
    else:
        action,key = args
        require(action == "compare")
        compare(key)
