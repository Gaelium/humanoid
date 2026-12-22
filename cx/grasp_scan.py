"""Prune a static box list one axis at a time and retain the frozen native narrow phase."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

from . import combine, forward, frozen, grasp_clearance as prior, grasp_defer as defer
from . import grasp_dispatch as dispatch, grasp_order as order
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxorder04"
FILES = ("GRASP_SCAN.md","grasp_scan.py",*prior.FILES)
PREVIOUS = "76437c91c7af9ffa26022d951927ba8ec84e2f6533357ba4e5fcee371ac79a09"


def near(pos,half,i,j,margin,verify=False):
    """The maximum is below a threshold exactly when all three components are."""
    require(np.isfinite(pos).all() and np.isfinite(half).all())
    keep = np.flatnonzero(np.abs(pos[i,2]-pos[j,2])-half[i,2]-half[j,2] < margin)
    for axis in (0,1):
        a,b = i[keep],j[keep]
        keep = keep[np.abs(pos[a,axis]-pos[b,axis])-half[a,axis]-half[b,axis] < margin]
    if verify:
        full = np.flatnonzero((np.abs(pos[i]-pos[j])-half[i]-half[j]).max(axis=1) < margin)
        require(np.array_equal(keep,full),"Different ordered broad-phase pairs")
    return keep


def contacts(native,w,measure):
    """Dispatch only on the original clearance wrapper's reduced list."""
    require(w is measure.w and w.margin == order.BAND and
            all(a is b for a,b in zip((w.box_a,w.box_b,w.box_i,w.box_j),measure.selected,strict=True)))
    pos = w.v.geom_xpos[w.boxes]
    rot = w.v.geom_xmat[w.boxes].reshape(-1,3,3)
    half = (np.abs(rot) @ w.box_size[:,:,None])[:,:,0]
    keep = near(pos,half,w.box_i,w.box_j,w.margin,measure.compare)
    measure.scans = getattr(measure,"scans",0)+1
    measure.admitted = getattr(measure,"admitted",0)+len(keep)
    w.box_a,w.box_b,w.box_i,w.box_j = (v[keep] for v in measure.selected)
    try:
        return native(w)
    finally:
        w.box_a,w.box_b,w.box_i,w.box_j = measure.selected


@contextmanager
def installed(item,screen,compare=False):
    from fable import world
    native = world.World.contacts
    with prior.installed(item,screen,compare) as (trace,cache):
        def scoped(w):
            if not cache or w is not cache[0].w or w.box_i is not cache[0].selected[2]:
                return native(w)
            return contacts(native,w,cache[0])
        with patch.object(world.World,"contacts",scoped):
            yield trace,cache


def counts(m):
    factor = 2 if m.compare else 1
    require(m.scans == factor*m.calls and m.admitted % factor == 0)
    return dict(pairs=m.calls*len(m.selected[0]),near=m.admitted//factor)


def plan(item,row,ref,compare):
    from fable import sight
    param = item["parameters"]
    with forward.installed(), combine.plans(param["machine"],fast=True) as plans, \
            installed(item,row,compare) as (trace,cache):
        _,program,info = sight.plan(param["brief"],param["room"],{})
    record, = plans
    measure, = cache
    require(trace == ref["dispatch"] and info["checks"] == record["calls"])
    record = dict(**record,feasible=program is not None and bool(program.check["feasible"]))
    require(defer.matches(ref["original"],record) and
            all(record[k] == v for k,v in ref["plan"].items() if k not in ("cpu_s","wall_s")))
    require(measure.record() == ref["clearance"] and
            (not compare or measure.triples == ref["verified_triples"] > 0))
    return record,counts(measure)


def sources():
    return dict(prior=prior.sources(),extra={k:sha(read(ROOT/"cx"/k)) for k in FILES[:2]},previous=PREVIOUS)


def previous():
    raw = read(prior.OUT/"comparison.json")
    require(sha(raw) == PREVIOUS and raw == read(ROOT/"cx/results/cxorder03_comparison.json"))
    old = json.loads(raw)
    require(old["source"] == prior.sources() and old["all_exact"] and not old["eligible_for_review"]
            and all(old[k] == v for k,v in defer.permitted(old["rows"]).items()))
    return old


def compare():
    import mujoco as mj
    require(mj.__version__ == "3.3.7")
    frozen.activate()
    old = previous()
    inputs,screen = order.gate(old["device"])
    source = sources()
    OUT.mkdir(mode=0o700,exist_ok=False)
    results = []
    for i,(item,row,ref) in enumerate(zip(inputs,screen["rows"],old["rows"],strict=True)):
        name = item["name"]
        require(name == row["name"] == ref["name"])
        if name != "novel":
            original,pace = dispatch.verify_reference(item)
            require(ref["original"] == original and ref["same_pace"] == pace)
        if i < 6:
            require(ref["original"]["candidates"] == 1 and ref["proof"] == "native prefix only")
            results.append(ref)
            continue
        check,selected = plan(item,row,ref,True)
        observed,repeated = plan(item,row,ref,False)
        require(selected == repeated)
        warm = item["preparation_s"]+row["selection_s"]+observed["wall_s"]
        result = dict(ref,plan=observed,warm_s=warm,cold_s=warm+row["setup_s"],scan=selected,
                      verification_s=check["wall_s"])
        save(OUT/f"checked-{name}.json",dict(result,device=old["device"],source=source))
        results.append(result)
        print(name,selected,warm,flush=True)
    review = defer.permitted(results)
    save(OUT/"comparison.json",dict(batch=OUT.name,device=old["device"],source=source,rows=results,**review))
    print(json.dumps(review))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
            os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    if sys.argv[1:] == ["compare"]:
        cool.MODULES += ("cx.grasp_scan",)
        sys.argv[1:] = ["--light","cx.grasp_scan","compare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["compare","checked"])
        compare()
