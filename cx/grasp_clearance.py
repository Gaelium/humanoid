"""Move two unconditional World.clearance exclusions to the beginning of that call."""
from contextlib import contextmanager
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

from . import combine, forward, frozen, grasp_defer as defer, grasp_dispatch as dispatch
from . import grasp_order as order
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxorder03"
FILES = ("GRASP_CLEARANCE.md","grasp_clearance.py",*defer.FILES)
PREVIOUS = "f8b3bc97462ee32599a88bf5a5361be05ddc3aa2917084ac3f1132fdc7ba17ed"


def ignored(w,a,b):
    """Same robot-only exclusions as World.clearance in the pinned Fable subset."""
    if not (w.robot[a] and w.robot[b]):
        return False
    x,y = w.names[a],w.names[b]
    opposed = x[:1] == y[:1] and x[1:2] in "lr" and y[1:2] in "lr" and x[1:2] != y[1:2]
    return opposed or (a,b) in w.builtin or (b,a) in w.builtin


class Clearance:
    """Restrict only the exact box list. Leave all other native contacts and checks in place."""
    def __init__(self,w,compare):
        require(not w.tied and w.margin == order.BAND)
        self.w,self.compare = w,compare
        self.original = w.box_a,w.box_b,w.box_i,w.box_j
        require(all(q.shape == w.box_a.shape and q.ndim == 1 for q in self.original) and
                np.all(w.box_a < w.box_b) and np.array_equal(w.boxes[w.box_i],w.box_a)
                and np.array_equal(w.boxes[w.box_j],w.box_b))
        keep = np.array([not ignored(w,a,b) for a,b in zip(w.box_a,w.box_b,strict=True)])
        self.excluded = set(zip(w.box_a[~keep].tolist(),w.box_b[~keep].tolist(),strict=True))
        self.selected = tuple(q[keep] for q in self.original)
        require(0 < len(self.excluded) == int((~keep).sum()) < len(keep))
        self.calls = self.comparisons = self.triples = 0
        self.digest = sha256()

    def call(self,original,w,args,kwargs):
        require(w is self.w and w.box_a is self.original[0] and w.box_b is self.original[1])
        self.calls += 1
        self.digest.update(w.v.qpos.tobytes())
        self.digest.update(repr((args,kwargs)).encode())
        if self.compare:
            retained = [c for c in w.contacts() if c[:2] not in self.excluded]
        w.box_a,w.box_b,w.box_i,w.box_j = self.selected
        try:
            if self.compare:
                reduced = w.contacts()
                require(reduced == retained and not w.v.warning.number.any(),"Changed native contact sequence")
                self.comparisons += 1
                self.triples += len(reduced)
            result = original(w,*args,**kwargs)
            self.digest.update(repr((result,w.grasp_pair,w.own_pair)).encode())
            return result
        finally:
            w.box_a,w.box_b,w.box_i,w.box_j = self.original

    def record(self):
        require(self.calls > 0 and self.comparisons == (self.calls if self.compare else 0)
                and not self.w.v.warning.number.any())
        return dict(calls=self.calls,full_pairs=len(self.original[0]),excluded=len(self.excluded),
                    sequence=self.digest.hexdigest())


@contextmanager
def installed(item,screen,compare=False):
    from fable import world
    native = world.World.clearance
    cache = []
    with defer.installed(item,screen) as trace:
        def scoped(w,*args,**kwargs):
            if not trace.get("applied"):
                return native(w,*args,**kwargs)
            if not cache:
                cache.append(Clearance(w,compare))
            return cache[0].call(native,w,args,kwargs)
        with patch.object(world.World,"clearance",scoped):
            yield trace,cache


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
    return record,measure.record(),measure.triples


def sources():
    return dict(defer.sources(),extra={k:sha(read(ROOT/"cx"/k)) for k in FILES[:2]},previous=PREVIOUS)


def previous():
    raw = read(defer.OUT/"comparison.json")
    require(sha(raw) == PREVIOUS and raw == read(ROOT/"cx/results/cxorder02_comparison.json"))
    old = json.loads(raw)
    require(old["source"] == defer.sources() and old["all_exact"] and not old["eligible_for_review"]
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
        check,visits,triples = plan(item,row,ref,True)
        observed,repeated,_ = plan(item,row,ref,False)
        require(visits == repeated and triples > 0)
        warm = item["preparation_s"]+row["selection_s"]+observed["wall_s"]
        result = dict(ref,plan=observed,warm_s=warm,cold_s=warm+row["setup_s"],clearance=visits,
                      verified_triples=triples,verification_s=check["wall_s"])
        save(OUT/f"checked-{name}.json",dict(result,device=old["device"],source=source))
        results.append(result)
        print(name,visits,triples,warm,flush=True)
    review = defer.permitted(results)
    save(OUT/"comparison.json",dict(batch=OUT.name,device=old["device"],source=source,rows=results,**review))
    print(json.dumps(review))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    if sys.argv[1:] == ["compare"]:
        cool.MODULES += ("cx.grasp_clearance",)
        sys.argv[1:] = ["--light","cx.grasp_clearance","compare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["compare","checked"])
        compare()
