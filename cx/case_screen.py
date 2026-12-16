"""cxcase01. Measure the housing envelope on every original selected route."""
import argparse
from collections import Counter
import json
import os
from statistics import median
from time import perf_counter, process_time

import numpy as np

from . import case_panel as panel
from .reference import git, sha, ROOT
from .worker import store, now

POSITIONS = {"C":(-57.,84.), "forward":(110.,84.), "minus":(100.,84.), "plus":(120.,84.), "high":(110.,119.)}
DELTA = np.array(list(POSITIONS.values()))*.001-panel.REF[[0,2]]
TOL = 1.e-9
LIMIT = .004
REPS = 8


def cpu(data, delta=DELTA, half=panel.SIZE):
    """Signed maximum projection separation. Positive is a lower bound on distance."""
    x0,y0,z0,c,s,dx,dy,dz = np.ascontiguousarray(data.T)
    a,b,h = half
    u,v = np.abs(c),np.abs(s)
    result = np.empty((len(delta),len(data)))
    for out,(shift,lift) in zip(result,delta):
        x,y = x0+c*shift, y0+s*shift
        out[:] = np.abs(z0+lift)-h-dz
        np.maximum(out, np.abs(x)-dx-(a*u+b*v), out=out)
        np.maximum(out, np.abs(y)-dy-(a*v+b*u), out=out)
        np.maximum(out, np.abs(c*x+s*y)-a-(dx*u+dy*v), out=out)
        np.maximum(out, np.abs(c*y-s*x)-b-(dx*v+dy*u), out=out)
    return result


def compare(control, result):
    if (control.shape != result.shape or control.dtype != np.float64 or result.dtype != np.float64
            or not np.isfinite(control).all() or not np.isfinite(result).all()):
        raise ValueError("Invalid wall distances")
    error = float(np.max(np.abs(control-result)))
    changes, ties = [], []
    for bound in (0.,LIMIT):
        close = (abs(control-bound) <= TOL) | (abs(result-bound) <= TOL)
        ties.append(int(close.sum()))
        changes.append(int((((control < bound) != (result < bound)) & ~close).sum()))
    return dict(maximum_m=error, decisions=changes, near=ties, valid=error <= TOL and not any(changes))


def rows_for(inputs, values):
    output = []
    index = 0
    for row in inputs:
        info = row["scan"]
        count = 2*info["samples"]*len(info["walls"])
        record = {k:row[k] for k in ("seed","task","group")}
        record.update(samples=info["samples"], walls=info["walls"], executed=info["executed"],
                      legacy_mm=info.get("hit",{}).get("mm"), n=count, gaps_mm={}, locations={})
        if count:
            for name, column in zip(POSITIONS, values[:,index:index+count], strict=True):
                j = int(column.argmin())
                t,k,w = np.unravel_index(j,(info["samples"],2,len(info["walls"])))
                record["gaps_mm"][name] = 1000.*float(column[j])
                record["locations"][name] = [int(t),panel.HANDS[k],info["walls"][w]]
        index += count
        output.append(record)
    if values.shape != (len(POSITIONS),index):
        raise ValueError("Incomplete pose panel")
    return output


def totals(rows):
    groups = {}
    for group in panel.GROUPS:
        all_group = [r for r in rows if r["group"]==group]
        if not all_group:
            continue
        tested = [r for r in all_group if r["n"]]
        def flags(fn):
            return [r["seed"] for r in tested if fn(r["gaps_mm"]["C"], r["gaps_mm"]["forward"])]
        groups[group] = dict(n=len(all_group), applicable=len(tested),
            refusals=sum(not r["executed"] for r in all_group),
            original_hit=flags(lambda a,b:a<0.), forward_hit=flags(lambda a,b:b<0.),
            clear=flags(lambda a,b:b>=4.), improvement=flags(lambda a,b:a<4.<=b),
            regression=flags(lambda a,b:b<4.<=a), new_overlap=flags(lambda a,b:b<0.<=a),
            placements={k:sum(r["gaps_mm"][k]>=4. for r in tested) for k in POSITIONS})
    return groups


def run(label):
    from .case_warp import Batch
    if os.environ.get("CX_GPU_GUARDED") != "1":
        raise RuntimeError("Require cx.device")
    target = panel.OUT/(label+".json")
    if target.exists():
        raise ValueError("Completed wall panel")
    entries, table, fingerprint = panel.load(label)
    start = perf_counter()
    engine = Batch(table, DELTA, panel.SIZE)
    original = cpu(table)
    warm, _ = engine.run(table, DELTA)
    setup = perf_counter()-start
    reference = {"cpu":sha(original.tobytes()), "gpu":sha(warm.tobytes())}
    tests = []
    for i in range(REPS):
        for method in (("cpu","gpu") if i%2==0 else ("gpu","cpu")):
            t, usage = perf_counter(),process_time()
            values, event = engine.run(table, DELTA) if method=="gpu" else (cpu(table),None)
            wall, cost = perf_counter()-t,process_time()-usage
            tests.append(dict(method=method, rep=i, wall_s=wall, cpu_s=cost, event_ms=event,
                              same=sha(values.tobytes()) == reference[method], **compare(original,values)))
    good = all(r["valid"] and r["same"] and (r["method"]=="cpu" or r["event_ms"]>0.) for r in tests)
    samples = rows_for(entries, original)
    groups = totals(samples)
    eligible = (label=="full" and good and len(groups["witness"]["clear"])>=18
                and len(groups["gain"]["regression"])<=2)
    med = {name:median(r["wall_s"] for r in tests if r["method"]==name) for name in reference}
    output = dict(batch=panel.ID, phase=label, utc=now(), revision=git("rev-parse","HEAD").decode().strip(),
                  input_sha256=fingerprint, outputs=reference, poses=len(table), positions=POSITIONS,
                  software={k:sha((ROOT/"cx"/k).read_bytes()) for k in ("case_warp.py","case_screen.py")},
                  setup_s=setup, device=engine.info, trials=tests, medians=med,
                  ratio=med["cpu"]/med["gpu"], verified=good, advance=eligible, groups=groups, rows=samples)
    store(target, output)
    print(label, len(samples), len(table), med, good, eligible)
    if not good:
        raise ValueError("Numerical check failed")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("panel", choices=("witnesses","full"))
    run(cli.parse_args().panel)
