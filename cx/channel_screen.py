"""cxcase03. Three forearm envelopes against the same two walls and trajectories."""
from collections import Counter
import json
import os
from statistics import median
from time import perf_counter, process_time

import numpy as np

from . import channel, case_panel, case_screen, forward
from .reference import FABLE, ROOT, git, sha
from .worker import now, store

BATCH = "cxcase03"
MODEL = ROOT/"cx/results/cxcase03_model.json"
SOURCES = ("CHANNEL.md","channel.py","channel_build.py","channel_screen.py",
           "case_warp.py","case_screen.py","case_panel.py","forward.py")
NAMES = ("C","J","K")
PARTS = tuple(channel.envelopes("C"))


def vectors():
    # Re-use identical geometry across methods. All boxes share the yawcase frame orientation.
    unique = {}
    indices = []
    for tag in NAMES:
        indices.append([unique.setdefault(box,len(unique)) for box in channel.envelopes(tag).values()])
    positions = np.array([np.array(x.center)[[0,2]]*.001-case_panel.REF[[0,2]] for x in unique])
    sizes = .001*np.array([x.half for x in unique])
    return positions,sizes,np.array(indices)


def compare(a,b):
    match = case_screen.compare(a,b)
    # Keep the old continuous-error test and reject even a threshold change on a near-tie.
    crossing = [int(np.count_nonzero((a<t)!=(b<t))) for t in (0.,case_screen.LIMIT)]
    return dict(match,flips=crossing,valid=match["valid"] and not any(crossing))


def score(entries,control,index,old):
    if control.ndim!=2 or not np.all(np.isfinite(control)):
        raise ValueError("Incomplete distances")
    rows = []
    offset = 0
    for r in entries:
        seed = r["seed"]
        ref = old[seed]
        data = r["scan"]
        n = 2*data["samples"]*len(data["walls"])
        if (n!=ref["n"] or not data["executed"] or any(r[k]!=ref[k] for k in ("task","group"))
                or data["walls"]!=ref["walls"]):
            raise ValueError("Trajectory correspondence")
        row = {k:r[k] for k in ("task","group","seed")}
        rows.append(dict(row,n=n,gaps_mm={},nearest={}))
        if not n:
            continue
        block = control[:,offset:offset+n]
        if block.shape[1]!=n:
            raise ValueError("Missing poses")
        offset += n
        for tag,ids in zip(NAMES,index,strict=True):
            by_part = block[ids]
            part,j = np.unravel_index(by_part.argmin(),by_part.shape)
            t,k,w = np.unravel_index(j,(data["samples"],2,len(data["walls"])))
            rows[-1]["gaps_mm"][tag] = float(by_part[part,j])*1000.
            rows[-1]["nearest"][tag] = [int(t),case_panel.HANDS[k][0]+PARTS[part],data["walls"][w]]
            if tag!="K":
                key = "C" if tag=="C" else "forward"
                if abs(ref["gaps_mm"][key]-1000.*float(by_part[0].min()))>1.e-7:
                    raise ValueError("Changed historical housing gap")
    if offset!=control.shape[1] or len(rows)!=len(old) or {r["seed"] for r in rows}!=set(old):
        raise ValueError("Lost or duplicate observations")
    return rows


def contrasts(rows):
    counts = Counter(r["group"] for r in rows)
    if counts!=case_panel.GROUPS:
        raise ValueError("Unexpected panel")
    summary = {}
    for group in counts:
        subset = [r for r in rows if r["group"]==group and r["n"]]
        data = dict(n=counts[group],applicable=len(subset))
        for name in NAMES:
            data[name] = dict(overlap=sum(r["gaps_mm"][name]<0 for r in subset),
                              clears=sum(r["gaps_mm"][name]>=4. for r in subset))
        for src in ("C","J"):
            def changes(where):
                return sorted(r["seed"] for r in subset if where(r["gaps_mm"][src],r["gaps_mm"]["K"]))
            data[src+"->K"] = dict(gain=changes(lambda a,b:a<4.<=b),loss=changes(lambda a,b:b<4.<=a),
                                   new_overlap=changes(lambda a,b:b<0.<=a))
        summary[group] = data
    return summary


def validate_model():
    model = json.loads(MODEL.read_bytes())
    if (model["batch"]!=BATCH or model["stage"]!="model" or model["fable"]!=FABLE
            or model["fit"]["K"]["overlaps"] or model["models"]["K"]["xml"]==model["models"]["J"]["xml"]):
        raise ValueError("No accepted packaging screen")
    for path,digest in model["files"].items():
        if path not in SOURCES or sha((ROOT/"cx"/path).read_bytes())!=digest:
            raise ValueError("Compiled body check is stale")
    return sha(MODEL.read_bytes())


def run():
    if os.environ.get("CX_GPU_GUARDED")!="1":
        raise RuntimeError("Require cx.device")
    from .case_warp import Batch
    path = ROOT/".local/cxjobs"/BATCH
    if path.resolve()!=path:
        raise ValueError("Unexpected output directory")
    model = validate_model()
    files = {k:sha((ROOT/"cx"/k).read_bytes()) for k in SOURCES}
    if any(sha(git("show","HEAD:cx/"+k))!=v for k,v in files.items()):
        raise ValueError("Source not frozen")
    entries,table,signature = case_panel.load("full")
    prior = json.loads(forward.SOURCE.read_bytes())
    forward.select(prior)
    if signature!=prior["input_sha256"] or len(table)!=prior["poses"] or len(table)!=147056:
        raise ValueError("Unexpected input panel")
    path.mkdir(exist_ok=False)
    provenance = dict(batch=BATCH,model=model,input_sha256=signature,files=files,
                      prior_sha256=sha(forward.SOURCE.read_bytes()),
                      revision=git("rev-parse","HEAD").decode().strip(),utc=now())
    store(path/"start.json",provenance)
    delta,size,index = vectors()
    start = perf_counter()
    batches = [Batch(table,x[None],half) for x,half in zip(delta,size,strict=True)]

    def measure(device):
        if device=="cpu":
            return np.vstack([case_screen.cpu(table,d[None],h) for d,h in zip(delta,size,strict=True)]),None
        result,times = zip(*(b.run(table,d[None]) for b,d in zip(batches,delta,strict=True)))
        return np.vstack(result),float(sum(times))

    host,_ = measure("cpu")
    cuda,_ = measure("cuda")
    setup = perf_counter()-start
    reference = {"cpu":sha(host.tobytes()),"cuda":sha(cuda.tobytes())}
    tests = []
    for i in range(8):
        for device in (("cpu","cuda") if i%2==0 else ("cuda","cpu")):
            start,base = perf_counter(),process_time()
            values,event = measure(device)
            elapsed,cost = perf_counter()-start,process_time()-base
            tests.append(dict(rep=i,method=device,wall_s=elapsed,cpu_s=cost,event_ms=event,
                              same=sha(values.tobytes())==reference[device],**compare(host,values)))
    good = all(t["valid"] and t["same"] and (t["method"]=="cpu" or t["event_ms"]>0.) for t in tests)
    rows = score(entries,host,index,{r["seed"]:r for r in prior["rows"]})
    groups = contrasts(rows)
    eligible = (good and len(groups["witness"]["C->K"]["gain"])>=18 and
                len(groups["gain"]["C->K"]["loss"])<=2 and
                all(not g["J->K"]["new_overlap"] for g in groups.values()))
    med = {d:median(t["wall_s"] for t in tests if t["method"]==d) for d in reference}
    out = dict(**provenance,device=batches[0].info,setup_s=setup,outputs=reference,poses=len(table),
               boxes=len(delta),medians=med,ratio=med["cpu"]/med["cuda"],trials=tests,verified=good,
               rows=rows,groups=groups,consider_motion=eligible)
    store(path/"full.json",out)
    print(BATCH,len(rows),len(table),med,good,eligible)
    if not good:
        raise ValueError("Numerical mismatch")


if __name__=="__main__":
    run()
