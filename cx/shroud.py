"""cxcase04. Can the guard follow the supported drive position without thinning the cover?"""
import json
import os
from statistics import median
from time import perf_counter, process_time

import numpy as np

from . import case_panel, case_screen, channel, channel_screen, forward
from .reference import git, ROOT, sha
from .worker import now, store

BATCH = "cxcase04"
INPUT = ROOT/"cx/results/cxcase03_full.json"
REARS = {"long":71.,"L":76.,"short":81.}
PROBES = (*REARS,"step")
Box = channel.Box


def box(rear,front,side,low,high):
    return Box(((rear+front)/2,0.,(low+high)/2),((front-rear)/2,side,(high-low)/2))


def shapes():
    primary = {k:(box(rear,157.,62.,45.,123.),) for k,rear in REARS.items()}
    return dict(primary,step=(box(76.,157.,56.,45.,123.),box(102.,148.,62.,105.,123.)))


def margins(covers, fit):
    """Axis-aligned motor and gear extents. The positive half also represents its mirror."""
    base = covers[0]
    crown = covers[-1]
    def gap(b,lo,hi):
        return min(min(x-(c-h),c+h-y) for x,y,c,h in zip(lo,hi,b.center,b.half,strict=True))
    px,py = fit["pinion_mm"]
    out = fit["output_mm"]
    values = dict(motor=gap(base,fit["motor_lo_mm"],fit["motor_hi_mm"]),
                  wheel=gap(base,(out-23.,-23.,109.),(out+23.,23.,117.)),
                  pinion=gap(crown,(px-19.,py-19.,109.),(px+19.,py+19.,117.)))
    if min(values.values())<3.-1.e-10:
        raise ValueError("Insufficient space around motor or gear")
    values["rear"] = fit["motor_lo_mm"][0]-base.center[0]+base.half[0]
    if not all(gap(channel.envelopes("K")["yawcase"],np.subtract(b.center,b.half),
                   np.add(b.center,b.half))>=0. for b in covers):
        raise ValueError("Proposed envelope enlarged")
    return values


def geometry():
    delta,half,index = channel_screen.vectors()
    extra,ids = [],{}
    for name,boxes in shapes().items():
        ids[name] = [len(delta)+len(extra)+i for i in range(len(boxes))]
        extra.extend(boxes)
    return (np.vstack([delta,*[np.array(b.center)[[0,2]]*.001-case_panel.REF[[0,2]] for b in extra]]),
            np.vstack([half,*[np.array(b.half)*.001 for b in extra]]),index,ids)


def analyze(entries,raw,idx,ids,prior,original):
    """Recompute the complete C, J and K controls before substituting a new envelope."""
    controls = channel_screen.score(entries,raw,idx,original)
    if len(controls)!=len(prior) or len({r["seed"] for r in controls})!=len(controls):
        raise ValueError("Control size")
    for row in controls:
        p = prior[row["seed"]]
        if (p.keys()!=row.keys() or any(p[k]!=v for k,v in row.items() if k!="gaps_mm")
                or p["gaps_mm"].keys()!=row["gaps_mm"].keys()
                or any(abs(p["gaps_mm"][k]-v)>1.e-7 for k,v in row["gaps_mm"].items())):
            raise ValueError("Changed original three-box control")
    # The union of the two step boxes is exactly represented for each wall
    # by the smaller of their two separation measures.
    working = raw.copy()
    by_shape,details = {},{}
    for label,selected in ids.items():
        working[idx[2,0]] = np.min(raw[selected],axis=0)
        changed = channel_screen.score(entries,working,idx,original)
        for before,after in zip(controls,changed,strict=True):
            if not before["n"]:
                continue
            old,new = before["gaps_mm"]["K"],after["gaps_mm"]["K"]
            if new<old-1.e-7:
                raise ValueError("Nested guard reduced separation")
            if old<4. or before["group"]=="witness":
                details.setdefault(str(before["seed"]),{})[label] = dict(
                    gap_mm=new,nearest=after["nearest"]["K"])
        groups = channel_screen.contrasts(changed)
        # channel_screen calls the third comparison column K. Export with its true label.
        by_shape[label] = {key:dict(n=g["n"],applicable=g["applicable"],**g["K"],
                                  vs_C=g["C->K"],vs_J=g["J->K"]) for key,g in groups.items()}
    return by_shape,details


def screen_gate(g):
    return (len(g["witness"]["vs_C"]["gain"])>=18 and len(g["gain"]["vs_C"]["loss"])<=2
            and not any(r["vs_J"]["new_overlap"] for r in g.values())
            and g["witness"]["clears"]>=33)


def run():
    if os.environ.get("CX_GPU_GUARDED")!="1":
        raise RuntimeError("Use cx.device")
    from .case_warp import Batch
    prev = json.loads(INPUT.read_bytes())
    if (not prev["verified"] or prev["consider_motion"] or prev["model"]!=channel_screen.validate_model()
            or prev["prior_sha256"]!=sha(forward.SOURCE.read_bytes())):
        raise ValueError("Unmatched K controls")
    files = dict(prev["files"])
    files.update({k:sha((ROOT/"cx"/k).read_bytes()) for k in ("SHROUD.md","shroud.py")})
    if any(sha(git("show","HEAD:cx/"+k))!=v or sha((ROOT/"cx"/k).read_bytes())!=v for k,v in files.items()):
        raise ValueError("Unexpected source")
    fit = channel.fit("K")
    checks = {label:margins(boxes,fit) for label,boxes in shapes().items()}
    entries,x,signature = case_panel.load("full")
    if signature!=prev["input_sha256"] or len(x)!=prev["poses"]:
        raise ValueError("New panel")
    folder = ROOT/".local/cxjobs"/BATCH
    if folder.resolve()!=folder:
        raise ValueError("Unexpected experiment location")
    folder.mkdir()
    provenance = dict(batch=BATCH,files=files,prior_sha256=sha(INPUT.read_bytes()),
                      revision=git("rev-parse","HEAD").decode().strip(),utc=now(),input_sha256=signature)
    store(folder/"start.json",provenance)
    d,h,idx,ids = geometry()
    begin = perf_counter()
    engines = [Batch(x,v[None],size) for v,size in zip(d,h,strict=True)]
    def bench(label):
        if label=="cpu":
            return np.vstack([case_screen.cpu(x,v[None],size) for v,size in zip(d,h,strict=True)]),None
        val,t = zip(*(e.run(x,v[None]) for e,v in zip(engines,d,strict=True)))
        return np.vstack(val),float(sum(t))
    reference,_ = bench("cpu")
    cuda,_ = bench("cuda")
    setup = perf_counter()-begin
    outputs = {"cpu":sha(reference.tobytes()),"cuda":sha(cuda.tobytes())}
    tests = []
    for i in range(8):
        for method in (("cpu","cuda") if i%2==0 else ("cuda","cpu")):
            start,base = perf_counter(),process_time()
            value,event = bench(method)
            elapsed,cpu = perf_counter()-start,process_time()-base
            tests.append(dict(method=method,rep=i,wall_s=elapsed,cpu_s=cpu,event_ms=event,
                              repeat=sha(value.tobytes())==outputs[method],**channel_screen.compare(reference,value)))
    verified = all(r["valid"] and r["repeat"] and (r["method"]=="cpu" or r["event_ms"]>0) for r in tests)
    original = json.loads(forward.SOURCE.read_bytes())
    scores, details = analyze(entries,reference,idx,ids,{r["seed"]:r for r in prev["rows"]},
                              {r["seed"]:r for r in original["rows"]})
    med = {k:median(r["wall_s"] for r in tests if r["method"]==k) for k in outputs}
    result = dict(**provenance,verified=verified,consider_motion=verified and screen_gate(scores["L"]),
                  poses=len(x),placements=len(d),margins_mm=checks,device=engines[0].info,
                  summaries=scores,details=details,tests=tests,medians=med,outputs=outputs,setup_s=setup,
                  ratio=med["cpu"]/med["cuda"])
    store(folder/"full.json",result)
    print(BATCH,verified,result["consider_motion"],med)
    if not verified:
        raise ValueError("Device validation failed")


if __name__=="__main__":
    run()
