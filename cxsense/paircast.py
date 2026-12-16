"""Compare matched modern CPU and CUDA rays before evaluating the same optical policies."""
import argparse
import csv
import gc
from hashlib import sha256
import json
import os
import sys
from time import perf_counter_ns
from unittest.mock import patch

import mujoco as mj
import numpy as np

from robot import depth, home, home_view
from robot.ledger import canonical
from . import fusion, optics, pairs, raygeometry, reverse, study
from .stats import paired

BATCH = "cxview04"
OUT = study.SCRATCH/BATCH
LABELS = ("S","R",*fusion.METHODS)
FILES = (*pairs.SOURCES,"raygeometry.py","raykernels.py","paircast.py","paircast_protocol.md")
SLOTS = optics.SLOTS
NATIVE = mj.mj_multiRay
EPS = 1.e-8


def origin():
    """Recheck the old frame and case bindings, allowing only a different interpreter/runtime."""
    folder = study.SCRATCH/pairs.BATCH
    man = json.loads((folder/"manifest.json").read_bytes())
    previous = man["identity"]
    current = pairs.metadata()
    fields = ("batch","checkpoint","spec","cases_sha256","files_sha256","files","threads")
    if (previous["packages"]["mujoco"]!="3.3.7" or
            study.compact({k:previous[k] for k in fields})!=study.compact({k:current[k] for k in fields})):
        raise ValueError("Unmatched native reference")
    data = (folder/"rows.jsonl").read_bytes()
    approved = json.loads((study.ROOT/"cxsense/cxview03.json").read_bytes())
    if (approved["rows_sha256"]!=study.digest(data) or approved["commit"]!=man["commit"]
            or approved["history_sha256"]!=study.digest(pairs.HISTORY.read_bytes())):
        raise ValueError("Changed archived images or rows")
    rows = [json.loads(v) for v in data.splitlines()]
    selection = pairs.jobs()
    if [r["id"] for r in rows]!=list(selection):
        raise ValueError("Wrong reference order")
    pairs.history(rows)
    jobs = {r["id"]:(i,*selection[r["id"]],r) for i,r in enumerate(rows)}
    return approved["rows_sha256"],jobs


def metadata(control,device):
    paths = [study.ROOT/"cxsense"/p for p in (*FILES,"cxview03.json","cxview01.csv")]
    return study.identity(BATCH,dict(control=control,device=device,labels=list(LABELS),eps_m=EPS),paths)


class Meter:
    """Local interception only. Secondary rays needing a material mask stay native on both sides."""
    def __init__(self,renderer):
        self.renderer = renderer
        self.distance = []
        self.labels = []
        self.bind = sha256()
        self.ns = self.secondary_ns = self.secondary = 0

    def __call__(self,m,v,eye,ray,mask,static,exclude,ids,distance,normal,n,cut):
        if (normal is not None or static!=1 or exclude!=-1 or cut!=3.2 or ray.shape!=(3*n,)
                or ids.shape!=(n,) or distance.shape!=(n,)):
            raise ValueError("Different optical query")
        if mask is not None:
            if not np.array_equal(mask,[1,0,1,1,1,1]):
                raise ValueError("Unknown mask")
            expected = m.body_rootid[m.geom_bodyid]==m.body("article").id
            if not np.array_equal(m.geom_group,expected):
                raise ValueError("Unexpected glass intervention")
            start = perf_counter_ns()
            NATIVE(m,v,eye,ray,mask,static,exclude,ids,distance,normal,n,cut)
            self.secondary_ns += perf_counter_ns()-start
            self.secondary += n
            return
        self.bind.update(eye.tobytes())
        self.bind.update(ray.tobytes())
        self.bind.update(v.geom_xpos.tobytes())
        self.bind.update(v.geom_xmat.tobytes())
        start = perf_counter_ns()
        if self.renderer is None:
            NATIVE(m,v,eye,ray,None,static,exclude,ids,distance,normal,n,cut)
        else:
            cast = self.renderer.cast(m,v,eye,ray.reshape(n,3))
            ids[:] = cast.geometry
            distance[:] = cast.distance
        self.ns += perf_counter_ns()-start
        raygeometry.Cast(distance,ids).check(n,m.ngeom)
        # Later optical noise and glass replacement may edit distance in place.
        self.distance.append(distance.copy())
        self.labels.append(ids.copy())


def compare(a,b,cosine,article):
    """Score optical depth, visibility and article labeling where both are in sensor range."""
    if a.bind.digest()!=b.bind.digest() or len(a.distance)!=len(b.distance):
        raise ValueError("Ray input mismatch")
    x,y = (np.concatenate(m.distance) for m in (a,b))
    if x.shape!=y.shape or x.shape!=cosine.shape:
        raise ValueError("Missing scan band")
    u,v = x*cosine,y*cosine
    valid,other = (u>.28)&(u<3.),(v>.28)&(v<3.)
    both = valid & other
    delta = np.abs(u[both]-v[both])
    left,right = (np.concatenate(m.labels)[both] for m in (a,b))
    if np.any(left<0) or np.any(right<0):
        raise ValueError("Missing geometry on a positive depth")
    return dict(rays=len(x),calls=len(a.distance),mask=int(np.count_nonzero(valid!=other)),
                outside=int((delta>EPS).sum()),max_m=float(delta.max(initial=0.)),
                label=int(np.count_nonzero(left!=right)),
                article=int(np.count_nonzero(article[left]!=article[right])),
                secondary=[a.secondary,b.secondary],secondary_ns=[a.secondary_ns,b.secondary_ns],
                cpu_ns=a.ns,cuda_ns=b.ns,binding=a.bind.hexdigest())


def frame(renderer,model,data,seed,slot,profile,first):
    cam = home_view.calibration("left" if slot=="L" else "right")
    sensor = depth.Synthetic(cam,seed+(13571 if slot=="L" else 0))
    group = model.geom_group.copy()
    outputs = {}
    for key in (("cuda","cpu") if first else ("cpu","cuda")):
        meter = Meter(renderer if key=="cuda" else None)
        with patch.object(mj,"mj_multiRay",meter):
            image = reverse.capture(model,data,seed,slot,profile)
        if not np.array_equal(group,model.geom_group):
            raise ValueError("Sensor changed the plant")
        outputs[key] = (meter,image)
    (a,cpu),(b,gpu) = outputs["cpu"],outputs["cuda"]
    article = model.body_rootid[model.geom_bodyid]==model.body("article").id
    result = compare(a,b,sensor.cos,article)
    result.update(cpu=cpu.digest,cuda=gpu.digest,cuda_first=first,
                  different=int(np.count_nonzero(cpu.image!=gpu.image)))
    return gpu,result


def valid(r):
    return (not any(r[k] for k in ("mask","outside","article","different"))
            and 0.<=r["max_m"]<=EPS and r["cpu"]==r["cuda"] and r["secondary"][0]==r["secondary"][1])


class Run:
    def __init__(self):
        if (os.environ.get("CX_GPU_GUARDED")!="1" or mj.__version__!="4.1.0"
                or len(os.sched_getaffinity(0))!=1):
            raise RuntimeError("Use the modern device supervisor")
        from .raykernels import Renderer
        self.renderer = Renderer()

    def __call__(self,i,case,profile,control):
        room = home_view.environment(case)
        with optics.rig("pair"):
            _,m,v,xml = home_view.initial(case,room)
        ids = dict(initial_sha256=home.state_hash(v),xml_sha256=study.digest(xml.encode()),
                   room_sha256=study.digest(canonical(room).encode()))
        if any(value!=control[key] for key,value in ids.items()):
            raise ValueError("Room, model or reset differs across runtimes")
        frames,tests = {},{}
        for j,slot in enumerate(SLOTS):
            f,check = frame(self.renderer,m,v,case["seed"],slot,profile,(i+j)%2==1)
            frames[slot] = f
            tests[slot] = dict(check,legacy=control["frames"][slot])
        if home.state_hash(v)!=ids["initial_sha256"]:
            raise ValueError("Capture moved the original robot")
        reports = pairs.score(room,case["task"],frames,LABELS)
        gc.collect()
        return dict(**ids,task=case["task"],cell=case["cell"],profile=profile,seed=case["seed"],
                    tests=tests,reports=reports,verified=all(map(valid,tests.values())))


def checked():
    control,jobs = origin()
    manifest = json.loads((OUT/"manifest.json").read_bytes())
    prior = manifest["identity"]
    now = metadata(control,prior["spec"]["device"])
    if prior!=json.loads(study.compact(now)) or prior["packages"]["mujoco"]!="4.1.0":
        raise ValueError("Optical environment changed")
    data = (OUT/"rows.jsonl").read_bytes()
    rows = [json.loads(v) for v in data.splitlines()]
    if [r["id"] for r in rows]!=list(jobs):
        raise ValueError("Incomplete camera comparison")
    for r,(i,case,profile,old) in zip(rows,jobs.values(),strict=True):
        if (any(r[k]!=old[k] for k in ("task","cell","profile","seed","initial_sha256","xml_sha256","room_sha256"))
                or set(r["reports"])!=set(LABELS) or set(r["tests"])!=set(SLOTS)
                or r["verified"]!=all(map(valid,r["tests"].values()))):
            raise ValueError("Inconsistent binding")
        for j,k in enumerate(SLOTS):
            check = r["tests"][k]
            if (check["legacy"]!=old["frames"][k] or check["cuda_first"]!=((i+j)%2==1)
                    or min(check["cpu_ns"],check["cuda_ns"])<=0 or check["rays"]!=512*384
                    or check["calls"]!=(16 if profile in ("moving",*reverse.VARIANTS) else 1)):
                raise ValueError("Unmatched depth comparison")
    return manifest,study.digest(data),rows,jobs


def summarize(rows,jobs):
    exposures = [r["tests"][slot] for r in rows for slot in SLOTS]
    totals = {k:sum(v[k] for v in exposures) for k in
              ("cpu_ns","cuda_ns","rays","calls","mask","outside","article","label","different")}
    verified = all(map(valid,exposures))
    totals.update(verified=verified,n=len(exposures),max_m=max(v["max_m"] for v in exposures),
                  faster=sum(v["cuda_ns"]<v["cpu_ns"] for v in exposures),
                  first=sum(v["cuda_first"] for v in exposures),
                  secondary_cpu_rays=sum(v["secondary"][0] for v in exposures),
                  secondary_cuda_path_rays_on_cpu=sum(v["secondary"][1] for v in exposures),
                  secondary_cpu_ns=sum(v["secondary_ns"][0] for v in exposures),
                  secondary_cuda_path_ns_on_cpu=sum(v["secondary_ns"][1] for v in exposures),
                  matched=sum(valid(v) for v in exposures),same_legacy=sum(v["cuda"]==v["legacy"] for v in exposures),
                  invalid=[r["id"] for r in rows if not r["verified"]])
    scores,change = {},{}
    for profile in pairs.VARIANTS:
        items = [r for r in rows if r["profile"]==profile]
        scores[profile] = pairs.summarize(items)
        def values(data,m,metric):
            return {(r["task"],r["cell"]):r["reports"][m][metric] for r in data}
        previous = [jobs[r["id"]][-1] for r in items]
        pairs_of_views = [r["tests"][slot] for r in items for slot in SLOTS]
        change[profile] = dict(changed_images=sum(v["cuda"]!=v["legacy"] for v in pairs_of_views),
                               cpu_s=sum(v["cpu_ns"] for v in pairs_of_views)/1.e9,
                               cuda_s=sum(v["cuda_ns"] for v in pairs_of_views)/1.e9,
                               endpoints={m:{key:paired(values(items,m,key),values(previous,m,key))
                                             for key in ("target","scene")} for m in LABELS})
    ratio = totals["cpu_ns"]/totals["cuda_ns"]
    return dict(measurements=totals,device_ratio=ratio,accelerate_unmasked=verified and ratio>=1.10,
                results=scores,gates=pairs.decisions(scores) if verified else None,legacy=change)


def export(rows,jobs):
    writer = csv.writer(sys.stdout,lineterminator="\n")
    writer.writerow(("task","cell","profile","method","verified","legacy_target","target","legacy_scene",
                     "scene","accepted","refusal","seconds"))
    for r in rows:
        for method in LABELS:
            prior = jobs[r["id"]][-1]["reports"][method]
            cur = r["reports"][method]
            writer.writerow((r["task"],r["cell"],r["profile"],method,int(r["verified"]),int(prior["target"]),
                             int(cur["target"]),int(prior["scene"]),int(cur["scene"]),int(cur["accepted"]),
                             cur["refusal"],cur["seconds"]))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("command",choices=("run","resume","report","csv","smoke"))
    args = cli.parse_args()
    if args.command in ("run","resume","smoke"):
        engine = Run()
        control,jobs = origin()
        # Fixed warm-up covers both the primary and the masked glass recast, outside timing.
        sample = next(x for x in jobs.values() if x[2]=="glass")
        first = engine(*sample)
        if not first["verified"]:
            raise ValueError("Glass warm-up disagrees")
        if args.command=="smoke":
            for phase in ("nominal","moving","reverse"):
                x = next(j for j in jobs.values() if j[2]==phase)
                check = engine(*x)
                if not check["verified"]:
                    raise ValueError(f"Modern depth disagreement on {phase}")
            print("Verified glass, nominal, moving and reverse smoke cases")
        else:
            study.checked_log(metadata(control,engine.renderer.info),args.command=="resume",jobs,engine)
    else:
        if os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1:
            raise RuntimeError("Use the modern host guard")
        manifest,digest,rows,jobs = checked()
        if args.command=="csv":
            export(rows,jobs)
        else:
            output = summarize(rows,jobs)
            output.update(batch=BATCH,rows_sha256=digest,source=manifest["commit"],
                          files_sha256=manifest["identity"]["files_sha256"],spec=manifest["identity"]["spec"],
                          total_host_cpu_s=sum(r["cpu_s"] for r in rows),
                          total_wall_s=sum(r["elapsed_s"] for r in rows),peak_kib=max(r["max_rss_kib"] for r in rows))
            print(json.dumps(output,indent=2,sort_keys=True,allow_nan=False))


if __name__=="__main__":
    main()
