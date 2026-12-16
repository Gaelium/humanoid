"""Compare delayed commands, actuator limits and camera vetoes on frozen robot motion."""
import argparse
from collections import Counter, deque
from hashlib import sha256
import json
import os

import mujoco as mj
import numpy as np

from . import lag, motion_frames, overload, raybench, raygeometry, study
from . import rolling_store as store
from .rolling_store import require

EPS = 1.e-8


def checkpoints(n):
    if n < 3:
        raise ValueError("Incomplete trajectory")
    return (0,n//2,n-1)


def verify(check):
    return (not check["different_mask"] and not check["different_article"]
            and not check["different_pixels"] and check["max_m"] <= EPS)


def render(renderer, m, v, sensor, seed, frame, pair):
    xyz,rays = motion_frames.camera(sensor,v)
    args = (m,v,xyz,rays)
    if pair is not None and pair%2:
        cpu,c = raybench.timed(raybench.cpu_cast,*args)
    gpu,g = raybench.timed(renderer.cast,*args)
    gpu.check(len(rays),m.ngeom)
    sample = motion_frames.frame(sensor,gpu.distance,seed,frame)
    evidence = None
    if pair is not None:
        if not pair%2:
            cpu,c = raybench.timed(raybench.cpu_cast,*args)
        cpu.check(len(rays),m.ngeom)
        article = m.body_rootid[m.geom_bodyid] == m.body("article").id
        raw = raybench.compare(sensor,article,cpu,gpu)
        other = motion_frames.frame(sensor,cpu.distance,seed,frame)
        evidence = dict(frame=frame,**raw,cpu_ns=c,gpu_ns=g,gpu_first=not pair%2,
                        different_pixels=int(np.count_nonzero(sample.image!=other.image)))
    return sample,g,evidence


def optical(renderer, index, row, control, smoke=False):
    z = store.load(row)
    record = row["record"]
    seed = record["seed"]
    sensor,_ = raygeometry.source(seed)
    _,m,v = store.setup(record)
    require(store.layout(m)==row["layout"], "Kinematics reordered")
    scene = store.geometry(m)
    require(all(np.array_equal(scene[k],z[k]) for k in ("ids","kinds")), "New visible geometry")
    ids = scene["ids"]
    delta = float(np.max(np.abs(scene["sizes"]-z["sizes"])))
    n = row["frames"]
    sentinels = checkpoints(n)
    pairs = {j:3*index+i for i,j in enumerate(sentinels)}
    recent = deque(maxlen=3)
    decisions, controls = [],[]
    images = sha256()
    total = 0
    for i in range(3 if smoke else n):
        for key in ("qpos","qvel","ctrl"):
            getattr(v,key)[:] = z[key][i]
        mj.mj_fwdPosition(m,v)
        require(not np.any(v.warning.number),"Position computation gave a warning")
        delta = max(delta,float(np.abs(v.geom_xpos[ids]-z["pos"][i]).max()),
                    float(np.abs(v.geom_xmat[ids]-z["rotation"][i]).max()))
        require(delta<=1.e-12,"Visible geometry changed")
        sample, duration, check = render(renderer,m,v,sensor,seed,i,pairs.get(i))
        if check is not None:
            controls.append(check)
        images.update(bytes.fromhex(sample.digest))
        total += duration
        recent.append(sample)
        if len(recent)==3:
            short,long,both = lag.compare(recent[2],recent[1],recent[0])
            decisions.append((short.decision,long.decision,both))
    if smoke:
        require(verify(controls[0]) and len(decisions)==1,"Pilot mismatch")
        return dict(smoke=True,frames=3,reference=controls[0],max_geometry=delta)
    return dict(tape=control["sha256"], decisions=decisions, control=controls, total_gpu_ns=total,
                images_sha256=images.hexdigest(), max_geometry=delta)


def assess(result, row, control, index):
    z = store.load(row)
    decisions = result["decisions"]
    require(result["tape"]==row["tape"] and result["max_geometry"]<=1.e-12
            and len(decisions)==row["frames"]-2 and len(result["images_sha256"])==64,
            "Missing camera history")
    old = result["control"]
    require([r["frame"] for r in old]==list(checkpoints(row["frames"]))
            and all(r["gpu_first"]==((index*3+i)%2==0) for i,r in enumerate(old)),
            "Mismatched CPU sample")
    for a,b,c in decisions:
        require(lag.combine(a,b)==c, "Lost refusal")
    combined = np.array([v[2] for v in decisions])
    flags = overload.ingredients(z["wheels"],z["latch"],combined!=lag.CLEAR)
    scored = {name:overload.scores(d,z["motion"]) for name,d in flags.items()}
    require(all(v==control["policies"]["P"][k] for k,v in scored["P"].items()),"Changed P score")
    return dict(request="/".join(result["id"].split("/")[:2]), mode=control["mode"],
                windows=len(decisions),moving=int((z["motion"]>=.004).sum()),
                scores=scored, camera=Counter(combined.tolist()),
                unavailable_moving=int(np.count_nonzero((combined==lag.UNKNOWN)&(z["motion"]>=.004))),
                known_motion=int(np.count_nonzero((combined==lag.MOTION)&(z["motion"]>=.004))),
                alarm=overload.collision(row["alarm_s"],row["contact_s"]), alarm_s=row["alarm_s"],
                contact_s=row["contact_s"], tape=row["tape"], images_sha256=result["images_sha256"])


def report():
    native,nkey,todo = store.prepared()
    meta, key, rows = store.read_journal(store.DEVICE,store.BATCH,todo)
    device = meta["identity"]["spec"]["renderer"]
    require(meta["identity"]==store.identity(renderer=device,native_digest=nkey),"Changed study inputs")
    data = [assess(r,todo[r["id"]][1],todo[r["id"]][2],i) for i,r in enumerate(rows)]
    references = [v for r in rows for v in r["control"]]
    same = len(references)==60 and all(map(verify,references))
    totals = overload.summarize(data)
    require(totals["windows"]==8494 and totals["moving"]==952, "Different trajectory set")
    if not same:
        totals["latch_pass"] = False
        for p in totals["policies"].values():
            p["advance"] = False
    return dict(batch=store.BATCH,native_source=native["commit"],source=meta["commit"],renderer=device,
                files_sha256=meta["identity"]["files_sha256"],native_rows_sha256=nkey,rows_sha256=key,
                recordings=data, **totals, gpu_frames=sum(r["windows"]+2 for r in data),
                max_geometry=max(r["max_geometry"] for r in rows), matches=same,
                gpu_s=round(sum(r["total_gpu_ns"] for r in rows)/1.e9,4),
                elapsed_s=sum(r["elapsed_s"] for r in rows),cpu_s=sum(r["cpu_s"] for r in rows),
                max_rss_kib=max(r["max_rss_kib"] for r in rows),
                controls=dict(n=len(references),cpu_s=sum(r["cpu_ns"] for r in references)/1.e9,
                              gpu_s=sum(r["gpu_ns"] for r in references)/1.e9,
                              max_m=max(r["max_m"] for r in references),
                              **{k:sum(r[k] for r in references) for k in
                                 ("different_pixels","different_mask","different_article","different_label")}),
                alarm_counts=Counter(r["alarm"] for r in data),
                known_motion=sum(r["known_motion"] for r in data),
                unavailable_moving=sum(r["unavailable_moving"] for r in data),
                camera=sum((r["camera"] for r in data),Counter()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage",choices=("native","native-resume","smoke","run","resume","report"))
    stage = parser.parse_args().stage
    if stage.startswith("native") or stage=="report":
        require(os.environ.get("CUDA_VISIBLE_DEVICES")=="" and len(os.sched_getaffinity(0))==1,
                "Use the CPU supervisor")
    if stage.startswith("native"):
        require(mj.__version__=="3.3.7","Use original model loader")
        study.checked_log(store.identity(),stage=="native-resume",store.schedule(),store.native)
        return
    require(mj.__version__=="4.1.0","Use the optical runtime")
    if stage=="report":
        print(json.dumps(report(),indent=2,allow_nan=False,sort_keys=True))
        return
    _,nkey,todo = store.prepared()
    renderer = raygeometry.device()
    sample = optical(renderer,*next(iter(todo.values())),smoke=True)
    if stage=="smoke":
        print(study.compact(sample))
    else:
        identity = store.identity(renderer=renderer.info,native_digest=nkey)
        study.checked_log(identity,stage=="resume",todo,lambda *args:optical(renderer,*args))


if __name__=="__main__":
    main()
