"""An unseen-article check of the GPU delayed-command referral in cxrigid07."""
import json
import os
from pathlib import Path
import re
import sys
import time

import mujoco as mj
import numpy as np

from . import delay, mug_prediction, plate_batch, plate_contact, rigid, watch_pulse
from .co_report import read
from .co_run import JOBS,require
from .feed import save
from .reference import ROOT,sha

OUT = JOBS/"cxrigid08"
CASES = {"block":(2,"early"),"spoon":(3,"late")}
FILES = (*delay.FILES,"LAG_TRANSFER.md","lag_panel.py","lag_warp.py","join_watch_read.py")


def collect(tag,export=False):
    """Authenticate all members of the panel and export only the integrated machine."""
    from . import replay
    index,kind = CASES[tag]
    name = f"joinwatch{index}i"
    source, = (JOBS/"cxtwin01").glob(name+"-*/result.json")
    folder = source.parent
    raw = read(source)
    row = json.loads(raw)
    require(row["name"] == name and sha(raw) == json.loads(read(folder/"end.json"))["files"]["result.json"]
            and not row["human_interventions"] and row["case"] == [tag,kind])
    require(row["tape"] and row["tape"]["frames"] >= 2,"No usable tape. Do not substitute another.")
    xml = OUT/tag/"fixture.xml"
    if export:
        from . import combine,frozen,join_recovery,join_watch_read,join_progress
        require(mj.__version__ == "3.3.7")
        group = join_progress.group_report(f"watch{index}")
        require(set(group["columns"])==set("ksi") and group["columns"]["i"]["sha256"] == sha(raw)
                and group["decision"] is None)
        checked = join_watch_read.verified(folder)
        require(all(checked[k] == v for k,v in row.items()) and frozen.activate() == row["source"]["subset"])
        from fable import hardware,recover,world
        case,scene = join_recovery.request(recover,index,"i")
        env = dict(scene)
        env.setdefault("neighbors",[])
        ident = combine.inspect(case,env)[0]
        require(all(row["binding"][k] == v for k,v in ident.items()))
        saved = hardware.build(world.settings(case,env),world.stub_plan())[3].encode()
        require(sha(saved) == ident["assets"] and combine.robot(saved.decode()) == ident["machine"])
        if not xml.exists():
            with xml.open("xb") as f:
                f.write(saved)
        require(saved == read(xml))
    asset = read(xml)
    require(sha(asset) == row["binding"]["assets"])
    m = mj.MjModel.from_xml_string(asset.decode())
    j = m.joint("object")
    require(m.body("article").id == int(j.bodyid[0]) and j.type[0] == mj.mjtJoint.mjJNT_FREE
            and m.opt.iterations == 35 and m.opt.impratio == 8. and m.opt.tolerance == 1.e-9)
    tape = replay.unpack(folder,dict(tape=row["tape"],duration=row["values"]["sim_s"]))
    x,a,b = mug_prediction.pair_states(tape)
    n = len(x["ctrl"])
    require(len(a) == row["tape"]["frames"] and len(b)+1 == len(a)
            and all(x[k].shape == (n,w) for k,w in zip(plate_batch.FIELDS,(m.nq,m.nv,m.nu),strict=True))
            and all(np.array_equal(x[k][a[1:]],x[k][b]) for k in ("qpos","qvel")))
    meta = dict(trajectory=folder.name,frames=len(a),worlds=n,source=sha(raw),
                slots=len(a)+len(b),plant=sha(asset),inventory=watch_pulse.model_ok(m),
                tape=row["tape"]["sha256"],mapping=sha(a.tobytes()+b.tobytes()),
                arrays={k:sha(v.tobytes()) for k,v in x.items()},
                aliases=(1+np.flatnonzero(delay.aliases(x,a,b))).tolist(),
                code={k:sha(read(ROOT/"cx"/k)) for k in FILES})
    return m,x,a,b,meta


def chunks(a,b,width=456):
    """Pack chronological pairs. A local index-zero sentinel never adds a duplicate world."""
    require(len(a) == len(b)+1 and len(b) and 1 <= width <= 456)
    for first in range(0,len(b),width):
        stop = min(first+width,len(b))
        u = a[first+1:stop+1]
        v = b[first:stop]
        root = a[0] if first == 0 else u[0]
        order,ids = np.unique(np.r_[root,u,v],return_inverse=True)
        local = ids.astype(np.int32)
        now,late = local[:len(u)+1],local[len(u)+1:]
        require(np.array_equal(order[now[1:]],u) and np.array_equal(order[late],v) and len(order) <= 913)
        yield first,order,now,late


def score(views,now,late,device,decision,collapsed):
    """Recompute thresholds on the raw device projections and all native states."""
    rho = delay.ratios(device,now,late)
    recomputed = delay.review_masks(views["gpu"]["counts"],rho,collapsed,now,late)
    require(np.max(np.abs(rho-decision[:,1])) < 2.e-5 and np.array_equal(recomputed,decision[:,2]))
    scores = delay.classify_pairs(views,now,late,device,decision)
    selected = (decision[:,2].astype(np.int32)&5) == 0
    kept = set((np.flatnonzero(selected)+1).tolist())
    missed = sorted(kept.intersection(scores["violations"]))
    responses = list(scores["response"].values())
    positive = set.intersection(*(set(t) for t in responses))
    scores["candidate"] = dict(kept=len(kept),referred=len(late)-len(kept),missed=missed,
        positive=len(positive),positive_retained=len(kept & positive),
        higher_coverage=len(kept)>scores["routing"]["support"]["kept"])
    return scores


def reference(tag,mode):
    require(mj.__version__ == plate_contact.VERSIONS[mode] and OUT.resolve() == OUT)
    out = OUT/tag
    require(out.resolve()==out)
    out.mkdir(mode=0o700,parents=True,exist_ok=True)
    path = out/(mode+".npz")
    require(not path.exists() and not path.with_suffix(".json").exists())
    m,x,now,late,meta = collect(tag,mode=="native")
    if mode == "host":
        control(tag,"native",meta)
    obj = m.body("article").id
    fixed = m.body_weldid == 0
    n = meta["worlds"]
    q,v = np.empty((n,m.nq)),np.empty((n,m.nv))
    omega = np.empty((rigid.STEPS,n,3))
    count = np.zeros((rigid.STEPS,n,3),np.int32)
    d = mj.MjData(m)
    peak = rows = 0
    start,cpu = time.perf_counter(),time.process_time()
    for i in range(n):
        mj.mj_resetData(m,d)
        for k in plate_batch.FIELDS:
            getattr(d,k)[:] = x[k][i]
        for s in range(rigid.STEPS):
            mj.mj_step(m,d)
            require(not d.warning.number.any() and np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all())
            omega[s,i] = d.joint("object").qvel[3:]
            rows,peak = max(rows,d.nefc),max(peak,d.ncon)
            bodies = m.geom_bodyid[d.contact.geom]
            present = (bodies == obj).any(axis=1)
            active = present & (d.contact.efc_address >= 0)
            stationary = fixed[bodies[active]].any(axis=1).sum()
            count[s,i] = [present.sum(),active.sum()-stationary,stationary]
        q[i],v[i] = d.qpos,d.qvel
        require(abs(d.time-.005) < 1.e-8)
    elapsed,cost = time.perf_counter()-start,time.process_time()-cpu
    y = rigid.features(m,q,v)
    require(np.isfinite(y).all() and np.array_equal(y[:,22:],omega[-1]))
    with path.open("xb") as f:
        np.savez(f,pos=q,vel=v,features=y,counts=count,omega=omega,now=now,late=late)
    record = dict(input=meta,version=mj.__version__,sha256=sha(read(path)),steps=n*rigid.STEPS,
                  validation_s=elapsed,cpu_s=cost,peak_contacts=int(peak),peak_constraints=int(rows))
    save(path.with_suffix(".json"),record)
    print(tag,mode,n,"predictions",record["steps"],"steps",round(elapsed,3),"s,",
          rows,"rows",peak,"contacts",flush=True)


def control(tag,mode,meta):
    path = OUT/tag/(mode+".npz")
    raw = read(path.with_suffix(".json"))
    r = json.loads(raw)
    n = meta["worlds"]
    require(r["input"]==meta and r["version"]==plate_contact.VERSIONS[mode]
            and r["steps"]==n*rigid.STEPS and r["sha256"]==sha(read(path)))
    with np.load(path,allow_pickle=False) as f:
        require(sha(f["now"].tobytes()+f["late"].tobytes()) == meta["mapping"])
        data = {k:f[k] for k in ("counts","omega","features")}
    require(data["counts"].shape == data["omega"].shape == (rigid.STEPS,n,3)
            and data["features"].shape == (n,25) and np.array_equal(data["features"][:,22:],data["omega"][-1])
            and np.isfinite(data["omega"]).all() and np.min(data["counts"]) >= 0)
    return data,sha(raw)


def compare(tag,m,x,now,late,meta,history):
    n = meta["worlds"]
    require(history["counts"].shape == history["omega"].shape == (rigid.STEPS,n,3)
            and history["device"].shape == (n,25) and history["decisions"].shape == (len(late),3)
            and np.min(history["counts"]) >= 0 and all(np.isfinite(t).all() for t in history.values()))
    views,digests = {},{}
    for mode in plate_contact.VERSIONS:
        views[mode],digests[mode] = control(tag,mode,meta)
    y = rigid.features(m,history["q"].astype(float),history["v"].astype(float))
    views["gpu"] = dict(features=y,counts=history["counts"],omega=history["omega"])
    scores = score(views,now,late,history["device"],history["decisions"],delay.aliases(x,now,late))
    return scores,digests


def readback(tag,key):
    from . import gpu_usage,thermal_epoch,warp_run
    folder = thermal_epoch.BASE/key
    guard = gpu_usage.measure(key)
    s,e,r = (json.loads(read(folder/(k+".json"))) for k in ("start","end","result"))
    w = r["work"]
    m,x,a,b,meta = collected = collect(tag)
    require(w["batch"] == OUT.name+tag and s["task"] == r["task"] == "lag"+tag and w["input"] == meta
            and s["files"] == warp_run.sources("lag"+tag) and e["counters"] == s["proof"]["counters"]
            and guard["steps"] == w["steps"] == meta["worlds"]*rigid.STEPS*rigid.REPS)
    path = folder/"predictions.npz"
    require(w["sha256"] == sha(read(path)))
    with np.load(path,allow_pickle=False) as z:
        data = dict(z)
    count = 0
    for (first,ix,now,late),row in zip(chunks(a,b),w["graphs"],strict=True):
        local = {k:section(k,value,first,len(late),ix) for k,value in data.items()}
        hashes = {k:vhash(v) for k,v in local.items()}
        require(row["first"] == first and row["worlds"] == len(ix) and row["warm"]["hashes"] == hashes
                and row["scratch"] <= row["reserved"] == 1984*2**20 and len(row["clocks"]) == rigid.REPS)
        for c in row["clocks"]:
            require(c["hashes"] == hashes and 0 < c["constraints"] <= 144 and c["contacts"] > 0
                    and c["elapsed_s"] >= c["event_s"] > 0 and c["clock"] == rigid.STEPS)
        count += len(ix)
    require(w["submitted_steps"] == count*rigid.STEPS*rigid.REPS)
    report,digests = compare(tag,*collected,data)
    require(report == w["comparison"] and digests == w["cpu_refs"])
    print(json.dumps(dict(result=sha(read(folder/"result.json")),verified=True,work=w,guard=guard),
                     sort_keys=True,allow_nan=False))


def section(key,data,start,count,ix):
    if key == "decisions":
        return data[start:start+count]
    if key in ("counts","omega"):
        return data[:,ix]
    require(key in ("q","v","device"))
    return data[ix]


def vhash(a):
    return sha(np.ascontiguousarray(a).tobytes())


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    tag,action = args[-2:]
    verify = re.fullmatch("warp-[a-f0-9]{32}",action) is not None
    require(tag in CASES and (action in plate_contact.VERSIONS or verify)
            and os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if action == "native" else ".local/gpu"))
    if len(args) == 2:
        cool.MODULES += ("cx.lag_panel",)
        sys.argv[1:] = ["--light","cx.lag_panel","checked",tag,action]
        cool.main()
    else:
        require(args == ["checked",tag,action])
        if verify:
            readback(tag,action)
        else:
            reference(tag,action)
