"""Retain the continuous contact interval, independently of collision point selection."""
from copy import copy
from itertools import combinations
import json
import os
from pathlib import Path
import sys
import tempfile

import mujoco as mj
import numpy as np

from . import contact_span as span, join_evidence, replay, twin
from .co_report import read
from .co_run import JOBS,require
from .feed import save
from .reference import ROOT,sha

OUT = JOBS/"cxspan02"
BASELINE = "3b57502dc0647efcd77cdc1b471ec78a99788539d7318ff09913b97257feb2f7"
LABELS = tuple(f"{h}/{n}" for h,n in span.PROFILES)
EPS = 1.e-9
CORNERS = np.array(list(combinations(range(12),3)))
FILES = ("contact_patch.py","contact_patch_warp.py","CONTACT_PATCH.md","contact_span.py",
         "CONTACT_SPAN.md","trajectory_warp.py","join_evidence.py","replay.py")


def planes(a,b,t,r):
    """Independently intersect all triples of supporting planes. Columns of r are wall axes."""
    n = len(a)
    require(0 < n <= 128 and a.shape==b.shape==t.shape==(n,3) and r.shape==(n,3,3))
    axes = np.broadcast_to(np.eye(3),r.shape)
    coords = (t[:,None,:]@r)[:,0]
    normal = np.concatenate((axes,-axes,r.swapaxes(1,2),-r.swapaxes(1,2)),axis=1)
    dist = np.concatenate((a,a,b+coords,b-coords),axis=1)
    x,y,z = (normal[:,c] for c in CORNERS.T)
    u,v,w = (dist[:,c,None] for c in CORNERS.T)
    yz = np.cross(y,z)
    determinant = (x*yz).sum(axis=2)
    ok = np.abs(determinant)>1.e-13
    num = u*yz+v*np.cross(z,x)+w*np.cross(x,y)
    pts = np.divide(num,determinant[:,:,None],out=np.zeros_like(num),where=ok[:,:,None])
    ok &= np.all((pts @ normal.swapaxes(1,2)) <= dist[:,None]+1.e-13,axis=2)
    valid = ok.any(axis=1)
    lo = np.where(ok,pts[:,:,2],np.inf).min(axis=1)
    hi = np.where(ok,pts[:,:,2],-np.inf).max(axis=1)
    return np.where(valid[:,None],np.column_stack((lo,hi)),0.),valid


def widths(bounds,kind):
    require(bounds.shape==(len(kind),2) and np.all((kind==0)|(kind==1)))
    half = .0005*np.array(span.PROFILES)[:,kind].T
    return np.maximum(0.,np.minimum(bounds[:,1:],half)-np.maximum(bounds[:,:1],-half))


def fingers(m,profile):
    ids = span.shapes(m)
    reduced = copy(m)
    require(not np.shares_memory(m.geom_size,reduced.geom_size))
    for g,(side,part,_) in ids.items():
        if side[0]=="a":
            axis = 1 if part=="nose" else 2
            h = profile[int(part!="pad")]*.0005
            require(h <= m.geom_size[g,axis]+1.e-15)
            if profile!=span.PROFILES[0]:
                reduced.geom_size[g,axis] = h
    require(np.all(reduced.geom_size<=m.geom_size) and
            np.array_equal(m.body_mass,reduced.body_mass) and
            np.array_equal(m.geom_aabb,reduced.geom_aabb))
    return reduced,ids


def native(model,poses,index,profile,original):
    """Hold all joint coordinates fixed. Only the smaller primitives change."""
    m,hand = fingers(model,profile)
    item = int(m.jnt_bodyid[m.joint("object").id])
    article = set(np.flatnonzero(m.body_weldid[m.geom_bodyid]==m.body_weldid[item]).tolist())
    box = int(mj.mjtGeom.mjGEOM_BOX)
    state = mj.MjData(m)
    active = np.zeros((len(poses),2,3),bool)
    records = {}
    matches = positive = 0
    for i,q in enumerate(poses):
        state.qpos[:] = q
        mj.mj_fwdPosition(m,state)
        require(not state.warning.number.any() and np.array_equal(q,state.qpos))
        for contact in state.contact:
            a,b = map(int,contact.geom)
            if b in hand:
                a,b = b,a
            if a not in hand or b not in article or contact.efc_address<0 or contact.exclude:
                continue
            side,part,_ = hand[a]
            require(side in ("al","ar") and np.isfinite(contact.dist))
            jaw,k = ("al","ar").index(side),span.PARTS.index(part)
            if profile==span.PROFILES[0]:
                point = original[matches]
                z = float((contact.pos-state.geom_xpos[a]) @ state.geom_xmat[a].reshape(3,3)[:,2])
                require((point["tick"],point["side"],point["part"],point["article_geom"])==(i,side,part,b)
                        and point["distance_mm"]==1000.*contact.dist and point["z_mm"]==1000.*z)
            matches += 1
            if contact.dist>0.:
                positive += 1
                continue
            active[i,jaw,k] = True
            if k==2 or int(m.geom_type[b])!=box:
                continue
            key = index,i,jaw,k,b
            if key not in records:
                inv = state.geom_xmat[a].reshape(3,3).T
                records[key] = (m.geom_size[a].copy(),m.geom_size[b].copy(),
                                inv@(state.geom_xpos[b]-state.geom_xpos[a]),
                                inv@state.geom_xmat[b].reshape(3,3))
    if profile==span.PROFILES[0]:
        require(matches==len(original))
    return active,records,dict(active=matches,positive=positive,box_pairs=len(records))


def changes(broad,trim):
    paired = lambda x:x.any(axis=2).all(axis=1)
    a,b = paired(broad),paired(trim)
    lost = np.flatnonzero(a&~b)
    curved = b & ~trim[:,:,:2].any(axis=2).all(axis=1)
    return dict(original=int(a.sum()),opposed=int(b.sum()),lost=int(len(lost)),gained=int((b&~a).sum()),
                first_loss=int(lost[0]) if len(lost) else None,only_round=int(curved.sum()))


def summary(width,data):
    """Count each physical frame once. A missing planar contact contributes zero span."""
    cases = data["opposed"]
    keys = data["keys"]
    diff = (width>EPS) != data["native"]
    report = []
    for j,name in enumerate(LABELS):
        best = np.zeros((len(cases),2))
        at = np.full((int(cases[:,0].max()+1),4000),-1,dtype=int)
        at[cases[:,0],cases[:,1]] = np.arange(len(cases))
        idx = at[keys[:,0],keys[:,1]]
        used = idx>=0
        np.maximum.at(best,(idx[used],keys[used,2]),width[used,j])
        minimum = np.min(best,axis=1)
        items = []
        for item in range(8):
            rows = np.flatnonzero(cases[:,0]==item)
            k = rows[np.argmin(minimum[rows])]
            items.append(dict(index=item,opposed=len(rows),no_box=int((minimum[rows]<=EPS).sum()),
                              least_mm=float(1000*minimum[k]),tick=int(cases[k,1]),
                              median_mm=float(1000*np.median(minimum[rows]))))
        missing = np.flatnonzero(diff[:,j] & data["native"][:,j])
        extra = np.flatnonzero(diff[:,j] & ~data["native"][:,j])
        report.append(dict(profile=name,observations=items,
                           missing=len(missing),extra=len(extra),examples=keys[np.r_[missing[:2],extra[:2]]].tolist()))
    return report


def binding():
    return {k:sha(read(ROOT/k)) for k in (["cx/"+name for name in FILES]+["hardware/cx_cost/hand_fit.py"])}


def prepare():
    source = binding()
    raw = read(ROOT/"cx/results/cxspan01_view.json")
    require(sha(raw)==BASELINE and raw==read(span.OUT/"view"/"summary.json"))
    study = json.loads(raw)
    require(len(study["rows"])==8 and all(sha(read(ROOT/k))==h for k,h in study["sources"].items()))
    OUT.mkdir(mode=0o700,exist_ok=False)
    rows,expected,sets,opposed = [],{},[set() for _ in LABELS],[]
    for i,old in enumerate(study["rows"]):
        name = old["name"]
        require(name==f"join{i}i" and old["strict"] and old["checks"]["inactive"]==0)
        path, = twin.BASE.glob(name+"-*/end.json")
        path = path.parent
        record = join_evidence.PANEL["view"].verified(path)
        require(record["guard"]["hashes"]["result.json"]==old["result"]
                and record["tape"]["sha256"]==old["tape"])
        arrays = replay.unpack(path,dict(tape=record["tape"],duration=record["values"]["seconds"]))
        with tempfile.NamedTemporaryFile(dir=OUT,suffix=".mjb") as f:
            f.write(arrays["model"].tobytes())
            f.flush()
            model = mj.MjModel.from_binary_path(f.name)
        pts = read(span.OUT/"view"/(name+".json"))
        require(sha(pts)==old["points_sha256"])
        original = json.loads(pts)
        profiles = {}
        for j,profile in enumerate(span.PROFILES):
            hit,records,info = native(model,arrays["qpos"],i,profile,original)
            if not j:
                reference = hit
                expected.update(records)
                ids = np.flatnonzero(reference.any(axis=2).all(axis=1))
                require(len(ids)==old["span"]["profiles"]["104/64"]["opposed"])
                opposed.extend((i,k) for k in ids)
            sets[j].update(records)
            profiles[LABELS[j]] = dict(info,**changes(reference,hit))
        rows.append(dict(name=name,frames=old["frames"],profiles=profiles))
        print(name,[p["lost"] for p in profiles.values()],flush=True)
    keys = sorted(expected)
    a,b,t,r = [np.array(v) for v in zip(*(expected[k] for k in keys),strict=True)]
    presence = np.array([[k in s for s in sets] for k in keys],bool)
    data = dict(keys=np.asarray(keys,np.int32),a=a,b=b,t=t,r=r,native=presence,opposed=np.array(opposed,np.int32))
    endpoint,valid = zip(*(planes(*(v[i:i+128] for v in (a,b,t,r))) for i in range(0,len(a),128)),strict=True)
    data.update(span=np.concatenate(endpoint),valid=np.concatenate(valid))
    data["width"] = widths(data["span"],data["keys"][:,3])
    added = [sorted(s-sets[0]) for s in sets]
    require(len(opposed)==1035 and sum(x["frames"] for x in rows)==2921 and source==binding())
    path = OUT/"patch.npz"
    with path.open("xb") as f:
        np.savez(f,**data)
    evidence = dict(batch=OUT.name,source=source,sha256=sha(read(path)),previous=BASELINE,
                    count=len(keys),additional_box_keys=added,rows=rows,valid=int(data["valid"].sum()),
                    summaries=summary(data["width"],data),steps=0)
    save(OUT/"reference.json",evidence)


def reference():
    src,path = read(OUT/"reference.json"),read(OUT/"patch.npz")
    meta = json.loads(src)
    require(meta["previous"]==BASELINE==sha(read(ROOT/"cx/results/cxspan01_view.json"))
            and meta["source"]==binding() and meta["sha256"]==sha(path))
    import io
    with np.load(io.BytesIO(path),allow_pickle=False) as z:
        data = dict(z)
    n = meta["count"]
    require(0<n<=10000 and data["keys"].shape==(n,5) and data["keys"].dtype==np.int32
            and all(v.dtype==np.float64 and v.shape==(n,3) and np.isfinite(v).all() for v in
                    (data["a"],data["b"],data["t"])) and min(data["a"].min(),data["b"].min())>0.
            and data["r"].dtype==np.float64 and data["r"].shape==(n,3,3)
            and np.max(np.abs(data["r"] @ data["r"].swapaxes(1,2)-np.eye(3)))<1.e-12
            and np.array_equal(widths(data["span"],data["keys"][:,3]),data["width"])
            and data["valid"].sum()==meta["valid"] and summary(data["width"],data)==meta["summaries"])
    return data,meta,sha(src)


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
            os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv"
            and mj.__version__=="3.3.7")
    if args==["prepare"]:
        cool.MODULES += ("cx.contact_patch",)
        sys.argv[1:] = ["--light","cx.contact_patch","prepare","checked"]
        cool.main()
    else:
        require(args==["prepare","checked"])
        prepare()
        x,info,digest = reference()
        print(info["count"],info["valid"],digest)
