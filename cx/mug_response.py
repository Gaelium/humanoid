"""Explain disputed 5 ms responses on the two saved mug motions, without integrating."""
import json
import os
from pathlib import Path
import sys

from .co_report import read
from .co_run import require
from .reference import ROOT, sha

# Immutable readbacks of the existing native controls and CUDA graphs.
RECORDS = {
    "both": ("52a83109e75abba5694326f47cd21e185bb97adb4e15f06a87aba627628076c0",
             "warp-c3be38f95c5c43d09396e7d4f1207973"),
    "item": ("4b5c6f28feb72efbe3d46539273d54f813c6b197bae02d825c9dc371f0218fc1",
             "warp-bc34cd9b32194d88b4e17a1399feabc7"),
}


def component(a, b):
    """Use the original five limits, including both parked pads. First argument is current."""
    import numpy as np
    from . import mug_descent, plate_batch, rigid
    require(a.shape == b.shape == (25,) and np.isfinite([a,b]).all())
    diff = plate_batch.limits(a[None,:],b[None,:])["peaks"]
    delta = a-b
    pad = .5*(delta[7:10]+delta[10:13])
    z0,z1 = mug_descent.heights(np.stack([a,b]))
    return dict(over=[k for k,x in diff.items() if x>rigid.LIMITS[k]],
                ratio={k:float(x/rigid.LIMITS[k]) for k,x in diff.items()},
                article_z_mm=float(1000.*delta[2]),pad_z_mm=float(1000.*pad[2]),
                relative_z_mm=float(1000.*(pad[2]-delta[2])),mug_axial_mm=float(z0-z1))


def jaw_reader(m):
    """Re-evaluate the stored poses on one common 3.3.7 geometry. Never infer applied force."""
    import mujoco as mj
    import numpy as np
    from robot.pad_shape import aliases
    d = mj.MjData(m)
    pads = {m.geom("a"+k+"pad").id:k for k in "lr"}
    linked = aliases(m)
    mug = set(np.flatnonzero(m.body_rootid[m.geom_bodyid]==m.body("article").id))
    require(len(pads)==2 and mug and not mug.intersection(pads))
    def active(q):
        mj.mj_resetData(m,d)
        d.qpos[:] = q
        mj.mj_fwdPosition(m,d)
        require(not d.warning.number.any() and np.array_equal(q,d.qpos))
        result = set()
        for c in d.contact:
            if c.efc_address < 0 or c.exclude:
                continue
            for i,j in (c.geom,c.geom[::-1]):
                if i in mug and linked.get(j,j) in pads:
                    result.add(pads[linked.get(j,j)])
        return "".join(sorted(result))
    return active


def inspect(cell):
    import mujoco as mj
    import numpy as np
    from . import mug_descent, thermal_epoch
    digest,key = RECORDS[cell]
    record = read(ROOT/("cx/results/cxrigid11_"+cell+".json"))
    require(mj.__version__=="3.3.7" and sha(record)==digest)
    verified = json.loads(record)
    work = verified["work"]
    folder = thermal_epoch.BASE/key
    proof = read(folder/"result.json")
    require(verified["verified"] and sha(proof)==verified["result"] and json.loads(proof)["work"]==work)
    tag = "descent"+cell
    (m,x,now,late,meta),phase = mug_descent.inputs(tag)
    require(meta==work["input"] and work["adopted"] is False)
    active = jaw_reader(m)
    views = {}
    for name,signature in work["cpu_refs"].items():
        base = mug_descent.OUT/tag
        raw = read(base/(name+".json"))
        path = base/(name+".npz")
        require(sha(raw)==signature and json.loads(raw)["input"]==meta and
                sha(read(path))==json.loads(raw)["sha256"])
        with np.load(path,allow_pickle=False) as z:
            require(np.array_equal(z["now"],now) and np.array_equal(z["late"],late))
            views[name] = z["features"],z["pos"],z["counts"]
    path = folder/"predictions.npz"
    require(sha(read(path))==work["sha256"])
    with np.load(path,allow_pickle=False) as z:
        views["device"] = z["device"],z["q"].astype(float),z["counts"]
    require(set(views)=={"native","host","device"})
    score = work["comparison"]
    rows = []
    for i in score["violations"]:
        a,b = now[i],late[i-1]
        require(np.array_equal(x["qpos"][a],x["qpos"][b]))
        row = dict(frame=i,phase=str(phase[i]),initial=active(x["qpos"][a]),
                   missed=i in score["descent"]["missed"],endpoint=i in score["pair_endpoint_failures"])
        for name,(features,q,counts) in views.items():
            parts = component(features[a],features[b])
            require(bool(parts["over"])==(i in score["response"][name]))
            path_counts = counts[:,[a,b],1:]
            row[name] = dict(**parts,current=active(q[a]),previous=active(q[b]),
                             moving_range=[int(path_counts[:,:,0].min()),int(path_counts[:,:,0].max())],
                             fixed_peak=int(path_counts[:,:,1].max()))
        rows.append(row)
    return dict(record=digest,disputes=rows)


if __name__=="__main__":
    from . import cool
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
            os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv")
    if not sys.argv[1:]:
        cool.MODULES += ("cx.mug_response",)
        sys.argv[1:] = ["--light","cx.mug_response","read"]
        cool.main()
    else:
        require(sys.argv[1:]==["read"])
        print(json.dumps(dict(dynamics_steps=0,source=sha(read(ROOT/"cx/mug_response.py")),
                              rows={c:inspect(c) for c in RECORDS}),allow_nan=False,sort_keys=True))
