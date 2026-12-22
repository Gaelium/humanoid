"""Can the command change explain relative descent? Saved integrated G8 states only."""
from contextlib import contextmanager
from io import BytesIO
from itertools import combinations
import json
import os
from pathlib import Path
import re
import sys
import time
from unittest.mock import patch

import mujoco as mj
import numpy as np

from . import bar_response, delay, lag_panel, mug_opening, mug_prediction, mug_return
from . import plate_batch, plate_contact, replay, rigid, thermal_epoch, watch_pulse
from .co_report import read
from .co_run import JOBS, require
from .reference import ROOT, sha

OUT = JOBS/"cxrigid11"
FILES = tuple(dict.fromkeys((*bar_response.FILES,*mug_return.FILES,"mug_hold.py","mug_opening.py",
                             "mug_descent.py","mug_descent_warp.py","MUG_DESCENT.md")))
TAGS = {"descentboth":"both","descentitem":"item"}
PHASES = ("Lift","Transfer","Place")


def gate(opening, hold):
    require(sha(hold)==mug_opening.HOLD)
    report = json.loads(opening)
    require(report["hold"]==mug_opening.HOLD and report["source"]==sha(read(ROOT/"cx/mug_opening.py"))
            and not report["additional_task_rows"] and not report["dynamics_steps"])
    actions = {}
    for case,row,ref in zip(mug_return.CELLS,report["rows"],json.loads(hold)["rows"],strict=True):
        record = row["methods"]["integrated"]
        original = ref["methods"]["integrated"]
        require(case==row["cell"]==ref["cell"] and record["tape"]==original["tape"] and
                original["notes"]["arm"]=="a" and record["all_minus_9"] is True and
                record["control_range"]==[-9.,-9.],"Investigate carry commands before forecasting")
        actions[case] = ref["action_sha256"]
    return actions


def fixture(cell, approved, path):
    from robot import home_view
    require(mj.__version__=="3.3.7" and mug_return.verify(cell)==approved)
    from fable import hardware,sight,world
    spec, = sight.requests(["mug"],[cell])
    case = sight.inherited(spec,"S")
    physical = home_view.environment(case)
    doc = hardware.build(world.settings(case,physical),world.stub_plan())[3]
    # Tire parameters belong to the original plant, not to the inferred model.
    require(sha(doc.encode())==approved["binding"]["assets"] and
            mug_return.combine.robot(doc)==approved["binding"]["machine"])
    with path.open("xb") as f:
        f.write(doc.encode())


def inputs(tag,export=False):
    require(tag in TAGS)
    cell = TAGS[tag]
    base = ROOT/"cx/results"
    opening = read(base/"cxplace03_opening.json")
    proof = read(base/("cxplace03_"+cell+".json"))
    require(sha(proof)==gate(opening,read(base/"cxplace03_hold.json"))[cell])
    record = json.loads(proof)
    parent, = (JOBS/"cxtwin01").glob("mug"+cell+"-*/end.json")
    raw = read(parent.parent/"result.json")
    require(record["guard"]["folder"]==parent.parent.name and not record["human_interventions"] and
            sha(raw)==json.loads(read(parent))["files"]["result.json"]==record["guard"]["hashes"]["result.json"]
            and all(record[k]==v for k,v in json.loads(raw).items()) and
            record["binding"]["seed"]==610420 and record["tape"]["fps"]==20)
    xml = OUT/tag/"fixture.xml"
    if export:
        fixture(cell,record,xml)
    data = read(xml)
    require(sha(data)==record["binding"]["assets"] and rigid.PADS[:2]==("alpad","arpad"))
    m = mj.MjModel.from_xml_string(data.decode())
    j = m.joint("object")
    require(m.body("article").id==int(j.bodyid[0]) and j.type[0]==mj.mjtJoint.mjJNT_FREE and
            m.opt.iterations==35 and m.opt.impratio==8. and m.opt.tolerance==1.e-9)
    z = replay.unpack(parent.parent,dict(tape=record["tape"],duration=record["values"]["seconds"]))
    x,a,b = mug_prediction.pair_states(z)
    n = len(x["ctrl"])
    require(len(a)==record["tape"]["frames"]=={"both":376,"item":404}[cell] and
            len(b)+1==len(a) and 0<n<=913 and
            all(x[k].shape==(n,w) for k,w in zip(plate_batch.FIELDS,(m.nq,m.nv,m.nu),strict=True))
            and all(np.array_equal(x[k][a[1:]],x[k][b]) for k in ("qpos","qvel")))
    meta = dict(trajectory=parent.parent.name, frames=len(a), worlds=n, source=sha(raw), review=sha(proof),
                opening=sha(opening),slots=len(a)+len(b),plant=sha(data),inventory=watch_pulse.model_ok(m),
                tape=record["tape"]["sha256"],mapping=sha(a.tobytes()+b.tobytes()),
                arrays={k:sha(v.tobytes()) for k,v in x.items()},phases=sha(z["phase"].tobytes()),
                aliases=(1+np.flatnonzero(delay.aliases(x,a,b))).tolist(),
                code={k:sha(read(ROOT/"cx"/k)) for k in FILES})
    return (m,x,a,b,meta),z["phase"]


def heights(y):
    """Project with the independent CPU rotation library. Units are mm."""
    require(y.shape==(len(y),25) and np.isfinite(y).all())
    result = np.empty(len(y))
    matrix = np.empty(9)
    for i,row in enumerate(y):
        q = row[3:7]
        n = np.linalg.norm(q)
        require(abs(n-1.)<.001)
        mj.mju_quat2Mat(matrix,q/n)
        result[i] = 1000.*np.dot((row[7:10]+row[10:13])*.5-row[:3],matrix[2::3])
    return result


def score(phase,views,device,now,late,mask,record,scores):
    require(len(phase)==len(now)==len(late)+1 and mask.shape==(len(late),3))
    measured = {k:heights(v["features"]) for k,v in views.items()}
    measured["device"] = heights(device)
    require(set(measured)=={"native","host","gpu","device"} and
            all(a.shape==(len(device),) for a in measured.values()))
    deltas = {k:h[now[1:]]-h[late] for k,h in measured.items()}
    labels = {k:np.sign(v)*(abs(v)>.25) for k,v in deltas.items()}
    z,delta = record
    require(z.shape==(len(device),) and delta.shape==(len(late),2) and
            np.isfinite(z).all() and np.isfinite(delta).all())
    error = max(abs(z-measured["device"]).max(),abs(delta[:,0]-deltas["device"]).max())
    require(error<=1.e-6 and np.array_equal(labels["device"],delta[:,1]),"Device projection disagreement")
    reviewed = (mask[:,2].astype(np.int32)&5)!=0
    mismatch = np.ptp(np.stack(list(labels.values())),axis=0)!=0
    unresolved = (delta[:,1]==0)|mismatch
    dispute = set(scores["violations"])|set((1+np.flatnonzero(mismatch)).tolist())
    missed = sorted(dispute-set((1+np.flatnonzero(reviewed)).tolist()))
    by_phase = {}
    for p in PHASES:
        selected = phase[1:]==p
        require(selected.any())
        keep = selected & ~reviewed & ~unresolved & ~np.isin(np.arange(1,len(now)),list(dispute))
        by_phase[p] = dict(pairs=int(selected.sum()),referred=int((reviewed & selected).sum()),
            positive=int((selected & (delta[:,1]>0) & ~mismatch).sum()),
            negative=int((selected & (delta[:,1]<0) & ~mismatch).sum()),
            retained_frames=(1+np.flatnonzero(keep)).tolist(),
            signed_range_mm={k:[float(v[selected].min()),float(v[selected].max())] for k,v in deltas.items()})
    return dict(projection_error_mm=float(error),direction_disputes=(1+np.flatnonzero(mismatch)).tolist(),
                max_pairwise_difference_mm={i+"_"+j:float(abs(deltas[i]-deltas[j]).max())
                                            for i,j in combinations(sorted(measured),2)},
                missed=missed,phases=by_phase,
                supports_screen=bool(not missed and scores["candidate"]["higher_coverage"] and
                                     scores["candidate"]["positive_retained"]>0 and
                                     by_phase["Place"]["retained_frames"]))


@contextmanager
def compare(tag,folder=None,*,write=False):
    original = lag_panel.score
    stages = []
    def collect(name,export=False):
        require(tag==name and not stages)
        data,phase = inputs(name,export)
        stages.append(phase)
        return data
    def evaluate(views,now,late,device,decision,collapsed):
        require(len(stages)==1 and folder is not None and folder.resolve()==folder)
        path = folder/"axial.npz"
        if write:
            from .mug_descent_warp import project
            before = time.perf_counter()
            z,delta = project(device,now,late)
            elapsed = time.perf_counter()-before
            with path.open("xb") as f:
                np.savez(f,z=z,delta=delta,elapsed_s=elapsed)
        raw = read(path)
        with np.load(BytesIO(raw),allow_pickle=False) as f:
            pair = f["z"],f["delta"]
            elapsed = float(f["elapsed_s"])
        require(0.<elapsed<1800.)
        old = original(views,now,late,device,decision,collapsed)
        old["routing_by_phase"] = bar_response.route(stages[0],now,late,decision,old)
        old["descent"] = dict(score(stages[0],views,device,now,late,decision,pair,old),
                              digest=sha(raw),projection_wall_s=elapsed)
        return old
    with patch.multiple(lag_panel,OUT=OUT,collect=collect,score=evaluate):
        yield


def run(tag,folder):
    from . import lag_warp
    with compare(tag,folder,write=True):
        return lag_warp.run(tag,folder)


if __name__=="__main__":
    from . import cool
    args = sys.argv[1:]
    tag,action = args[-2:]
    verify = re.fullmatch("warp-[0-9a-f]{32}",action) is not None
    require(tag in TAGS and (action in plate_contact.VERSIONS or verify) and os.sched_getaffinity(0)=={28}
            and os.getpriority(os.PRIO_PROCESS,0)==15 and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and Path(sys.prefix)==ROOT/(".venv" if action=="native" else ".local/gpu"))
    if len(args)==2:
        cool.MODULES += ("cx.mug_descent",)
        sys.argv[1:] = ["--light","cx.mug_descent","checked",*args]
        cool.main()
    else:
        require(args==["checked",tag,action])
        with compare(tag,thermal_epoch.BASE/action if verify else None):
            if verify:
                lag_panel.readback(tag,action)
            else:
                lag_panel.reference(tag,action)
