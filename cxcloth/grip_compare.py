"""Re-read all 10 rigid and soft Grip sequences without advancing the simulation."""
import csv
from io import StringIO
import json
import os

import numpy as np

from .pile_table import design, digest, FOLDER, validate

CELLS = tuple(k+str(r) for r in (2,8) for k in ("nodes","stagger","aim","deep","both"))


def paired_loads(pair):
    """All offsets of the inherited 24-sample acquisition test. Never change its score."""
    if pair.shape!=(480,) or not np.isfinite(pair).all() or pair.min()<0.:
        raise ValueError("Need the entire closing window")
    acquired = (pair.reshape(24,20)>=.05).sum(axis=0)
    return dict(min_acquisition_N=float(pair.min()),max_acquisition_N=float(pair.max()),
                sampled=int(acquired[0]),worst_offset=int(acquired.min()),best_offset=int(acquired.max()),
                passes=int(np.sum(acquired>=22)),over_threshold=int(np.sum(acquired)))


def inspect(name):
    from .coupled_frames import scene, verify
    from .coupled_log import read_block
    from .coupled_audit import FIRST, LAST, check_closure, check_motion, check_observation

    trace = scene(name,"grip")
    checked = verify(trace)
    report = trace.record
    history, rows = [], []
    start, link = FIRST,report["root_sha256"]
    for i,stop in enumerate(range(37601,LAST+2,200)):
        meta, block, link = read_block(trace.folder/f"block-{i:04d}.npz",link,start,stop)
        validate(block["clock"].tolist()==[60*(stop-FIRST)],"Different shell clock")
        history.append(block["journal"])
        rows.extend(meta["observations"])
        start = stop
    validate(start==LAST+1 and link==checked["chain_sha256"]
             and report["terminal_rigid_sha256"]==meta["rigid_sha256"],"Different terminal state")
    q = np.concatenate(history)
    for row in rows:
        check_observation(row,row["tick"],q[row["tick"]-FIRST])
    check_motion(rows,report["probe"])
    hit = check_closure(q,meta["task"]["acquisition"],report["grip"])
    closing = paired_loads(q[-481:-1,:,2,0].min(axis=1))
    validate(hit==closing["sampled"],"Mismatch in measured acquisition")
    return dict(**checked,acquisition=closing)


def table(proof):
    validate([r["cell"] for r in proof]==list(CELLS),"Incomplete or repeated configurations")
    items = []
    original, machines = None, {}
    for row in proof:
        name = row["cell"]
        rule,aim,extra = design(name)
        path = FOLDER/("cxcloth09_"+name+"_grip.json")
        raw = path.read_bytes()
        r = json.loads(raw)
        c,p,g,a = r["cell"],r["progress"],r["grip"],row["acquisition"]
        validate(row["report_sha256"]==digest(raw) and row["stage"]==r["phase"]=="grip"
                 and row["frames"]==296 and row["fps"]==25 and row["matching_scores"]
                 and p["chain_sha256"]==row["chain_sha256"]
                 and p["reactions_sha256"]==row["reactions_sha256"]
                 and p["margin_mm"]>0 and r["clock"]==580920 and p["blocks"]==49
                 and p["begin"]==37519 and p["end"]==47201, "Different stage or clock")
        validate(c["inputs"]==dict(end=int(name[-1]),rule=rule,aim_mm=aim,deeper_mm=extra)
                 and c["cell"]==name and not c["reference_faults"] and r["archive_control_ok"]
                 and (rule!="nodes" or r["archive"]["exact"]), "Unmatched control")
        original = original or r["source"]
        same_end = tuple(c[k] for k in ("reference","shard_sha256","assets_sha256","mesh_sha256","room_sha256"))
        validate(original==r["source"] and machines.setdefault(name[-1],same_end)==same_end,
                 "Unmatched inputs")
        validate(a["over_threshold"]==g["acquisition_50mN"] and a["sampled"]/24==g["bite"]
                 and g["carry_eligible"]==(a["sampled"]>=22)
                 and 0<=a["worst_offset"]<=a["sampled"]<=a["best_offset"]<=24
                 and a["min_acquisition_N"]<=a["max_acquisition_N"],"Acquisition mismatch")
        impulses = g["preimpact"]
        items.append(dict(cell=name,rule=rule,aim_mm=aim,extra_mm=extra,
                          missing_in=impulses["dropouts"][0],missing_out=impulses["dropouts"][1],
                          integral_in_mNs=impulses["normal_mNs"][0],integral_out_mNs=impulses["normal_mNs"][1],
                          **a,paired_6400=g["bilateral_50mN"],peak_lower_N=g["lower_peak_N"],
                          lower_lift_mm=r["lower_lift_mm"],lower_drag_mm=r["lower_drag_mm"],
                          coverage_margin_mm=p["margin_mm"],events=" ".join(sorted(r["monitor_events"])),
                          priority=int(g["carry_eligible"] and not r["monitor_events"])))
    stream = StringIO()
    writer = csv.DictWriter(stream,fieldnames=list(items[0]),lineterminator="\n")
    writer.writeheader()
    writer.writerows(items)
    return stream.getvalue()


if __name__=="__main__":
    if os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Use cx.cool under the modern optical runtime")
    proof = [inspect(k) for k in CELLS]
    table(proof)
    print(json.dumps(proof,sort_keys=True,indent=2,allow_nan=False))
