"""G9 lag sensitivity. Identical inputs and independent comparisons on the two native engines."""
import json
import os
from pathlib import Path
import sys
import time

import mujoco as mj
import numpy as np

from . import mug_prediction as mug, plate_batch as batch, plate_contact, rigid, watch_pulse
from .co_report import read
from .co_run import JOBS,require
from .feed import save
from .reference import ROOT,sha

OUT = JOBS/"cxrigid07"
TAKE = "joinwatch0i-04ab4975b7764aac86f3ade803bed2fc"
RESULT = "4615224c1471fff29f674b64e9f0971b14bd55569ebcc0a31ad81f67e9a4746d"
TAPE = "608e09d5fd487cb9ea374a3375e8c8a5098dc22dfbdcc83728219f025bc0aee2"
FILES = ("DELAY.md","delay.py","delay_warp.py","mug_prediction.py","plate_batch.py","plate_contact.py",
         "plate_warp.py","rigid.py","rigid_warp.py","watch_pulse.py","replay.py","join_recovery.py")


def setup(folder,row):
    """Check the original monitor, construct the same model and export only its XML."""
    from . import combine,frozen,join_recovery,join_watch_read
    require(mj.__version__ == "3.3.7")
    verified = join_watch_read.verified(folder)
    require(all(verified[k] == v for k,v in row.items()) and frozen.activate() == row["source"]["subset"])
    from fable import hardware,recover,world
    case,scene = join_recovery.request(recover,0,"i")
    mapped = dict(scene)
    mapped.setdefault("neighbors",[])
    identity = combine.inspect(case,mapped)[0]
    require(all(row["binding"][k] == v for k,v in identity.items()))
    xml = hardware.build(world.settings(case,mapped),world.stub_plan())[3].encode()
    require(sha(xml) == identity["assets"] and combine.robot(xml.decode()) == identity["machine"])
    path = OUT/"fixture.xml"
    if not path.exists():
        with path.open("xb") as out:
            out.write(xml)
    require(read(path) == xml)


def aliases(states,now,late):
    """Find distinct double precision command pairs which would collapse in single precision."""
    ctrl = states["ctrl"]
    a,b = ctrl[now[1:]],ctrl[late]
    require(len(a) == len(b) > 0 and np.isfinite(a).all() and np.isfinite(b).all())
    same = (a.astype(np.float32) == b.astype(np.float32)).all(axis=1)
    return np.any(a != b,axis=1) & same


def inputs(export=False):
    from . import replay
    p = JOBS/"cxtwin01"/TAKE
    raw = read(p/"result.json")
    row = json.loads(raw)
    require(sha(raw) == RESULT == json.loads(read(p/"end.json"))["files"]["result.json"]
            and row["tape"]["sha256"] == TAPE and row["name"] == "joinwatch0i"
            and row["tape"]["frames"] == 457 and row["case"] == ["cup","late"]
            and row["pre_motion"] == ["moved"] and row["values"]["strict"]
            and row["values"]["attempts"] == 1 and not row["human_interventions"])
    stream = replay.unpack(p,dict(tape=row["tape"],duration=row["values"]["sim_s"]))
    if export:
        setup(p,row)
    raw = read(OUT/"fixture.xml")
    require(sha(raw) == row["binding"]["assets"])
    m = mj.MjModel.from_xml_string(raw.decode())
    inventory = watch_pulse.model_ok(m)
    j = m.joint("object")
    require(m.body("article").id == int(j.bodyid[0]) and j.type[0] == mj.mjtJoint.mjJNT_FREE
            and m.opt.iterations == 35 and m.opt.impratio == 8. and m.opt.tolerance == 1.e-9)
    states,now,late = mug.pair_states(stream)
    n = len(states["ctrl"])
    require(457 <= n <= 913 and len(now) == 457 and len(late) == 456
            and all(states[k].shape == (n,w) for k,w in zip(batch.FIELDS,(m.nq,m.nv,m.nu),strict=True)))
    # Confirm all velocities and positions are identical within their command pair.
    for k in ("qpos","qvel"):
        require(np.array_equal(states[k][now[1:]],states[k][late]))
    fp32 = np.ascontiguousarray(np.column_stack([states[k] for k in batch.FIELDS]).astype(np.float32))
    require(np.isfinite(fp32).all())
    meta = dict(asset=sha(raw),tape=TAPE,source=RESULT,machine=row["binding"]["machine"],slots=913,
                worlds=n,worlds_fp32=len(set(r.tobytes() for r in fp32)),inventory=inventory,
                phase_sha256=sha(stream["phase"].tobytes()),mapping=sha(now.tobytes()+late.tobytes()),
                data={k:sha(v.tobytes()) for k,v in states.items()},
                aliases=(np.flatnonzero(aliases(states,now,late))+1).tolist(),
                distinct_commands=int(np.count_nonzero(now[1:]!=late)))
    return m,states,now,late,meta


def reference(mode):
    """One independent pass. Measure the contact history in the same pass as the final state."""
    require(mj.__version__ == plate_contact.VERSIONS[mode] and OUT.resolve() == OUT)
    OUT.mkdir(mode=0o700,exist_ok=True)
    p = OUT/(mode+".npz")
    require(not p.exists() and not p.with_suffix(".json").exists())
    m,x,now,late,meta = inputs(mode == "native")
    if mode == "host":
        control("native",meta)
    obj = m.body("article").id
    bodies = m.geom_bodyid
    fixed = m.body_weldid[bodies] == 0
    n = meta["worlds"]
    q,v = np.empty((n,m.nq)),np.empty((n,m.nv))
    omega = np.empty((rigid.STEPS,n,3))
    counts = np.zeros((rigid.STEPS,n,3),np.int32)
    d = mj.MjData(m)
    off = int(m.joint("object").dofadr[0])
    rows = peak = 0
    start,cpu = time.perf_counter(),time.process_time()
    for i in range(n):
        mj.mj_resetData(m,d)
        for k in batch.FIELDS:
            getattr(d,k)[:] = x[k][i]
        for s in range(rigid.STEPS):
            mj.mj_step(m,d)
            require(not d.warning.number.any() and np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all())
            omega[s,i] = d.qvel[off+3:off+6]
            rows,peak = max(rows,d.nefc),max(peak,d.ncon)
            pair = d.contact.geom
            who = bodies[pair] == obj
            present = who.any(axis=1)
            active = present & (d.contact.efc_address >= 0)
            other = np.where(who[:,0],pair[:,1],pair[:,0])
            support = int(fixed[other[active]].sum())
            counts[s,i] = [present.sum(),int(active.sum())-support,support]
        q[i],v[i] = d.qpos,d.qvel
        require(abs(d.time-.005) < 1.e-8)
    elapsed,cost = time.perf_counter()-start,time.process_time()-cpu
    y = rigid.features(m,q,v)
    require(np.isfinite(y).all() and np.array_equal(y[:,22:],omega[-1]))
    with p.open("xb") as f:
        np.savez(f,pos=q,vel=v,features=y,counts=counts,omega=omega,now=now,late=late)
    record = dict(input=meta,version=mj.__version__,sha256=sha(read(p)),steps=n*rigid.STEPS,
                  validation_s=elapsed,cpu_s=cost,peak_contacts=int(peak),peak_constraints=int(rows))
    save(p.with_suffix(".json"),record)
    print(mode,n,"distinct predictions",record["steps"],"control steps",round(elapsed,4),"s,",
          rows,"rows",peak,"contacts",flush=True)


def control(mode,meta):
    p = OUT/(mode+".npz")
    raw = read(p.with_suffix(".json"))
    r = json.loads(raw)
    n = meta["worlds"]
    require(r["input"] == meta and r["version"] == plate_contact.VERSIONS[mode] and
            r["steps"] == n*rigid.STEPS and r["sha256"] == sha(read(p)))
    with np.load(p,allow_pickle=False) as f:
        require(sha(f["now"].tobytes()+f["late"].tobytes()) == meta["mapping"])
        data = {k:f[k] for k in ("counts","omega","features")}
    require(data["counts"].shape == data["omega"].shape == (rigid.STEPS,n,3)
            and data["features"].shape == (n,25) and np.array_equal(data["features"][:,22:],data["omega"][-1])
            and np.isfinite(data["omega"]).all() and np.min(data["counts"]) >= 0)
    return data,sha(raw)


def responses(y,now,late):
    """Reference definition using the original endpoint test and 1-based frame numbers."""
    return {1+j for j in batch.limits(y[now[1:]],y[late])["failures"]}


def classify_pairs(views,now,late,device,decision):
    """Account for every endpoint disagreement on either member, even if the label still agrees."""
    require(set(views) == {"native","host","gpu"} and len(now) == len(late)+1
            and decision.shape == (len(late),3) and np.isfinite(decision).all())
    require(all(np.array_equal(v["features"][:,22:],v["omega"][-1]) for v in views.values()),
            "Endpoint angular velocity is inconsistent with substep history")
    outputs = {k:responses(v["features"],now,late) for k,v in views.items()}
    outputs["device"] = {1+i for i in np.flatnonzero(decision[:,0]).tolist()}
    common = set.intersection(*outputs.values())
    any_change = set.union(*outputs.values())
    failed = set()
    contrasts = {}
    for a,b in (("native","host"),("native","gpu"),("host","gpu"),("gpu","device"),
                ("native","device"),("host","device")):
        x,z = views[a]["features"],device if b == "device" else views[b]["features"]
        detail = batch.limits(x,z)
        failed.update(detail["failures"])
        if b != "device":
            u,v = views[a],views[b]
            bad_counts = np.any(u["counts"] != v["counts"],axis=2)
            errors = np.linalg.norm(u["omega"]-v["omega"],axis=2)
            detail["count_changes"] = int(bad_counts.any(axis=0).sum())
            disputed = np.array(detail["failures"],dtype=int)
            detail["failed_with_count_change"] = int(bad_counts[:,disputed].any(axis=0).sum())
            detail["angular_trajectory_peak_rad_s"] = float(errors.max())
            detail["disjoint_angular_limits"] = int(np.sum(errors[-1] > 2.*rigid.LIMITS["angular_rad_s"]))
            detail["first_count_mismatch"] = first_true(np.any(bad_counts[:,disputed],axis=1))
            detail["first_angular_over_limit"] = first_true(np.any(errors[:,disputed] > .1,axis=1))
        contrasts[a+"_"+b] = detail
    require(responses(device,now,late) == outputs["device"]
            and (decision[:,0] == (decision[:,1]>1.)).all()
            and np.isin(decision[:,2],[0.,1.,2.,3.,4.,5.,6.,7.]).all())
    pairs = set(range(1,len(now)))
    affected = {j for j in pairs if int(now[j]) in failed or int(late[j-1]) in failed}
    label = any_change-common
    bad = affected|label
    routing = {}
    for tag,mask in (("transition",1),("support",3),("review",7)):
        refer = set(1+i for i in np.flatnonzero(decision[:,2].astype(np.int32)&mask).tolist())
        retained = pairs-refer
        routing[tag] = dict(kept=len(retained),referred=len(refer),missed=sorted(bad-refer),
                            changed_retained=len(common & retained),changed_all=len(common),
                            extra=len(refer-bad),retained_unchanged=len(retained-any_change))
    return dict(contrasts=contrasts,response={k:sorted(a) for k,a in outputs.items()},
                pair_endpoint_failures=sorted(affected),response_mismatches=sorted(label),
                violations=sorted(bad),failed_worlds=sorted(failed),routing=routing,
                within_all=not bool(failed or label))


def first_true(mask):
    ii = np.flatnonzero(mask)
    return int(ii[0]+1) if len(ii) else None


def review_masks(counts,ratios,collapsed,now,late):
    """Recompute all device referrals directly from the recorded substep contact counts."""
    moving,fixed = counts[:,:,1],counts[:,:,2]
    changes = ((moving>0)&(fixed>0) | (moving != moving[0]) | (fixed != fixed[0])).any(axis=0)
    flags = changes.astype(np.int32)+2*(fixed>0).any(axis=0)
    masks = flags[now[1:]]|flags[late]
    return masks+4*(((ratios>=.9)&(ratios<=1.1))|collapsed)


def ratios(features,now,late):
    """Check the device norms independently, with no rounding before the comparison."""
    require(np.isfinite(features).all() and features.shape[1] == 25)
    a,b = features[now[1:]],features[late]
    q1,q2 = a[:,3:7],b[:,3:7]
    def mag(z):
        return np.linalg.norm(z,axis=-1)
    dot = np.abs((q1*q2).sum(axis=1))/(mag(q1)*mag(q2))
    rot = 2.*np.degrees(np.arccos(np.clip(dot,0.,1.)))
    d = a-b
    parts = [1000.*mag(d[:,:3]),rot,1000.*mag(d[:,7:19].reshape(-1,4,3)).max(axis=1),
             mag(d[:,19:22]),mag(d[:,22:25])]
    names = ["plate_mm","angle_deg","pad_mm","linear_m_s","angular_rad_s"]
    return np.max([v/rigid.LIMITS[key] for key,v in zip(names,parts,strict=True)],axis=0)


def compare(m,x,now,late,meta,history):
    require(history["counts"].shape == history["omega"].shape == (rigid.STEPS,meta["worlds"],3)
            and history["device"].shape == (meta["worlds"],25)
            and history["decisions"].shape == (len(late),3)
            and np.min(history["counts"]) >= 0 and np.isfinite(history["omega"]).all())
    views,digests = {},{}
    for key in plate_contact.VERSIONS:
        views[key],digests[key] = control(key,meta)
    y = rigid.features(m,history["q"].astype(float),history["v"].astype(float))
    require(np.array_equal(y[:,22:],history["omega"][-1]))
    views["gpu"] = dict(features=y,omega=history["omega"],counts=history["counts"])
    device,decision = history["device"],history["decisions"]
    rho = ratios(device,now,late)
    # Double-precision acos near unity can differ by a few microdegrees.
    require(np.max(np.abs(rho-decision[:,1])) < 2.e-5 and
            np.array_equal(review_masks(history["counts"],rho,aliases(x,now,late),now,late),decision[:,2]),
            "Inconsistent on-device command or contact checks")
    result = classify_pairs(views,now,late,device,decision)
    return result,digests


def readback(key):
    from . import gpu_usage,thermal_epoch
    from . import warp_run
    folder = thermal_epoch.BASE/key
    guard = gpu_usage.measure(key)
    s,e,r = (json.loads(read(folder/(k+".json"))) for k in ("start","end","result"))
    w = r["work"]
    m,x,now,late,meta = inputs()
    require(w["batch"] == OUT.name and s["task"] == r["task"] == "lag"
            and w["input"] == meta and w["bitwise_repeat"] and len(w["clocks"]) == rigid.REPS
            and s["files"] == warp_run.sources("lag") and e["counters"] == s["proof"]["counters"]
            and guard["steps"] == w["steps"] == meta["worlds"]*rigid.STEPS*rigid.REPS
            and w["scratch_bytes"] <= w["reserved_bytes"] == 1984*2**20)
    path = folder/"predictions.npz"
    require(w["sha256"] == sha(read(path)))
    with np.load(path,allow_pickle=False) as z:
        data = dict(z)
    hashes = {k:sha(v.tobytes()) for k,v in data.items()}
    require(all(t["hashes"] == hashes and 0 < t["constraints"] <= 144 and
                t["contacts"] > 0 and t["elapsed_s"] >= t["event_s"] > 0 and t["clock"] == rigid.STEPS
                for t in w["clocks"]))
    report,digests = compare(m,x,now,late,meta,data)
    require(report == w["comparison"] and digests == w["cpu_refs"])
    print(json.dumps(dict(result=sha(read(folder/"result.json")),verified=True,work=w,guard=guard),
                     sort_keys=True,allow_nan=False))


if __name__ == "__main__":
    from . import cool
    import re
    args = sys.argv[1:]
    action = args[-1]
    verify = re.fullmatch("warp-[a-f0-9]{32}",action) is not None
    require((action in plate_contact.VERSIONS or verify) and os.sched_getaffinity(0) == {28}
            and os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if action == "native" else ".local/gpu"))
    if len(args) == 1:
        cool.MODULES += ("cx.delay",)
        sys.argv[1:] = ["--light","cx.delay","checked",action]
        cool.main()
    else:
        require(args == ["checked",action])
        if verify:
            readback(action)
        else:
            reference(action)
