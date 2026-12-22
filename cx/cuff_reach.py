"""One fixed, deeper inboard pickup on the two existing development piles."""
from argparse import Namespace
from contextlib import contextmanager, ExitStack
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

from . import cuff_lift as lift
from .co_report import read
from .co_run import require
from .feed import save
from .reference import ROOT, sha

BATCH = "cxcloth17"
BASE = ROOT/".local/cxcloth"/BATCH
PARENTS = {"reachlong":"long1","reachshort":"short1"}
ORDER = [(s,c) for s in ("grip","full") for c in PARENTS]
FILES = ("cuff_reach.py","CUFF_REACH.md",*lift.FILES)
SETUP = BASE/"setup.json"
DATA = ROOT/"cxcloth/results"
AIM = 9.5


def motion(rows,names,yaw):
    """Translate from Extend onward in the garment frame, retaining the same pinching depth."""
    import numpy as np
    from cxcloth.moving import target_rows
    x = lift.motion(rows,names)
    y = target_rows(x,names,yaw,1.+AIM-5.5,0.)
    j = names.index("Extend")+1
    change = y-x
    expected = .004*np.array([np.cos(yaw),np.sin(yaw)])
    require(not np.any(change[:j]) and not np.any(change[:,:2]) and not np.any(change[:,4:])
            and np.max(np.abs(change[j:,2:4]-expected)) < 1.e-14)
    return y


def build(name):
    import numpy as np
    from cxcloth import transfer, coupled_setup as setup
    from robot import coupled_room, home
    from robot.home_transfer import faults
    parent = PARENTS[name]
    a = transfer.build(parent)
    transfer.approved(a,transfer.identity())
    require(a.cell == setup.Cell(2,"stagger12",5.5,.25))
    a.cell = replace(a.cell,aim_mm=AIM)
    p = a.p
    original = np.array(p.rows)
    changed = motion(original,p.names,a.stack.layers[-1]["yaw"])
    p.rows = changed.tolist()
    p.poses = changed[-1,2:].reshape(2,6).copy()
    p.finish()
    require(np.array_equal(p.path.t,original[:,0]) and p.effort == 2.3 and p.gap == .036 and
            p.path.t[p.names.index("Lift")] == 11.8 and p.path.t[p.names.index("Hold")] == 12.98)
    _,_,v,xml = coupled_room.rigid(a.z,p)
    assets = [sha(xml.encode()),a.g.hash(),a.stack.__dict__,a.config,a.arm.keys,a.arm.profile.tolist()]
    require(home.state_hash(v) == a.record["initial_sha256"] and
            setup.fingerprint(assets) == a.record["assets_sha256"])
    a.name = name
    a.record = setup.serial(dict(a.record,cell=name,parent=parent,inputs=asdict(a.cell),
        parent_xyzt_sha256=a.record["xyzt_sha256"],program=p.check,commanded_rise_mm=44.,
        reference_faults=sorted(set(faults(p))),xyzt_sha256=setup.signature(dict(x=a.x,origin=a.origin,rows=changed))))
    return a


def identity():
    from cxcloth import transfer
    return dict(batch=BATCH,base=transfer.identity(),additions={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                controls=sha(read(DATA/"cxcloth15_setup.json")),panel=sha(read(DATA/"cxcloth15_full_panel.json")),
                short=sha(read(DATA/"cxcloth16_lift44_full.json")))


def validate(proof,original):
    from cxcloth import transfer_table as table
    table.fixed(original)
    require(proof["source"]["batch"] == BATCH and proof["source"]["base"] == original["source"]
            and proof["source"]["additions"] == {k:sha(read(ROOT/"cx"/k)) for k in FILES}
            and proof["source"]["controls"] == sha(read(DATA/"cxcloth15_setup.json"))
            and proof["source"]["panel"] == sha(read(DATA/"cxcloth15_full_panel.json"))
            and proof["source"]["short"] == sha(read(DATA/"cxcloth16_lift44_full.json"))
            and set(proof["records"]) == set(proof["kernel"]) == set(PARENTS))
    for name,parent in PARENTS.items():
        r,old = proof["records"][name],original["records"][parent]
        require(r["cell"] == name and r["parent"] == parent and
                r["inputs"] == dict(end=2,rule="stagger12",aim_mm=9.5,deeper_mm=.25)
                and r["commanded_rise_mm"] == 44. and r["parent_xyzt_sha256"] == old["xyzt_sha256"]
                and r["xyzt_sha256"] != old["xyzt_sha256"] and
                all(r[k] == v for k,v in old.items() if k not in
                    {"cell","inputs","program","reference_faults","xyzt_sha256"})
                and original["kernel"][parent]["cell"] == parent and proof["kernel"][name]["separated"]
                and proof["kernel"][name] == dict(original["kernel"][parent],cell=name))


def approved(a,source):
    proof = lift.load(SETUP)
    validate(proof,lift.load(DATA/"cxcloth15_setup.json"))
    require(source == proof["source"] and a.record == proof["records"][a.name]
            and a.record["program"]["feasible"] and not a.record["reference_faults"])


@contextmanager
def configured():
    from cxcloth import transfer, coupled_setup as setup, coupled_frames as frames, coupled_study as worker
    require(not set(PARENTS).intersection(setup.CELLS))
    with ExitStack() as stack:
        stack.enter_context(patch.dict(setup.CELLS,{k:setup.Cell(2,"stagger12",AIM,.25) for k in PARENTS}))
        for module in (worker,frames):
            stack.enter_context(patch.object(module,"BASE",BASE))
            stack.enter_context(patch.object(module,"stack_identity",identity))
            stack.enter_context(patch.object(module,"build",build))
        stack.enter_context(patch.object(worker,"prerequisite",approved))
        stack.enter_context(patch.object(transfer,"BASE",BASE))
        yield


def prepare():
    from cxcloth import coupled_setup as setup, coupled_study as worker, kernel_control
    require(BASE.resolve() == BASE and not BASE.exists())
    cache = BASE.parent/"warp-cpu"
    require(cache.resolve() == cache and cache.is_dir())
    os.environ["WARP_CACHE_PATH"] = str(cache)
    import warp as wp
    wp.config.quiet = True
    wp.init()
    with wp.ScopedDevice("cpu"):
        require(not wp.get_device().is_cuda)
        pair = [build(k) for k in PARENTS]
        source = identity()
        proof = setup.serial(dict(source=source,records={a.name:a.record for a in pair},
                                  kernel={a.name:kernel_control.measure(a,wp) for a in pair}))
    BASE.mkdir(mode=0o700)
    save(SETUP,proof)
    validate(proof,lift.load(DATA/"cxcloth15_setup.json"))
    with configured():
        for a in pair:
            r = a.record
            print(a.name,r["program"],r["reference_faults"],flush=True)
            if r["reference_faults"] or not r["program"]["feasible"]:
                continue
            approved(a,source)
            _,_,hashes = worker.journal(ROOT/".local/progress",a.row)
            reg = dict(source=source,cell=r,journal=hashes,frame_rate=25,block_ticks=worker.BLOCK)
            worker.register(BASE/a.name,reg,Namespace(resume=False))


def check(name,stage,raw,view,jobs,original):
    """Reuse the original reader in the additional experiment's namespace."""
    from cxcloth import transfer_table as table
    require((stage,name) in ORDER)
    proof = lift.load(SETUP)
    validate(proof,original)
    with patch.object(table,"BATCH",BATCH):
        score = table.check(proof,name,stage,raw,view,jobs)
    r = json.loads(raw)
    require(r["cell"]["program"]["feasible"] and r["outcome"] in
            (("diagnostic",) if stage == "grip" else ("pass","fail")))
    if stage == "full":
        prefix = read(BASE/name/"grip.json")
        g = json.loads(prefix)
        c = view["carry"]
        require(all(g[k] == r[k] for k in ("root_sha256","source","cell","journal","grip","probe"))
                and c["cell"] == name and c["batch"] == BATCH and c["stage"] == stage
                and c["full_sha256"] == score["sha256"] and c["grip_sha256"] == sha(prefix)
                and c["reader_sha256"] == sha(read(ROOT/"cxcloth/carry.py"))
                and c["chain_sha256"] == view["chain_sha256"] and c["exchanges"] == 34201
                and c["hold_samples"] == 70 and c["hold_mesh_checks"] == 7
                and c["carry"]["exchanges"] == 6120 and c["hold"]["exchanges"] == 1400
                and not c["archive_exact"] and not c["nominal_same_geometry"] and c["events"] == r["events"]
                and c["outcome"] == r["outcome"] and (not c["events"]) == (r["outcome"] == "pass"))
    return score


def admit(name,stage):
    """Do not issue a second start or accept an unchecked grip to seed new dynamics."""
    from . import garment_load
    require((stage,name) in ORDER and sha(read(ROOT/"cx/results/cxdual01_weave.json")) == garment_load.PAIR)
    proof,original = lift.load(SETUP),lift.load(DATA/"cxcloth15_setup.json")
    validate(proof,original)
    position = ORDER.index((stage,name))
    prior = {}
    for i,(s,k) in enumerate(ORDER):
        path = BASE/k
        require(path.resolve() == path and path.is_dir() and not any((path/p).exists() for p in
                ("failed.json","profile.json")))
        reg = lift.load(path/"registration.json")["registration"]
        require(reg["source"] == proof["source"] and reg["cell"] == proof["records"][k])
        end = path/(s+".json")
        headers = [p for p in path.glob("*.start.json") if lift.load(p)["through"] == s]
        if i < position:
            label = BATCH+"_"+k+"_"+s
            raw = read(end)
            require(len(headers) == 1 and raw == read(DATA/(label+".json")))
            jobs = lift.load(DATA/(label+"_jobs.json"))
            view = lift.load(DATA/(label+"_audit.json"))
            require(len(jobs) == 1 and jobs[0]["start_sha256"] == sha(read(headers[0]))
                    and jobs[0]["schedule"]["registration"] == "cxthermal22")
            prior[label] = check(k,s,raw,view,jobs,original)["sha256"]
        else:
            require(not headers and not end.exists())
    path = BASE/name
    count = 49 if stage == "full" else 0
    require(sorted(p.name for p in path.glob("block-*.npz")) == [f"block-{j:04d}.npz" for j in range(count)])
    return dict(setup=sha(read(SETUP)),registration=sha(read(path/"registration.json")),prior=prior)


def execute(name,stage):
    from cxcloth import coupled_study as worker
    from .cuda_wait import configure
    from .waitbench import score
    proof = lift.load(ROOT/"cx/results/cxwait02.json")
    require(score(proof["processes"]) == proof["summary"] and proof["summary"]["retain"])
    worker.require_guard()
    configure("block")
    if stage == "full":
        view = audit(name,"grip")
        require(view == lift.load(DATA/(BATCH+"_"+name+"_grip_audit.json")))
    with configured():
        worker.execute(Namespace(cell=name,through=stage,resume=True,max_blocks=None))


def audit(name,stage):
    from cxcloth import transfer
    with configured():
        report = transfer.audit(name,stage)
    report["batch"] = BATCH
    if stage == "full":
        report["carry"]["batch"] = BATCH
    return report


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if sys.argv[1:] == ["prepare"]:
        cool.MODULES += ("cx.cuff_reach",)
        sys.argv[1:] = ["--light","cx.cuff_reach","prepare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare","checked"])
        prepare()
