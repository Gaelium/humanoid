"""cxcloth19. Change the textile hand law alone on the original pair of public cuff controls."""
from argparse import Namespace
from contextlib import contextmanager, ExitStack
from copy import copy
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

from . import cuff_lift
from .co_report import read
from .co_run import require
from .feed import save
from .reference import ROOT, sha

BATCH = "cxcloth19"
BASE = ROOT/".local/cxcloth"/BATCH
DATA = cuff_lift.DATA
SETUP = BASE/"setup.json"
PARENTS = {"fricshort":"short1","softshort":"short1","wrapshort":"short1","friclong":"long1"}
ORDER = [(s,c) for s in ("grip","full") for c in PARENTS]
FILES = ("cuff_face.py","CUFF_FACE.md",*cuff_lift.FILES)
load = cuff_lift.load


def law(name):
    require(name in PARENTS)
    return dict(face_mu=.78 if name == "softshort" else .975,
                stiffness=4.e7 if name in ("softshort","wrapshort") else 5.e7)


def build(name):
    from cxcloth import transfer, coupled_setup as setup
    parent = PARENTS[name]
    a = transfer.build(parent)
    transfer.approved(a,transfer.identity())
    require(a.cell == setup.Cell(2,"stagger12",5.5,.25) and a.p.effort == 2.3 and a.p.gap == .036)
    a.name = name
    a.record = dict(a.record,cell=name,control=parent,textile_hand=law(name))
    return a


def contact(a):
    """Isolated arguments for Exchange and its probe. Never change the shared shell configuration."""
    require(a.record["cell"] == a.name and a.record["control"] == PARENTS[a.name]
            and a.record["textile_hand"] == law(a.name))
    view = copy(a)
    for key in ("c","config"):
        source = getattr(a,key)
        require(source["face_mu"] == .78 and source["stiffness"] == 5.e7
                and source["layer_mu"] == .35 and source["damping"] == .35)
        setattr(view,key,dict(source,**law(a.name)))
    return view


def exchange(a,shell):
    from cxcloth import coupled_setup as setup
    hand = setup.device_hand(contact(a),shell)
    chosen = a.record["textile_hand"]
    require(hand.mu == chosen["face_mu"] and hand.law[2] == chosen["stiffness"]
            and abs(hand.law[3]-.35) < 1.e-7 and hand.period == 60)
    return hand


def probe(a):
    from cxcloth import coupled_setup as setup
    return setup.observer(contact(a))


def saturated(a,wp):
    """On the real stencil, overfill tangential memory so every active site hits the Coulomb disk."""
    import numpy as np
    from cxcloth import coupled_setup as setup
    from cxcloth.moving import barrel_sites
    x = a.g.vertices.copy()
    n, top = len(x), len(a.sheets[-1].vertices)
    x[:-top,2],x[-top:,2] = -1.,0.
    material = np.vstack([np.tile([r,rho,2-j],(count,1))
                          for j,(count,r,rho) in enumerate(a.stack.strata)])
    shell = SimpleNamespace(dt=setup.DT/setup.SUBSTEPS, fixed=True, sheet=a.g,
                            x=wp.array(x,dtype=wp.vec3d), v=wp.zeros(n,dtype=wp.vec3),
                            faces=wp.array(a.g.triangles,dtype=wp.vec3i),
                            force=wp.zeros(n,dtype=wp.vec3l), high=wp.zeros(10,dtype=float),
                            material=wp.array(material,dtype=wp.vec3))
    hand = exchange(a,shell)
    pose = np.zeros((2,6,3))
    pose[:,1:4] = np.eye(3)
    pose[0,0] = [np.unique(x[-top:,0])[4]+.006,0.,.0309]
    pose[1,0,0] = .45
    hand.pose.assign(pose)
    seed = hand.memory.numpy().copy()
    require(not seed.any())
    seed[:,0,1] = .0003
    hand.memory.assign(seed)
    hand.before(shell,0)
    out = hand.output.numpy()
    node = shell.force.numpy().astype(float)/2**32
    memory = hand.memory.numpy()
    points = a.sensor.points(x[-top:])
    selected,normal,_ = barrel_sites(points,np.zeros_like(points),a.sensor.area,pose[0],1,probe(a).skin)
    require(len(selected) > 0 and np.max(np.abs(points[selected,1])) < .032)
    mu = law(a.name)["face_mu"]
    ratio = float(out[0,0,1]/out[0,2,0])
    np.testing.assert_allclose(out[0,2,0],normal.sum(),rtol=5.e-4,atol=5.e-6)
    np.testing.assert_allclose(out[0,0,1],mu*normal.sum(),rtol=5.e-4,atol=5.e-6)
    np.testing.assert_allclose(node.sum(axis=0),-out[0,0],rtol=0.,atol=1.e-6)
    require(not np.any(node[:-top]) and not out[1].any() and not out[0,2,1:].any()
            and not memory[:,1].any() and np.any(memory[:,0])
            and not shell.high.numpy().any() and not hand.high.numpy()[[0,3]].any()
            and abs(ratio-mu) <= 5.e-4)
    pose[0,0,2] += .1
    hand.pose.assign(pose)
    shell.force.zero_()
    hand.before(shell,0)
    require(not hand.memory.numpy().any() and not hand.output.numpy().any()
            and not shell.force.numpy().any() and not shell.high.numpy().any())
    return dict(loaded_sites=len(selected),normal_N=float(normal.sum()),ratio=ratio,separated=True)


def beyond_cap(points):
    """mm in the strip frame. Distances to heel and a box around the exposed side insert."""
    import numpy as np
    require(points.ndim == 2 and points.shape[1] == 3 and len(points) and np.isfinite(points).all())
    def margin(delta):
        # The upper article has 2 mm half thickness. Positive values screen out contact here.
        return float(np.min(np.linalg.norm(np.maximum(delta,0.),axis=1))-2.)
    # Reflect the right jaw so that the heel always extends toward positive Y.
    heel = margin(np.abs(points+[28.,-6.,0.])-[22.,8.,52.])
    side = np.abs(points-[.5,0.,0.])-[6.5,1.,32.]
    side[:,2] = np.abs(side[:,2])
    return heel,margin(side)


def coverage(data,verify):
    """Inspect sampled, loaded poses during the original independent read, without advancing a step."""
    import numpy as np
    a = data.a
    strips = [a.m.geom(k+"strip") for k in ("al","ar")]
    heels = [a.m.geom(k+"pad") for k in ("al","ar")]
    require(all(np.allclose(g.size,[.006,.002,.032],rtol=0.,atol=1.e-12) for g in strips)
            and all(np.allclose(g.size,[.022,.008,.052],rtol=0.,atol=1.e-12) for g in heels)
            and a.stack.strata[-1][1] == .002)
    rows = []
    def sample(tick,poses,cloth,stats,loads):
        if np.max(loads[:,0]) < .001:
            return
        sites = a.sensor.points(cloth[-len(a.sheets[-1].vertices):])
        for j,strip in enumerate(strips):
            if loads[j,0] < .001:
                continue
            origin = poses[strip.id,:3]
            axes = poses[strip.id,3:].reshape(3,3)
            side = np.array([1.,1.-2*j,1.])
            delta = (poses[heels[j].id,:3]-origin)@axes*1000.*side
            require(np.max(np.abs(delta-[-28.,6.,0.])) < 1.e-6)
            heel,end = beyond_cap((sites-origin)@axes*1000.*side)
            rows.append((tick,j,heel,end))
    result = verify(data,sample)
    # Allow 0.02 mm ambiguity around sampled positions. This does not bound motion between frames.
    return result,dict(loaded_pad_frames=len(rows),heel_near=sum(q[2]<=.02 for q in rows),
                       end_near=sum(q[3]<=.02 for q in rows),
                       nearest_heel=min(rows,key=lambda q:q[2],default=None),
                       nearest_end=min(rows,key=lambda q:q[3],default=None))


def reference_coverage(name):
    from cxcloth import transfer, coupled_frames as frames, coupled_setup as setup
    label = "cxcloth15_"+name+"_full"
    with transfer.configured():
        data = frames.scene(name,"full")
        record,cap = coverage(data,frames.verify)
    audit = load(DATA/(label+"_audit.json"))
    require(record["frames"] == 449 and all(record[k] == audit[k] for k in record))
    return setup.serial(dict(full=data.report_sha256,coverage=cap))


def identity():
    from cxcloth import transfer
    return dict(batch=BATCH,base=transfer.identity(),additions={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                controls=sha(read(DATA/"cxcloth15_setup.json")),panel=sha(read(DATA/"cxcloth15_full_panel.json")))


def validate(proof,original):
    from cxcloth import transfer_table as table
    table.fixed(original)
    src = proof["source"]
    require(src["batch"] == BATCH and src["base"] == original["source"]
            and src["additions"] == {k:sha(read(ROOT/"cx"/k)) for k in FILES}
            and src["controls"] == sha(read(DATA/"cxcloth15_setup.json"))
            and src["panel"] == sha(read(DATA/"cxcloth15_full_panel.json"))
            and set(proof["records"]) == set(proof["kernel"]) == set(PARENTS)
            and set(proof["references"]) == set(PARENTS.values()))
    for name,ref in proof["references"].items():
        require(ref["full"] == sha(read(DATA/("cxcloth15_"+name+"_full.json")))
                and ref["coverage"]["loaded_pad_frames"] > 0)
    for name,parent in PARENTS.items():
        r = proof["records"][name]
        k = proof["kernel"][name]
        sat = k["saturated"]
        require(r == dict(original["records"][parent],cell=name,control=parent,textile_hand=law(name))
                and r["program"]["feasible"] and not r["reference_faults"]
                and k["cell"] == name and k["separated"] and k["sites"] == r["sites"]
                and [c["step"] for c in k["checks"]] == [1,2]
                and sat["separated"] and sat["loaded_sites"] > 0 and sat["normal_N"] > 0.
                and abs(sat["ratio"]-law(name)["face_mu"]) <= 5.e-4)
    a,b,c = [proof["kernel"][name]["saturated"] for name in tuple(PARENTS)[:3]]
    require(abs(b["normal_N"]/a["normal_N"]-.8) < 1.e-10 and c["normal_N"] == b["normal_N"]
            and abs(a["ratio"]-b["ratio"]) > .19)


def approved(a,source):
    proof = load(SETUP)
    validate(proof,load(DATA/"cxcloth15_setup.json"))
    require(source == proof["source"] and a.record == proof["records"][a.name])


@contextmanager
def configured():
    from cxcloth import transfer, coupled_setup as setup, coupled_frames as frames, coupled_study as worker
    require(not set(PARENTS).intersection(setup.CELLS))
    with ExitStack() as s:
        s.enter_context(patch.dict(setup.CELLS,{k:setup.Cell(2,"stagger12",5.5,.25) for k in PARENTS}))
        for module in (worker,frames):
            s.enter_context(patch.multiple(module,BASE=BASE,stack_identity=identity,build=build,observer=probe))
        s.enter_context(patch.multiple(worker,prerequisite=approved,device_hand=exchange))
        s.enter_context(patch.object(transfer,"BASE",BASE))
        yield


def prepare():
    from cxcloth import coupled_study as worker, coupled_setup as setup, kernel_control
    from cxcloth import transfer_table as table
    require(BASE.resolve() == BASE and not BASE.exists())
    original = load(DATA/"cxcloth15_setup.json")
    panel = load(DATA/"cxcloth15_full_panel.json")
    require(panel == table.panel("full"))
    for parent in set(PARENTS.values()):
        row = panel["rows"][parent]
        require(row["paired_of_480"] == 480 and row["failures"])
        for stage in ("grip","full"):
            require(sha(read(BASE.parent/"cxcloth15"/parent/(stage+".json"))) == row[stage]["sha256"])
    require(panel["rows"]["short1"]["failures"] == ["slip"])
    cache = BASE.parent/"warp-cpu"
    require(cache.resolve() == cache and cache.is_dir())
    os.environ["WARP_CACHE_PATH"] = str(cache)
    import warp as wp
    wp.config.quiet = True
    wp.init()
    with wp.ScopedDevice("cpu"):
        require(not wp.get_device().is_cuda)
        source = identity()
        arms = [build(k) for k in PARENTS]
        kernels = {}
        for a in arms:
            kernels[a.name] = dict(kernel_control.measure(contact(a),wp),saturated=saturated(a,wp))
            print(a.name,a.record["textile_hand"],kernels[a.name]["saturated"],flush=True)
        proof = setup.serial(dict(source=source,records={a.name:a.record for a in arms},kernel=kernels))
    for parent in sorted(set(PARENTS.values())):
        proof.setdefault("references",{})[parent] = reference_coverage(parent)
        print(parent,proof["references"][parent],flush=True)
    validate(proof,original)
    BASE.mkdir(mode=0o700)
    save(SETUP,proof)
    with configured():
        for a in arms:
            approved(a,source)
            _,_,hashes = worker.journal(ROOT/".local/progress",a.row)
            reg = dict(source=source,cell=a.record,journal=hashes,frame_rate=25,block_ticks=worker.BLOCK)
            worker.register(BASE/a.name,reg,Namespace(resume=False))


def audit(name,stage):
    from cxcloth import transfer, coupled_frames as frames, coupled_setup as setup
    verify = frames.verify
    results = []

    def inspect(data,show=None):
        require(show is None and data.a.name == name and data.stage == stage)
        record,cap = coverage(data,verify)
        results.append(setup.serial(cap))
        return record

    with configured(),patch.object(frames,"verify",inspect):
        report = transfer.audit(name,stage)
    cap, = results
    report.update(batch=BATCH,textile_hand=law(name),coverage=cap)
    if stage == "full":
        report["carry"]["batch"] = BATCH
    return report


def check(name,stage,raw,view,jobs,original):
    from cxcloth import transfer_table as table
    require((stage,name) in ORDER and view["textile_hand"] == law(name))
    proof = load(SETUP)
    validate(proof,original)
    with patch.object(table,"BATCH",BATCH):
        score = table.check(proof,name,stage,raw,view,jobs)
    r = json.loads(raw)
    require(r["outcome"] in (("diagnostic",) if stage == "grip" else ("pass","fail")))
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


def execute(name,stage):
    from cxcloth import coupled_study as worker
    from .cuda_wait import configure
    from .waitbench import score
    proof = load(ROOT/"cx/results/cxwait02.json")
    require((stage,name) in ORDER and score(proof["processes"]) == proof["summary"] and proof["summary"]["retain"])
    worker.require_guard()
    configure("block")
    if stage == "full":
        require(audit(name,"grip") == load(DATA/(BATCH+"_"+name+"_grip_audit.json")))
    with configured():
        worker.execute(Namespace(cell=name,through=stage,resume=True,max_blocks=None))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if sys.argv[1:] == ["prepare"]:
        cool.MODULES += ("cx.cuff_face",)
        sys.argv[1:] = ["--light","cx.cuff_face","prepare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare","checked"])
        prepare()
