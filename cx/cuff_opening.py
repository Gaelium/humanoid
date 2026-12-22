"""cxcloth18. Change the active hand's pre-contact aperture on two authenticated cuff approaches."""
from argparse import Namespace
from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

from . import cuff_reach as parent
from .co_report import read
from .co_run import require
from .feed import save
from .reference import ROOT, sha

BATCH = "cxcloth18"
BASE = ROOT/".local/cxcloth"/BATCH
DATA = parent.DATA
SETUP = BASE/"setup.json"
PARENTS = {"openlong":"reachlong", "openshort":"reachshort"}
ORDER = [(s,c) for s in ("grip","full") for c in PARENTS]
FILES = ("cuff_opening.py","CUFF_OPENING.md",*parent.FILES)
load = parent.lift.load


def opening(t, phase, closed):
    """Full aperture in metres. Never override a force-controlled close or change the idle arm."""
    require(0. <= t <= 17.931)
    if phase == "Extend":
        require(4.98-1.e-9 <= t <= 7.89+1.e-9 and not closed)
        u = min(1., max(0., (t-4.98)/2.91))
        return .036-.020*u*u*(3.-2.*u)
    if phase in ("Align","Descend","Touch"):
        require(not closed)
        return .016
    require(t <= 4.98+1.e-9 or t >= 10.2-1.e-9)
    return .036


class Approach:
    """The worker reads gap directly after at(). Produce a fresh immutable command for each frame."""
    def __init__(self, source):
        require(source.gap == .036 and source.effort == 2.3)
        self.source, self.gap = source, source.gap

    def __getattr__(self, key):
        return getattr(self.source, key)

    def at(self, t):
        import numpy as np
        request = self.source.at(t)
        target = opening(t, request[0], request[-1])
        self.gap = np.array([target,target,.036,.036])
        self.gap.flags.writeable = False
        return request


def schedule(a):
    """Independent command check at 200 Hz. Evaluate the original feedback without any dynamics."""
    import numpy as np
    from robot.instruments import Jaws
    require(a.z["grasp"] == "a" and [tag for _,tag in a.b.arms] == ["a","b"] and a.b.d.rate == 200)
    p = Approach(a.p)
    count = round(200*p.duration)
    require(count == 3586)
    trace = np.empty((count,6))
    measure = np.array([.005,.013,.018,.022])
    for i in range(count):
        t = i/200.
        phase,_,_,_,closed = p.at(t)
        require(closed in ("","a"))
        command = tuple(-p.effort if v in closed else None for v in "aabb")
        request = Jaws(.5*p.gap,force=command)
        f = request.feedback(measure)
        require(np.array_equal(f[2:],Jaws(.018).feedback(measure)[2:]))
        if closed:
            require(phase in ("Grip","Lift","Hold","Lower cloth") and (f[:2] == -2.3).all())
        else:
            u = min(1.,max(0., (i-996)/582.))
            per_slide = .018-.010*(3*u**2-2*u**3) if phase != "Release" and i <= 2040 else .018
            expected = np.clip(1200*(per_slide-measure[:2]),-12,12)
            require(np.max(np.abs(f[:2]-expected)) < 1.e-11)
        trace[i,:4],trace[i,4],trace[i,5] = p.gap, bool(closed), p.effort
    narrow = trace[:2040]
    speed = float(np.abs(np.diff(narrow[:,0])).max()*100.)
    require(np.all(trace[:,2:4] == .036) and np.array_equal(trace[:,0],trace[:,1])
            and np.max(np.abs(narrow[1579:,0]-.016)) <= 1.e-14 and np.min(narrow[:,0]) >= .016-1.e-14
            and np.all(trace[2041:,:2] == .036) and .0051 < speed < .0052)
    return dict(frames=count, aperture_mm=16, parked_mm=36, release_mm=36,
                slide_rate_m_s=speed, sha256=sha(trace.astype("<f8").tobytes()))


def build(name):
    from cxcloth import coupled_setup as setup
    key = PARENTS[name]
    a = parent.build(key)
    parent.approved(a, parent.identity())
    command = schedule(a)
    a.name = name
    a.p = Approach(a.p)
    a.record = setup.serial(dict(a.record, cell=name, approach_of=key, preshape=command))
    return a


def history():
    links = {}
    for stage,name in parent.ORDER:
        prefix = parent.BATCH+"_"+name+"_"+stage
        for suffix in (".json", "_audit.json", "_jobs.json"):
            path = DATA/(prefix+suffix)
            if suffix == ".json":
                require(read(path) == read(parent.BASE/name/(stage+suffix)))
            links[path.name] = sha(read(path))
    return links


def identity():
    return dict(batch=BATCH, base=parent.identity(), additions={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                controls=sha(read(parent.SETUP)), preceding=history(),
                geometry=sha(read(DATA/"cxcloth17_edge.json")))


def validate(proof, original):
    previous = load(parent.SETUP)
    parent.validate(previous, original)
    source = proof["source"]
    require(previous == load(DATA/"cxcloth17_setup.json") and source["base"] == previous["source"]
            and source["batch"] == BATCH and source["controls"] == sha(read(parent.SETUP))
            and source["preceding"] == history() and source["geometry"] == sha(read(DATA/"cxcloth17_edge.json"))
            and source["additions"] == {k:sha(read(ROOT/"cx"/k)) for k in FILES}
            and set(proof["records"]) == set(proof["kernel"]) == set(PARENTS))
    for n,old in PARENTS.items():
        before = previous["records"][old]
        actual = proof["records"][n]
        require(actual == dict(before, cell=n, approach_of=old, preshape=actual["preshape"])
                and actual["preshape"]["aperture_mm"] == 16 and actual["preshape"]["frames"] == 3586
                and proof["kernel"][n] == dict(previous["kernel"][old],cell=n)
                and proof["kernel"][n]["separated"])
    require(len({v["preshape"]["sha256"] for v in proof["records"].values()}) == 1)


def approved(a, source):
    proof = load(SETUP)
    validate(proof, load(DATA/"cxcloth15_setup.json"))
    require(source == proof["source"] and a.record == proof["records"][a.name]
            and a.record["program"]["feasible"] and not a.record["reference_faults"])


@contextmanager
def configured():
    from cxcloth import transfer, coupled_setup as setup, coupled_frames as frames, coupled_study as worker
    require(not set(PARENTS).intersection(setup.CELLS))
    with ExitStack() as s:
        s.enter_context(patch.dict(setup.CELLS,{k:setup.Cell(2,"stagger12",9.5,.25) for k in PARENTS}))
        for module in (worker,frames):
            s.enter_context(patch.multiple(module, BASE=BASE,stack_identity=identity,build=build))
        s.enter_context(patch.object(worker,"prerequisite",approved))
        s.enter_context(patch.object(transfer,"BASE",BASE))
        yield


def previous():
    original = load(DATA/"cxcloth15_setup.json")
    for stage,key in parent.ORDER:
        root = parent.BATCH+"_"+key+"_"+stage
        parent.check(key, stage, read(DATA/(root+".json")), load(DATA/(root+"_audit.json")),
                     load(DATA/(root+"_jobs.json")), original)
    return original


def prepare():
    from cxcloth import coupled_study as worker, kernel_control, coupled_setup as setup
    require(BASE.resolve() == BASE and not BASE.exists())
    original = previous()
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
    validate(proof,original)
    BASE.mkdir(mode=0o700)
    save(SETUP,proof)
    with configured():
        for a in pair:
            r = a.record
            print(a.name,r["preshape"],r["program"]["feasible"],r["reference_faults"],flush=True)
            if r["reference_faults"] or not r["program"]["feasible"]:
                continue
            approved(a,source)
            _,_,hashes = worker.journal(ROOT/".local/progress",a.row)
            reg = dict(source=source,cell=r,journal=hashes,frame_rate=25,block_ticks=worker.BLOCK)
            worker.register(BASE/a.name,reg,Namespace(resume=False))


def audit(name, stage):
    from cxcloth import transfer, coupled_frames as frames
    from cxcloth.transport import frame
    import numpy as np
    measured = []
    verify = frames.verify

    def opening_check(data, show=None):
        require(show is None and data.a.name == name)
        ids = [data.a.m.geom(k+"nose").id for k in ("al","ar")]
        chart = frame(data.a.stack.layers[-1]["yaw"])

        def observe(tick, poses, cloth, stats, loads):
            if tick == 40800:
                ends = poses[ids,:3]
                delta = 1000*(ends[0]-ends[1])@chart
                require(np.isfinite(delta).all())
                measured.append(float(delta[0]-4.))

        return verify(data, observe)

    with configured(), patch.object(frames,"verify",opening_check):
        report = transfer.audit(name,stage)
    gap, = measured
    report.update(batch=BATCH, measured_approach_gap_mm=gap)
    if stage == "full":
        report["carry"]["batch"] = BATCH
    return report


def check(name, stage, raw, view, jobs, original):
    from cxcloth import transfer_table as table
    require((stage,name) in ORDER)
    proof = load(SETUP)
    validate(proof,original)
    with patch.object(table,"BATCH",BATCH):
        score = table.check(proof,name,stage,raw,view,jobs)
    r = json.loads(raw)
    require(r["cell"]["program"]["feasible"] and r["outcome"] in
            (("diagnostic",) if stage == "grip" else ("pass","fail")))
    gap = view["measured_approach_gap_mm"]
    require(-1. <= gap <= 110.)
    if stage == "full":
        prefix = read(BASE/name/"grip.json")
        g = json.loads(prefix)
        c = view["carry"]
        prior = load(DATA/(BATCH+"_"+name+"_grip_audit.json"))
        require(gap == prior["measured_approach_gap_mm"]
                and all(g[k] == r[k] for k in ("root_sha256","source","cell","journal","grip","probe"))
                and c["cell"] == name and c["batch"] == BATCH and c["stage"] == stage
                and c["full_sha256"] == score["sha256"] and c["grip_sha256"] == sha(prefix)
                and c["reader_sha256"] == sha(read(ROOT/"cxcloth/carry.py"))
                and c["chain_sha256"] == view["chain_sha256"] and c["exchanges"] == 34201
                and c["hold_samples"] == 70 and c["hold_mesh_checks"] == 7
                and c["carry"]["exchanges"] == 6120 and c["hold"]["exchanges"] == 1400
                and not c["archive_exact"] and not c["nominal_same_geometry"] and c["events"] == r["events"]
                and c["outcome"] == r["outcome"] and (not c["events"]) == (r["outcome"] == "pass"))
    return score


def execute(name, stage):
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
        cool.MODULES += ("cx.cuff_opening",)
        sys.argv[1:] = ["--light","cx.cuff_opening","prepare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare","checked"])
        prepare()
