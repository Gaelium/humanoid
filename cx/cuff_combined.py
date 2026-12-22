"""One grip with the sealed Long controller and the combined Short face law."""
from argparse import Namespace
from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

from . import cuff_face as face
from .co_report import read
from .co_run import require
from .feed import save
from .reference import ROOT, sha

BATCH = "cxcloth20"
CELL = "combinedlong"
BASE = face.BASE.parent/BATCH
DATA = face.DATA
SETUP = BASE/"setup.json"
ORDER = (("grip", CELL),)
PARENTS = {CELL:"long1"}
FILES = ("cuff_combined.py","CUFF_COMBINED.md","device_pacing.py",*face.FILES)
PRIOR = "88b0a52b88052b6ccbd3d06c7443dbd2343afaba17f7518063df565a9afd9c76"
COMPARATOR = "476d98ac5d4f6905a01a97f13c5813c449498f039778d27ff21fe40ff2729a75"
load = face.load


def law(name):
    require(name == CELL)
    return dict(face_mu=.975,stiffness=4.e7)


def controls(original):
    raw = read(face.SETUP)
    require(sha(raw) == PRIOR and raw == read(DATA/"cxcloth19_setup.json"))
    prior = json.loads(raw)
    face.validate(prior, original)
    audit = read(DATA/"cxcloth19_friclong_grip_audit.json")
    require(sha(audit) == COMPARATOR)
    report = read(face.BASE/"friclong/grip.json")
    require(report == read(DATA/"cxcloth19_friclong_grip.json"))
    face.check("friclong","grip",report,json.loads(audit),load(DATA/"cxcloth19_friclong_grip_jobs.json"),original)
    require(law(CELL) == face.law("wrapshort") == prior["records"]["wrapshort"]["textile_hand"])
    return prior


def identity():
    from cxcloth import transfer
    return dict(batch=BATCH, base=transfer.identity(), prior=PRIOR, comparator=COMPARATOR,
                additions={k:sha(read(ROOT/"cx"/k)) for k in FILES})


def validate(proof,original):
    prior = controls(original)
    r = proof["records"][CELL]
    k = proof["kernel"][CELL]
    ref = prior["kernel"]["friclong"]["saturated"]
    sat = k["saturated"]
    require(set(proof["kernel"]) == set(proof["records"]) == {CELL}
            and proof["source"] == dict(batch=BATCH,base=original["source"],prior=PRIOR,
                  comparator=COMPARATOR,additions={f:sha(read(ROOT/"cx"/f)) for f in FILES})
            and r == dict(prior["records"]["friclong"],cell=CELL,textile_hand=law(CELL))
            and k["cell"] == CELL and k["sites"] == r["sites"] and k["separated"]
            and [v["step"] for v in k["checks"]] == [1,2]
            and sat["loaded_sites"] == ref["loaded_sites"] > 0 and sat["separated"]
            and abs(sat["ratio"]-.975) <= 5.e-4 and abs(sat["normal_N"]/ref["normal_N"]-.8) < 1.e-10)


def approved(a,source):
    proof = load(SETUP)
    validate(proof,load(DATA/"cxcloth15_setup.json"))
    require(a.name == CELL and source == proof["source"] and a.record == proof["records"][CELL])


def material():
    """Scope only the case name and contact parameters to calls into the original operators."""
    return patch.multiple(face,PARENTS=PARENTS,law=law)


def build(name):
    require(name == CELL)
    with material():
        return face.build(name)


def exchange(a,shell):
    with material():
        return face.exchange(a,shell)


def probe(a):
    with material():
        return face.probe(a)


@contextmanager
def configured():
    from cxcloth import transfer, coupled_setup as setup, coupled_study as worker, coupled_frames as frames
    require(CELL not in setup.CELLS)
    with ExitStack() as scope:
        scope.enter_context(patch.dict(setup.CELLS,{CELL:setup.Cell(2,"stagger12",5.5,.25)}))
        for module in (worker,frames):
            scope.enter_context(patch.multiple(module,BASE=BASE,stack_identity=identity,build=build,observer=probe))
        scope.enter_context(patch.multiple(worker,prerequisite=approved,device_hand=exchange))
        scope.enter_context(patch.object(transfer,"BASE",BASE))
        yield


def prepare():
    from cxcloth import coupled_study as worker, coupled_setup as setup, kernel_control
    from . import device_pacing
    device_pacing.caps()
    require(not BASE.exists() and BASE.resolve() == BASE)
    original = load(DATA/"cxcloth15_setup.json")
    controls(original)
    cache = BASE.parent/"warp-cpu"
    require(cache.resolve() == cache and cache.is_dir())
    os.environ["WARP_CACHE_PATH"] = str(cache)
    import warp as wp
    wp.config.quiet = True
    wp.init()
    with wp.ScopedDevice("cpu"):
        require(not wp.get_device().is_cuda)
        source = identity()
        a = build(CELL)
        with material():
            kernel = dict(kernel_control.measure(face.contact(a),wp),saturated=face.saturated(a,wp))
        proof = setup.serial(dict(source=source,records={CELL:a.record},kernel={CELL:kernel}))
    validate(proof,original)
    _,_,hashes = worker.journal(ROOT/".local/progress",a.row)
    reg = dict(source=source,cell=a.record,journal=hashes,frame_rate=25,block_ticks=worker.BLOCK)
    device_pacing.caps()
    BASE.mkdir(mode=0o700)
    save(SETUP,proof)
    with configured():
        approved(a,source)
        worker.register(BASE/CELL,reg,Namespace(resume=False))
    print(CELL,sha(read(SETUP)),kernel["saturated"],flush=True)


def audit(name,stage):
    from cxcloth import transfer, coupled_frames as frames, coupled_setup as setup
    require((stage,name) in ORDER)
    inspect = frames.verify
    coverage = []
    def capture(data,show=None):
        require(show is None and data.a.name == CELL and data.stage == "grip")
        result, cap = face.coverage(data,inspect)
        coverage.append(setup.serial(cap))
        return result
    with configured(),patch.object(frames,"verify",capture):
        report = transfer.audit(name,stage)
    cap, = coverage
    report.update(batch=BATCH,textile_hand=law(name),coverage=cap)
    return report


def check(name,stage,raw,view,jobs,original):
    from cxcloth import transfer_table as table
    require((stage,name) in ORDER and view["textile_hand"] == law(CELL)
            and json.loads(raw)["outcome"] == "diagnostic" and len(jobs) == 1
            and jobs[0]["restored"] == 0 and jobs[0]["device"]["exit"] == 0)
    proof = load(SETUP)
    validate(proof,original)
    with patch.object(table,"BATCH",BATCH):
        return table.check(proof,name,stage,raw,view,jobs)


def execute(name,stage):
    from cxcloth import coupled_study as worker
    from .cuda_wait import configure
    from .waitbench import score
    proof = load(ROOT/"cx/results/cxwait02.json")
    require((stage,name) in ORDER and score(proof["processes"]) == proof["summary"] and proof["summary"]["retain"])
    worker.require_guard()
    configure("block")
    with configured():
        worker.execute(Namespace(cell=name,through=stage,resume=True,max_blocks=None))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if sys.argv[1:] == ["prepare"]:
        cool.MODULES += ("cx.cuff_combined",)
        sys.argv[1:] = ["--light","cx.cuff_combined","prepare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare","checked"])
        prepare()
