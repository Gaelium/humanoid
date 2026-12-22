"""One fixed-height change to the Short lift. Preserve every original score and block."""
from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

from .co_report import read
from .co_run import require
from .reference import ROOT, sha

BATCH = "cxcloth16"
CELL = "lift44"
PARENT = "short1"
BASE = ROOT/".local/cxcloth"/BATCH
PATH = BASE/CELL
DATA = ROOT/"cxcloth/results"
ORIGINAL = BASE.parent/"cxcloth15"/PARENT
FILES = ("cuff_lift.py","CUFF_LIFT.md")


def load(path):
    return json.loads(read(path))


def motion(rows,names):
    """Only the z targets for lift and hold may change."""
    import numpy as np
    x = np.asarray(rows,dtype=float)
    j = names.index("Lift")
    require(x.shape == (len(names)+1,14) and np.isfinite(x).all() and j > 0 and
            list(names[j-1:j+5]) == ["Grip","Lift","Hold","Lower cloth","Release","Withdraw"])
    require(np.array_equal(x[j+1,1:],x[j+2,1:]) and
            abs(x[j+1,4]-x[j,4]-.06825) < 1.e-10 and x[j+3,4] < x[j,4]+.044)
    y = x.copy()
    y[j+1:j+3,4] = x[j,4]+.044
    return y


def parent():
    from cxcloth import transfer_table as table
    panel = load(DATA/"cxcloth15_full_panel.json")
    require(panel == table.panel("full"))
    result = panel["rows"][PARENT]
    require(result["failures"] == ["slip"] and result["paired_of_480"] == 480 and
            result["carry_of_6120"] == 6120 and result["hold_of_1400"] == 1400)
    for stage in ("grip","full"):
        require(sha(read(ORIGINAL/(stage+".json"))) == result[stage]["sha256"])
    grip = load(ORIGINAL/"grip.json")
    require(grip["progress"]["blocks"] == 49 and grip["progress"]["end"] == 47201
            and grip["phase"] == "grip" and grip["clock"] == 9682*60)
    return grip


def identity():
    from cxcloth import transfer
    return dict(batch=BATCH,base=transfer.identity(),
                additions={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                parent_grip=sha(read(ORIGINAL/"grip.json")),
                parent_full=sha(read(ORIGINAL/"full.json")),
                panel=sha(read(DATA/"cxcloth15_full_panel.json")))


def build(name):
    import numpy as np
    from cxcloth import transfer, coupled_setup as setup
    from robot.home_transfer import faults
    from robot import coupled_room, home
    require(name == CELL)
    a = transfer.build(PARENT)
    transfer.approved(a,transfer.identity())
    p = a.p
    original = np.array(p.rows)
    changed = motion(original,p.names)
    p.rows = changed.tolist()
    p.finish()
    require(np.array_equal(p.path.t,original[:,0]) and p.effort == 2.3 and p.gap == .036 and
            p.path.t[p.names.index("Lift")] == 11.8 and p.path.t[p.names.index("Hold")] == 12.98)
    # Confirm the motion has not altered the mobile base, gripper or collision plant.
    _,_,v,xml = coupled_room.rigid(a.z,p)
    assets = [sha(xml.encode()),a.g.hash(),a.stack.__dict__,a.config,a.arm.keys,a.arm.profile.tolist()]
    require(home.state_hash(v) == a.record["initial_sha256"] and
            setup.fingerprint(assets) == a.record["assets_sha256"])
    a.name = CELL
    a.record = setup.serial(dict(a.record,cell=CELL,parent=PARENT,commanded_rise_mm=44.,
        parent_xyzt_sha256=a.record["xyzt_sha256"],program=p.check,reference_faults=sorted(set(faults(p))),
        xyzt_sha256=setup.signature(dict(x=a.x,origin=a.origin,rows=changed))))
    return a


def binding(a,grip):
    from cxcloth.coupled_setup import fingerprint
    source = identity()
    require(source["base"] == grip["source"] and grip["cell"]["cell"] == PARENT)
    original = load(ORIGINAL/"registration.json")["registration"]
    require(fingerprint(original) == grip["root_sha256"] and all(grip[k] == v for k,v in original.items()))
    require(all(a.record[k] == v for k,v in grip["cell"].items()
                if k not in {"cell","program","xyzt_sha256","reference_faults"}))
    return dict(original,source=source,cell=a.record)


def prefix(original,registration,create):
    """Keep only the root condition different. Reconstruct the original link from every child."""
    from robot.shell_resume import signature
    from robot.ledger import canonical
    from cxcloth.coupled_log import read_block, write_block, boundary
    from cxcloth.coupled_setup import ACTIVATE, fingerprint
    old, new, begin = original["root_sha256"], fingerprint(registration), ACTIVATE
    for j in range(49):
        block = f"block-{j:04d}.npz"
        end = boundary(begin)
        a, arrays, link = read_block(ORIGINAL/block,old,begin,end)
        if create:
            write_block(PATH/block,new,a,arrays)
        b, raw, new = read_block(PATH/block,new,begin,end)
        require(a == b and signature(dict(raw,meta=canonical(dict(b,previous=old)))) == link,
                "Changed a parent cloth, robot, observation or contact buffer")
        old,begin = link,end
    require(begin == 47201 and old == original["progress"]["chain_sha256"]
            and a["rigid_sha256"] == original["terminal_rigid_sha256"])
    return dict(**registration,derived_from=original["root_sha256"],root_sha256=fingerprint(registration),
                progress=dict(original["progress"],chain_sha256=new),terminal_rigid_sha256=a["rigid_sha256"],
                grip=original["grip"],probe=original["probe"],parent_chain_sha256=old)


def prepare():
    from cxcloth.coupled_log import write_json,now
    from robot import ledger
    require(not PATH.exists() and PATH.resolve() == PATH)
    old = parent()
    a = build(CELL)
    reg = binding(a,old)
    PATH.mkdir(mode=0o700,parents=True)
    write_json(PATH/"registration.json",dict(registration=reg,revision=ledger.revision(),started=now()))
    require(not a.record["reference_faults"] and a.record["program"]["feasible"],"Refused motion")
    new = prefix(old,reg,True)
    write_json(PATH/"grip.json",new)
    return dict(parent=old["progress"]["chain_sha256"],derived=new["progress"]["chain_sha256"],
                program=a.record["program"],assets=a.record["assets_sha256"],condition=admit())


def admit():
    """No second run, changed source, failed pilot, or score substituted for the parent."""
    from . import garment_load
    require(PATH.resolve() == PATH and PATH.is_dir() and not list(PATH.glob("*.start.json")) and
            not any((PATH/name).exists() for name in ("full.json","failed.json","profile.json")) and
            sha(read(ROOT/"cx/results/cxdual01_weave.json")) == garment_load.PAIR)
    require(sorted(p.name for p in PATH.glob("block-*.npz")) == [f"block-{j:04d}.npz" for j in range(49)])
    return dict(registration=sha(read(PATH/"registration.json")),derived=sha(read(PATH/"grip.json")),
                parent=sha(read(ORIGINAL/"grip.json")),panel=sha(read(DATA/"cxcloth15_full_panel.json")))


def confirm(a,source):
    old = parent()
    reg = binding(a,old)
    require(reg == load(PATH/"registration.json")["registration"] and source == reg["source"]
            and not a.record["reference_faults"] and a.record["program"]["feasible"])
    require(prefix(old,reg,False) == load(PATH/"grip.json"))


@contextmanager
def configured():
    from cxcloth import transfer, coupled_setup as setup
    from cxcloth import coupled_frames as frames, coupled_study as worker
    require(CELL not in setup.CELLS)
    with ExitStack() as stack:
        stack.enter_context(patch.dict(setup.CELLS,{CELL:setup.CELLS[transfer.CELLS[PARENT]]}))
        for module in (worker,frames):
            stack.enter_context(patch.object(module,"BASE",BASE))
            stack.enter_context(patch.object(module,"stack_identity",identity))
            stack.enter_context(patch.object(module,"build",build))
        stack.enter_context(patch.object(worker,"prerequisite",confirm))
        yield


def execute():
    from argparse import Namespace
    from cxcloth import coupled_study as worker
    from .cuda_wait import configure
    from .waitbench import score
    proof = load(ROOT/"cx/results/cxwait02.json")
    require(score(proof["processes"]) == proof["summary"] and proof["summary"]["retain"])
    worker.require_guard()
    configure("block")
    with configured():
        worker.execute(Namespace(cell=CELL,through="full",resume=True,max_blocks=None))


def audit():
    from cxcloth import coupled_frames as frames, carry
    with configured():
        decoded = frames.scene(CELL,"full")
        confirm(decoded.a,decoded.record["source"])
        view = frames.verify(decoded)
        detail = carry.audit(CELL)
    r = decoded.record
    require(detail["full_sha256"] == view["report_sha256"] and detail["chain_sha256"] == view["chain_sha256"]
            and detail["hold_mesh_checks"] == 7 and detail["hold_samples"] == 70 and
            not detail["archive_exact"] and detail["exchanges"] == 34201 and
            detail["events"] == r["events"] and detail["outcome"] == r["outcome"])
    detail.update(batch=BATCH,nominal_same_geometry=False)
    return dict(view,batch=BATCH,carry=detail,margin_mm=r["progress"]["margin_mm"],
                events=r["monitor_events"],acquisition=r["grip"]["acquisition_50mN"],
                lower_N=r["grip"]["lower_peak_N"])


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if sys.argv[1:] == ["prepare"]:
        cool.MODULES += ("cx.cuff_lift",)
        sys.argv[1:] = ["--light","cx.cuff_lift","prepare","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["prepare","checked"])
        print(json.dumps(prepare(),sort_keys=True,indent=2,allow_nan=False))

def check(raw,view,jobs,proof):
    """Additional motion only. Verify the unchanged plant, changed path and all original gates."""
    from cxcloth import transfer_table as table
    r = json.loads(raw)
    g = load(PATH/"grip.json")
    p = r["progress"]
    d = view["carry"]
    require(r["cell"]["cell"] == CELL and view["cell"] == CELL and
            r["source"]["batch"] == view["batch"] == d["batch"] == BATCH and
            r["source"]["base"] == proof["source"] and proof["kernel"][PARENT]["separated"] and
            not r["cell"]["reference_faults"] and not r["cell"]["archived_geometry_matches"] and
            r["cell"]["assets_sha256"] == proof["records"][PARENT]["assets_sha256"] and
            r["cell"]["parent_xyzt_sha256"] == proof["records"][PARENT]["xyzt_sha256"] and
            r["cell"]["xyzt_sha256"] != r["cell"]["parent_xyzt_sha256"] and
            r["source"]["parent_grip"] == sha(read(ORIGINAL/"grip.json")) and
            r["root_sha256"] == g["root_sha256"] and r["grip"] == g["grip"] and r["probe"] == g["probe"])
    require(r["phase"] == view["stage"] == d["stage"] == "full" and view["matching_scores"] and
            sha(raw) == view["report_sha256"] == d["full_sha256"] and
            sha(read(PATH/"grip.json")) == d["grip_sha256"] and r["events"] == d["events"] and
            d["outcome"] == r["outcome"] and (not d["events"]) == (r["outcome"] == "pass") and
            p["chain_sha256"] == view["chain_sha256"] == d["chain_sha256"] and
            p["margin_mm"] == view["margin_mm"] > 0. and
            p["reactions_sha256"] == view["reactions_sha256"] and r["clock"] == 34201*60 and
            p["blocks"] == 172 and p["end"]-p["begin"] == 34201 and
            (p["restored"],p["fresh"]) == (9682,24519) and (view["frames"],view["fps"]) == (449,25)
            and view["acquisition"] == r["grip"]["acquisition_50mN"] and
            view["lower_N"] == r["grip"]["lower_peak_N"] and view["events"] == r["monitor_events"])
    return dict(margin_mm=view["margin_mm"],frames=view["frames"],sha256=sha(raw),
                work=table.work(jobs,CELL,"full",r))
