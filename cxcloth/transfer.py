"""cxcloth15. Rebuild two new public sock patterns under the unchanged coupled solver."""
import argparse
from contextlib import contextmanager, ExitStack
from dataclasses import asdict, dataclass, replace
import json
import os
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from . import coupled_frames as frames, coupled_setup as setup, coupled_study as worker
from .access import HERE,digest
from .moving import target_rows

BATCH = "cxcloth15"
BASE = setup.BASE.parent/BATCH


@dataclass(frozen=True)
class Pattern:
    length_mm: int
    width_mm: int
    mass_g: int
    x_mm: int
    y_mm: int
    yaw: float


PATTERNS = {"short":Pattern(168,70,18,-10,-21,.04),"long":Pattern(228,80,32,12,4,.21)}
CELLS = {"short0":"stagger2","short1":"both2","long1":"both2","long0":"stagger2"}


def replace_top(pieces,pattern):
    bottom,middle,top = pieces
    if [bottom.kind,middle.kind,top.kind]!=["towel","cloth","sock"] or top.thickness!=.004:
        raise ValueError("Wrong initial pile")
    dx,dy = .001*pattern.x_mm,.001*pattern.y_mm
    new = replace(top,size=(.001*pattern.length_mm,.001*pattern.width_mm),
                  mass=.001*pattern.mass_g,yaw=bottom.yaw+pattern.yaw,
                  center=(bottom.center[0]+dx,bottom.center[1]+dy))
    return [bottom,middle,new]


def weights(g,sheets):
    first = sum(len(s.vertices) for s in sheets[:-1])
    sites = setup.contact_sites(g,"stagger12",first,setup.FOCUS)
    sensor = setup.split_sites(sites,first)
    lump = np.bincount(sites.ids.ravel(),(sites.area[:,None]*sites.bary).ravel(),minlength=len(g.vertices))
    np.testing.assert_allclose(lump,g.area*g.mass_fraction,rtol=2.e-12,atol=1.e-18)
    if len(sites.ids)-len(sensor.ids)!=37454:
        raise ValueError("Unexpected lower pressure count")
    return sites,sensor


def build(name):
    from robot import coupled_room as model, laundry_room as room, home, hybrid_pick
    from robot.home_transfer import faults
    reference = setup.build(CELLS[name])
    pattern = PATTERNS[name[:-1]]
    cell,c,row = reference.cell,reference.c,reference.row
    original = room.pieces
    # Only construction substitutes the top article. No rigid or shell step
    # can observe a different robot, sensor or solver implementation.
    def pieces(d):
        return replace_top(original(d),pattern)
    with patch.object(room,"pieces",pieces):
        z,p,info = room.prepare(c)
        stack,g,x,origin,sheets = model.pile(z,c["focus_mm"])
    if (z["grasp"]!="a" or p.gap!=.036 or p.effort!=2.3 or cell.end!=2
            or [s.hash() for s in sheets[:-1]]!=[s.hash() for s in reference.sheets[:-1]]
            or sheets[-1].hash()==reference.sheets[-1].hash() or
            stack.layers[:2]!=reference.stack.layers[:2]):
        raise ValueError("Unexpected change in fixed conditions")
    top = stack.layers[-1]
    before = np.array(p.rows)
    changed = target_rows(before,p.names,top["yaw"],cell.aim_mm,cell.deeper_mm)
    if cell.deeper_mm:
        p.rows = changed.tolist()
        p.poses = changed[-1,2:].reshape(2,6).copy()
        p.finish()
    else:
        np.testing.assert_array_equal(before,changed)
    flags = sorted(set(faults(p))|(set() if info["executed"] else set(info["stops"][-1]["flags"])))
    if (not info["executed"] and not flags) or not np.array_equal(p.path.t,reference.p.path.t):
        raise ValueError("Changed timing or missing refusal")
    b,m,v,xml = model.rigid(z,p)
    arm = model.Interface(m,v,z,origin)
    arm.measure()
    if (arm.n!=2 or b.dt!=setup.DT or arm.keys!=["al","ar"] or
            not np.array_equal(arm.profile,reference.arm.profile)):
        raise ValueError("Changed mobile machine")
    config = hybrid_pick.parameters(c,stack,g)
    sites,sensor = weights(g,sheets)
    assets = [digest(xml.encode()),g.hash(),stack.__dict__,config,arm.keys,arm.profile.tolist()]
    record = setup.serial(dict(cell=name,pattern=asdict(pattern),inputs=asdict(cell),
        reference=row["id"],nominal_controller=CELLS[name],
        original_revision=row["revision"],shard_sha256=reference.record["shard_sha256"],
        archived_geometry_matches=False,room_sha256=info["room_sha256"],
        assets_sha256=setup.fingerprint(assets),mesh_sha256=g.hash(),top_sha256=sheets[-1].hash(),
        initial_sha256=home.state_hash(v),layers=stack.layers,vertices=len(x),strata=stack.strata,
        initial_mesh_sha256=setup.signature(dict(x=x,origin=origin)),
        xyzt_sha256=setup.signature(dict(x=x,origin=origin,rows=changed)),
        program=p.check,reference_faults=flags,**setup.stencil_record(g,c,sites,sensor)))
    return SimpleNamespace(name=name,cell=cell,row=row,c=c,z=z,p=p,info=info,stack=stack,g=g,
                           x=x,origin=origin,sheets=sheets,b=b,m=m,v=v,arm=arm,config=config,
                           sites=sites,sensor=sensor,record=record)


def identity():
    source = setup.stack_identity()
    source.update(batch=BATCH,additions={name:digest((HERE/name).read_bytes()) for name in
                  ("transfer.py","protocol15.md","coupled_frames.py","carry.py","coupled_audit.py")})
    return source


def paired(records):
    if set(records)!=set(CELLS):
        raise ValueError("Incomplete pattern panel")
    for pattern in PATTERNS:
        a,b = (records[pattern+j] for j in "01")
        if (any(a[k]!=b[k] for k in ("pattern","assets_sha256","mesh_sha256","sites_sha256",
                                     "initial_sha256","initial_mesh_sha256","room_sha256","top_sha256"))
                or a["xyzt_sha256"]==b["xyzt_sha256"]):
            raise ValueError("Pair differs beyond approach or lacks intervention")
    if records["short0"]["top_sha256"]==records["long0"]["top_sha256"]:
        raise ValueError("Duplicate pattern")


def approved(a,source):
    proof = json.loads((HERE/"results/cxcloth15_setup.json").read_bytes())
    paired(proof["records"])
    if (proof["source"]!=source or source!=identity() or proof["records"][a.name]!=a.record
            or a.record["reference_faults"] or not proof["kernel"][a.name]["separated"]):
        raise ValueError("Unverified textile setup or refused reference")


@contextmanager
def configured():
    if set(CELLS)&set(setup.CELLS):
        raise ValueError("Duplicate motion")
    with ExitStack() as stack:
        stack.enter_context(patch.dict(setup.CELLS,{k:setup.CELLS[v] for k,v in CELLS.items()}))
        for module in (worker,frames):
            stack.enter_context(patch.object(module,"BASE",BASE))
            stack.enter_context(patch.object(module,"stack_identity",identity))
            stack.enter_context(patch.object(module,"build",build))
        stack.enter_context(patch.object(worker,"prerequisite",approved))
        yield


def check():
    from .kernel_control import measure
    cache = BASE.parent/"warp-cpu"
    if cache.resolve()!=cache:
        raise ValueError("Redirected cache")
    cache.mkdir(parents=True,exist_ok=True)
    os.environ["WARP_CACHE_PATH"] = str(cache)
    import warp as wp
    wp.config.quiet = True
    wp.init()
    records,kernel = {},{}
    with wp.ScopedDevice("cpu"):
        if wp.get_device().is_cuda:
            raise RuntimeError("Require CPU controls")
        for name in CELLS:
            a = build(name)
            records[name] = a.record
            kernel[name] = measure(a,wp)
    paired(records)
    return setup.serial(dict(source=identity(),records=records,kernel=kernel))


def audit(name,stage):
    decoded = frames.scene(name,stage)
    result = frames.verify(decoded)
    folder = BASE/name
    record = json.loads((folder/(stage+".json")).read_bytes())
    p = record["progress"]
    if (p["margin_mm"]<=0 or p["blocks"]!=(49 if stage=="grip" else 172)
            or result["frames"]!=(296 if stage=="grip" else 449)):
        raise ValueError("Invalid coverage, observation count or stage")
    result.update(batch=BATCH,margin_mm=p["margin_mm"],acquisition=record["grip"]["acquisition_50mN"],
                  lower_N=record["grip"]["lower_peak_N"],events=record["monitor_events"])
    if stage=="full":
        from .carry import audit as full
        report = full(name)
        report.update(batch=BATCH,nominal_same_geometry=False)
        if report["archive_exact"]:
            raise ValueError("Unexpected duplicate of the nominal motion")
        result["carry"] = report
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("stage",choices=("check","audit-grip","audit-full","grip","full"))
    cli.add_argument("name",nargs="?",choices=CELLS)
    cli.add_argument("--resume",action="store_true")
    args = cli.parse_args()
    if (args.stage=="check")!=(args.name is None):
        cli.error("Select one motion only for a trial or audit")
    with configured():
        if args.stage=="check" or args.stage.startswith("audit-"):
            if args.resume or os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1:
                cli.error("Use the CPU-only modern environment")
            report = check() if args.name is None else audit(args.name,args.stage[6:])
            print(json.dumps(report,sort_keys=True,allow_nan=False,indent=2))
            return
        worker.require_guard()
        from cx.cuda_wait import configure
        from cx.waitbench import score
        proof = json.loads((setup.ROOT/"cx/results/cxwait02.json").read_bytes())
        checked = score(proof["processes"])
        if checked!=proof["summary"] or not checked["retain"]:
            raise ValueError("Require verified blocking wait")
        if args.stage=="full":
            if not args.resume:
                cli.error("Full motion requires a verified Grip prefix")
            audit(args.name,"grip")
        configure("block")
        worker.execute(argparse.Namespace(cell=args.name,through=args.stage,resume=args.resume,max_blocks=None))


if __name__=="__main__":
    main()
