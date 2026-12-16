"""cxcloth14. Apply alternate pressure quadratures to exactly the combined R2 path."""
import argparse
from contextlib import ExitStack, contextmanager
import json
import os
from unittest.mock import patch

import numpy as np

from . import coupled_frames as frames, coupled_setup as setup, coupled_study as worker
from .access import HERE, digest
from .material_sites import contact_sites

BASE = setup.BASE.parent/"cxcloth14"
CELLS = {name:setup.Cell(2,rule,5.5,.25) for name,rule in (
    ("coarse2","legacy"),("aligned2","aligned12"),("dense2","stagger24"))}
WEIGHTS = setup.weights
LOWER = 37454


def weights(g,sheets,rule):
    if rule=="legacy":
        return WEIGHTS(g,sheets,"nodes")
    if rule not in ("aligned12","stagger24"):
        raise ValueError("Unregistered ablation")
    first = sum(len(s.vertices) for s in sheets[:-1])
    sites = contact_sites(g,rule,first,setup.FOCUS)
    top = setup.split_sites(sites,first)
    area = np.bincount(sites.ids.ravel(),(sites.area[:,None]*sites.bary).ravel(),minlength=len(g.vertices))
    np.testing.assert_allclose(area,g.area*g.mass_fraction,rtol=2.e-12,atol=1.e-18)
    if len(sites.ids)-len(top.ids)!=LOWER:
        raise ValueError("Modified a lower layer")
    return sites,top


def lower(sites,first):
    mask = (sites.ids<first).all(axis=1)
    if int(mask.sum())!=LOWER:
        raise ValueError("Unexpected lower pressure count")
    return tuple(col[mask] for col in sites)


def check_path(a):
    ref = json.loads((HERE/"results/cxcloth09_both2_grip.json").read_bytes())["cell"]
    for k in ("reference","assets_sha256","mesh_sha256","room_sha256","xyzt_sha256","program"):
        if a.record[k]!=ref[k]:
            raise ValueError(f"Different combined conditions · {k}")
    ref_sites,_ = WEIGHTS(a.g,a.sheets,"stagger12")
    base = sum(len(s.vertices) for s in a.sheets[:-1])
    for observed,expected in zip(lower(a.sites,base),lower(ref_sites,base),strict=True):
        np.testing.assert_array_equal(observed,expected)
    if a.name=="coarse2":
        original = json.loads((HERE/"results/cxcloth09_nodes2_grip.json").read_bytes())["cell"]
        if original["sites_sha256"]!=a.record["sites_sha256"]:
            raise ValueError("Different original node arrays")
    elif ref["sites_sha256"]==a.record["sites_sha256"]:
        raise ValueError("Unchanged contact sites")


def identity():
    source = setup.stack_identity()
    source.update(parent=source["batch"],batch="cxcloth14",
                  experiment={k:digest((HERE/k).read_bytes()) for k in
                              ("quadrature.py","protocol14.md","coupled_frames.py","carry.py")})
    return source


def validate_inputs(a, source):
    if a.name not in CELLS or source!=identity():
        raise ValueError("Unexpected derivative configuration")
    check_path(a)
    audit = json.loads((HERE/"results/cxcloth14_setup.json").read_bytes())
    if audit["source"]!=source or audit["records"][a.name]!=a.record or not audit["kernel"][a.name]:
        raise ValueError("Missing native setup and kernel control")
    for name in ("nodes2","both2"):
        raw = (setup.BASE/name/"full.json").read_bytes()
        control = json.loads(raw)
        filename = "cxcloth09_nodes2_full_audit.json" if name=="nodes2" else "cxcloth09_both2_audit.json"
        verified = json.loads((HERE/"results"/filename).read_bytes())
        if (control["source"]!=setup.stack_identity() or verified["full_sha256"]!=digest(raw)
                or control["phase"]!="full" or not control["archive_control_ok"]
                or (name=="nodes2" and not control["reference_match"])
                or (name=="both2" and control["outcome"]!="pass")):
            raise ValueError("Missing matched control")


@contextmanager
def configured():
    """Scoped to the isolated worker. All physics stays in the original functions."""
    if set(CELLS)&set(setup.CELLS):
        raise ValueError("Name collision")
    with ExitStack() as context:
        context.enter_context(patch.dict(setup.CELLS,CELLS))
        context.enter_context(patch.object(setup,"weights",weights))
        for module in (worker,frames):
            context.enter_context(patch.object(module,"BASE",BASE))
            context.enter_context(patch.object(module,"stack_identity",identity))
        context.enter_context(patch.object(worker,"prerequisite",validate_inputs))
        yield


def verify():
    from .kernel_control import measure
    path = BASE.parent/"warp-cpu"
    if path.resolve()!=path:
        raise ValueError("Unexpected cache path")
    path.mkdir(parents=True,exist_ok=True)
    os.environ["WARP_CACHE_PATH"] = str(path)
    import warp as wp
    wp.config.quiet = True
    wp.init()
    results,controls = {},{}
    with wp.ScopedDevice("cpu"):
        if wp.get_device().is_cuda:
            raise RuntimeError("CPU checks only")
        for name in CELLS:
            a = setup.build(name)
            check_path(a)
            results[name] = a.record
            controls[name] = measure(a,wp)
    return setup.serial(dict(source=identity(),records=results,kernel=controls))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("operation",choices=("check","audit","grip","full"))
    cli.add_argument("cell",nargs="?",choices=CELLS)
    cli.add_argument("--resume",action="store_true")
    args = cli.parse_args()
    if (args.operation=="check") != (args.cell is None):
        cli.error("Select a cell only for trials and audits")
    with configured():
        if args.operation in ("check","audit"):
            if (args.resume or os.environ.get("CUDA_VISIBLE_DEVICES")!="" or len(os.sched_getaffinity(0))!=1):
                cli.error("Use the modern CPU-only host")
            if args.operation=="audit":
                from .carry import audit
                output = audit(args.cell)
                output.update(batch="cxcloth14")
            else:
                output = verify()
            print(json.dumps(output,sort_keys=True,indent=2,allow_nan=False))
            return
        worker.require_guard()
        from cx.cuda_wait import configure
        from cx.waitbench import score
        proof = json.loads((setup.ROOT/"cx/results/cxwait02.json").read_bytes())
        checked = score(proof["processes"])
        if checked!=proof["summary"] or not checked["retain"]:
            raise ValueError("No qualified synchronization")
        configure("block")
        worker.execute(argparse.Namespace(cell=args.cell,through=args.operation,resume=args.resume,max_blocks=None))


if __name__=="__main__":
    main()
