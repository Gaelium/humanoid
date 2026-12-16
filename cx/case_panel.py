"""Freeze the exact selected legacy C screening trajectories as numeric box pairs."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
from time import perf_counter, process_time
from unittest.mock import patch
from uuid import uuid4

import numpy as np

from . import archive, frozen
from .reference import ROOT, CHECKPOINT, FABLE, HARDWARE, saved, sha, git
from .worker import store, now, compact

ID = "cxcase01"
OUT = ROOT/".local/cxjobs"/ID
WALLS = ("side_return", "opposite_return")
HANDS = ("ayawcase", "byawcase")
REF = np.array([-.057, 0., .084])
SIZE = np.array([.047,.050,.039])
GROUPS = {"witness":35, "other":14, "gain":86}
FILES = ("CASE.md","case_panel.py","reference.py","archive.py","frozen.py")


def inputs(directory):
    sources = {}
    a = archive.baseline(sources)
    c = archive.match(a, saved(directory, HARDWARE, sources), preflight=True)
    chosen = {}
    for key, r in c.items():
        if r["controller"] != "codex" or r["variant"] != "flatmixed":
            raise ValueError("Unexpected prior controller")
        if r["mode"] != "E" or archive.bit(a[key]["credited"]) == bool(r["credited"]):
            continue
        pair = r.get("screen_pair")
        witness = bool(pair and pair[0] in HANDS and pair[1] in WALLS)
        group = "gain" if r["credited"] else ("witness" if witness else "other")
        chosen[int(r["seed"])] = (group,r)
    if Counter(g for g, r in chosen.values()) != GROUPS:
        raise ValueError("Wrong loss and gain groups")
    return dict(sorted(chosen.items(), key=lambda item:(list(GROUPS).index(item[1][0]), item[0]))), sources


def transform(centers, poses, sizes):
    """Map upright housing boxes into each named return frame at every sample."""
    n, m = centers.shape[:2]
    rotations = poses.reshape(n, m, 3, 3)
    if (m < 3 or not np.isfinite(centers).all() or not np.isfinite(rotations).all()
            or not np.allclose(rotations[..., 2], [0.,0.,1.], atol=1.e-10, rtol=0.)
            or not np.allclose(rotations.transpose(0,1,3,2) @ rotations, np.eye(3), atol=1.e-10, rtol=0.)
            or np.any(np.linalg.det(rotations) < 0.)):
        raise ValueError("Expected upright proper rotations")
    frames = rotations[:, None, 2:].swapaxes(-2,-1)
    offset = centers[:, :2,None]-centers[:, None,2:]
    position = (frames @ offset[...,None])[...,0]
    axes = frames @ rotations[:, :2,None]
    half = np.broadcast_to(sizes[2:], position.shape)
    if not np.isfinite(half).all() or np.any(half <= 0.):
        raise ValueError("Invalid return")
    return np.ascontiguousarray(np.concatenate((position, axes[..., :2,0], half), axis=-1).reshape(-1,8))


def capture(screen, program, inspect):
    from robot import home_routes
    mj = home_routes.mj
    m, v = screen.m, screen.v
    walls = [w for w in WALLS if w in screen.names]
    ids = [m.geom(k).id for k in (*HANDS, *walls)]
    if (not np.all(m.geom_type[ids] == mj.mjtGeom.mjGEOM_BOX)
            or not np.allclose(m.geom_pos[ids[:2]], REF, atol=1.e-10, rtol=0.)
            or not np.allclose(m.geom_size[ids[:2]], SIZE, atol=1.e-10, rtol=0.)
            or not np.allclose(m.geom_quat[ids[:2]], [1.,0.,0.,0.], atol=1.e-10, rtol=0.)):
        raise ValueError("Prior hardware differs")
    forward, centers, rotations = mj.mj_fwdPosition, [], []
    def record(model, data):
        forward(model, data)
        if model is not m or data is not v:
            raise ValueError("Unexpected screening model")
        centers.append(data.geom_xpos[ids].copy())
        rotations.append(data.geom_xmat[ids].copy())
    with patch.object(mj,"mj_fwdPosition",record):
        result = inspect(screen, program)
    if len(centers) != result["samples"]:
        raise ValueError("Missing screening time")
    table = transform(np.stack(centers), np.stack(rotations), m.geom_size[ids]) if walls else np.empty((0,8))
    return result, walls, table


def measure(case, prior):
    from fable import control, g7
    from robot import home_transfer, home_routes
    original = home_routes.Screen.inspect
    candidates = []
    def tapped(screen, program):
        result, walls, table = capture(screen, program, original)
        candidates.append((program, result, walls, table))
        return result
    request = control.request(case, "E")
    control.install_variant("flatmixed")
    try:
        with patch.object(home_routes.Screen,"inspect",tapped):
            _, selected, info = home_transfer.commands(request)
    finally:
        control.install_variant(None)
    if (info["room_sha256"] != prior["room"] or len(info["stops"]) != prior["tested"]
            or bool(info["executed"]) != bool(prior["executed"])):
        raise ValueError("Different prior search")
    if not info["executed"]:
        if candidates or prior["screen_pair"] is not None:
            raise ValueError("Refusal with trajectory")
        return dict(executed=False, room=prior["room"], walls=[], samples=0), np.empty((0,8))
    (_, hit, walls, table), = [c for c in candidates if c[0] is selected]
    stop = info["stops"][info["selected"]]
    if (hit["pair"] != prior["screen_pair"] or abs(hit["mm"]-prior["screen_mm"]) > 1.e-7
            or abs(stop["mm"]-prior["stop_mm"]) > 1.e-8 or stop["arm"] != prior["arm"]
            or hit != stop["screen"]):
        raise ValueError("Different selected screen")
    return g7.plain(dict(executed=True, room=prior["room"], walls=walls, samples=hit["samples"],
                         hit=hit, arm=stop["arm"], stop_mm=stop["mm"], options=len(info["stops"]))), table


def count(panel):
    return GROUPS["witness"] if panel == "witnesses" else sum(GROUPS.values())


def hashes():
    return {name:sha((ROOT/"cx"/name).read_bytes()) for name in FILES}


def collect(args):
    import mujoco as mj
    if (mj.__version__ != "3.3.7" or os.environ.get("CUDA_VISIBLE_DEVICES") != ""
            or OUT.resolve() != OUT or len(os.sched_getaffinity(0)) != 1):
        raise ValueError("Expected single native worker and local output")
    subset = frozen.activate()
    from fable import g7
    control, source = inputs(args.observations)
    requests = {r["seed"]:r for r in g7.requests()}
    spec = dict(batch=ID, baseline=CHECKPOINT, reference=FABLE, subset=subset, numpy=np.__version__,
                native=mj.__version__, source=source, files=hashes(),
                order=[[s, g] for s,(g,r) in control.items()])
    OUT.mkdir(exist_ok=args.resume)
    manifest = OUT/"manifest.json"
    if args.resume:
        if json.loads(manifest.read_bytes()) != spec:
            raise ValueError("Changed selection or source")
    else:
        store(manifest, spec)
    n = count(args.panel)
    run = uuid4().hex
    store(OUT/f"start-{run}.json", dict(start=now(), panel=args.panel, resume=args.resume,
                                          revision=git("rev-parse","HEAD").decode().strip()))
    for i, (seed, (group, old)) in enumerate(list(control.items())[:n], 1):
        path = OUT/f"{seed}.json"
        if path.exists():
            load_row(seed,group)
            continue
        start, cpu = perf_counter(), process_time()
        summary, table = measure(requests[seed], old)
        target = OUT/f"{seed}-{run}.npy"
        with target.open("xb") as f:
            np.save(f, table, allow_pickle=False)
        store(path, dict(seed=seed, task=old["task"], group=group, run=run, scan=summary,
                         artifact=target.name, sha256=sha(target.read_bytes()),
                         wall=perf_counter()-start, cpu=process_time()-cpu))
        if i%10 == 0 or i==n:
            print(f"{ID} measured {i}/{n}", flush=True)


def load_row(seed, group):
    record = json.loads((OUT/f"{seed}.json").read_bytes())
    artifact = OUT/record["artifact"]
    if (record["seed"] != seed or record["group"] != group or artifact.resolve().parent != OUT
            or artifact.suffix != ".npy" or sha(artifact.read_bytes()) != record["sha256"]):
        raise ValueError("Unmatched route")
    table = np.load(artifact, allow_pickle=False)
    scan = record["scan"]
    if (table.shape != (2*len(scan["walls"])*scan["samples"], 8) or table.dtype != np.float64
            or not np.isfinite(table).all() or (group=="witness" and not len(table))):
        raise ValueError("Incomplete route")
    return record, table


def load(panel):
    manifest = json.loads((OUT/"manifest.json").read_bytes())
    if (manifest["files"] != hashes() or manifest["reference"] != FABLE or manifest["batch"] != ID
            or Counter(g for _,g in manifest["order"]) != GROUPS):
        raise ValueError("Different source")
    rows, data = zip(*(load_row(*r) for r in manifest["order"][:count(panel)]))
    return rows, np.vstack(data), sha(compact(rows).encode())


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--panel", choices=("witnesses","full"), required=True)
    cli.add_argument("--resume", action="store_true")
    cli.add_argument("--observations", type=Path, required=True)
    collect(cli.parse_args())
