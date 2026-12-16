"""cxrigid01. Independent five-millisecond predictions from 64 plate-transfer states.

Read only frozen development inputs. Retain all output states locally,
including any solver or equivalence failures. No program sees a score.
"""
import argparse
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
from time import perf_counter, process_time

import mujoco as mj
import numpy as np

from .reference import ROOT, git
from .worker import compact, store

BATCH = "cxrigid01"
OUT = ROOT/".local/cxjobs"/BATCH
PLATE = ROOT/".local/cxsense/cxplate01"
PHASES = ("Approach", "Reach", "Grip", "Lift", "Transfer", "Land", "Release", "Withdraw")
PADS = ("alpad", "arpad", "blpad", "brpad")
STEPS = 20
REPS = 5
N = len(PHASES)*8


def digest(data):
    return sha256(data).hexdigest()


def indices(phase):
    keep = []
    for name in PHASES:
        idx, = np.nonzero(phase == name)
        if len(idx) < 8 or not np.all(np.diff(idx) == 1):
            raise ValueError("Incomplete or discontinuous phase")
        keep.extend(idx[np.linspace(0, len(idx)-1, 8, dtype=int)])
    if len(set(keep)) != N:
        raise ValueError("Repeated frame")
    return np.asarray(keep)


def states():
    """Validate the exported measurements against the hash-pinned native tape."""
    reference = json.loads((ROOT/"cxsense/cxplate01.json").read_bytes())
    data = (PLATE/"rows.jsonl").read_bytes()
    if reference["rows_sha256"] != digest(data):
        raise ValueError("Different observations")
    row, = [r for r in map(json.loads, data.splitlines()) if r["id"] == "S/native"]
    with (ROOT/"cxsense/cxplate01.csv").open() as f:
        public, = [r for r in csv.DictReader(f) if r["method"] == "S" and r["profile"] == "native"]
    rec = row["readings"]["tape"]
    path = PLATE/"tapes"/rec["file"]
    if (path.resolve() != path or path.parent != PLATE/"tapes" or
            digest(path.read_bytes()) != rec["sha256"] or rec["sha256"] != public["tape_sha256"] or
            row["assets_sha256"] != public["assets_sha256"]):
        raise ValueError("Different control")
    with np.load(path, allow_pickle=False) as tape:
        idx = indices(tape["phase"])
        arrays = {k:np.ascontiguousarray(tape[k][idx]) for k in ("qpos", "qvel", "ctrl")}
        if (not np.allclose(tape["t"][idx], idx/20., atol=1.e-8, rtol=0) or
                not all(np.isfinite(a).all() for a in arrays.values()) or
                len(np.unique(arrays["qpos"], axis=0)) != N):
            raise ValueError("Missing, invalid or identical states")
    return dict(tape=rec["sha256"], xml=row["assets_sha256"], indices=idx.tolist(),
                streams={k:digest(a.tobytes()) for k,a in arrays.items()}), arrays


def model_xml():
    from robot import home_view
    c = dict(task="plate", cell="room", mode="A", seed=610420, camera_mount="right")
    return home_view.initial(c, home_view.environment(c))[3]


def inventory(m):
    return {name:[getattr(m, name)(i).name for i in range(n)]
            for name,n in (("joint",m.njnt), ("actuator",m.nu), ("body",m.nbody), ("geom",m.ngeom))}


def native(m, streams):
    buf = [mj.MjData(m) for _ in range(N)]
    def one():
        cpu = process_time()
        t = perf_counter()
        for i, d in enumerate(buf):
            mj.mj_resetData(m, d)
            for k,v in streams.items():
                getattr(d,k)[:] = v[i]
        t1 = perf_counter()
        for d in buf:
            mj.mj_step(m, d, nstep=STEPS)
        t2 = perf_counter()
        q, v = (np.stack([getattr(d, key) for d in buf]) for key in ("qpos", "qvel"))
        elapsed = perf_counter()-t
        cost = process_time()-cpu
        if any(np.any(d.warning.number) or abs(d.time-.005) > 1.e-8 for d in buf):
            raise RuntimeError("Native warning or incorrect simulation clock")
        return q, v, dict(cpu_s=cost, elapsed_s=elapsed, integrate_s=t2-t1,
                          max_nefc=max(d.nefc for d in buf), contacts=sum(d.ncon for d in buf))
    return one


def features(m, q, v):
    """Evaluate geometry through a common CPU forward pass outside every timed region."""
    d = mj.MjData(m)
    poses = []
    for pos, vel in zip(q, v, strict=True):
        mj.mj_resetData(m, d)
        d.qpos[:] = pos
        d.qvel[:] = vel
        mj.mj_forward(m, d)
        art = d.body("article")
        poses.append(np.concatenate([art.xpos, art.xquat, *(d.geom(k).xpos for k in PADS),
                                     d.joint("object").qvel]))
    return np.stack(poses)


def discrepancy(a, b):
    if a.shape != b.shape or a.shape != (N, 25) or not np.isfinite(a+b).all():
        raise ValueError("Invalid output features")
    delta = b-a
    def norm(p):
        return np.linalg.norm(p, axis=-1)
    s = np.abs((a[:,3:7]*b[:,3:7]).sum(axis=-1)/(norm(a[:,3:7])*norm(b[:,3:7])))
    return dict(plate_mm=1000*norm(delta[:, :3]), angle_deg=np.degrees(2*np.arccos(np.minimum(s, 1.))),
                pad_mm=1000*norm(delta[:,7:19].reshape(N, 4, 3)).max(axis=1),
                linear_m_s=norm(delta[:,19:22]), angular_rad_s=norm(delta[:,22:25]))


LIMITS = dict(plate_mm=.25, angle_deg=.25, pad_mm=.25, linear_m_s=.05, angular_rad_s=.1)


def compare(a, b):
    differences = discrepancy(a, b)
    ok = np.logical_and.reduce([x <= LIMITS[k] for k,x in differences.items()])
    return dict(all_within=bool(np.all(ok)), n=len(ok), within=int(ok.sum()),
                failures=np.flatnonzero(~ok).tolist(), limits=LIMITS,
                peaks={k:float(x.max()) for k,x in differences.items()},
                per_phase={name:int(ok[i*8:(i+1)*8].sum()) for i,name in enumerate(PHASES)})


def run(mode):
    if mode not in ("native", "host", "warp"):
        raise ValueError("Unknown solver")
    if os.environ.get("CUDA_VISIBLE_DEVICES") != ("" if mode != "warp" else "0"):
        raise ValueError("Use the appropriate device guard")
    if mode == "warp" and os.environ.get("CX_GPU_GUARDED") != "1":
        raise ValueError("Unsupervised accelerator")
    if mj.__version__ != ("3.3.7" if mode == "native" else "4.1.0"):
        raise ValueError("Wrong runtime")
    if OUT.resolve() != OUT:
        raise ValueError("Unexpected directory redirection")
    OUT.mkdir(parents=True, exist_ok=True)
    result = OUT/(mode+".json")
    if result.exists():
        raise ValueError("Completed mode already exists")
    start = perf_counter()
    identity, inp = states()
    xml_file = OUT/"fixture.xml"
    if mode == "native":
        xml = model_xml()
        if digest(xml.encode()) != identity["xml"]:
            raise ValueError("Native model differs from tape plant")
        if not xml_file.exists():
            with xml_file.open("x") as f:
                f.write(xml)
    content = xml_file.read_bytes()
    if digest(content) != identity["xml"]:
        raise ValueError("Robot or model changed")
    m = mj.MjModel.from_xml_string(content.decode())
    if (m.opt.timestep != .00025 or m.na != 0 or any(
            inp[k].shape != (N, size) for k,size in (("qpos",m.nq), ("qvel",m.nv), ("ctrl",m.nu)))):
        raise ValueError("Different time step or state dimensions")
    identity.update(topology=digest(compact(inventory(m)).encode()),
                    harness=digest(Path(__file__).read_bytes()), steps=STEPS, repetitions=REPS)
    if mode != "native":
        original = json.loads((OUT/"native.json").read_text())
        if original["identity"] != identity:
            raise ValueError("Cross-version topology or input mismatch")
    if mode == "warp":
        from .rigid_warp import parallel
        one = parallel(m, inp)
    else:
        one = native(m, inp)
    one()
    setup = perf_counter()-start
    states_out, stats = [], []
    for _ in range(REPS):
        q, v, measures = one()
        if not np.isfinite(q).all() or not np.isfinite(v).all():
            raise ValueError("Non-finite motion")
        states_out.append((q.copy(), v.copy()))
        stats.append(measures)
    poses = np.stack([features(m, q, v) for q, v in states_out])
    repeats = [compare(poses[0], p) for p in poses[1:]]
    checks = {}
    for other in (() if mode == "native" else (("native",) if mode == "host" else ("native","host"))):
        base = json.loads((OUT/(other+".json")).read_text())
        raw = OUT/base["data"]
        if base["identity"] != identity or digest(raw.read_bytes()) != base["sha256"]:
            raise ValueError("Reference changed")
        with np.load(raw, allow_pickle=False) as ref:
            checks[other] = [compare(ref["features"][0], p) for p in poses]
    from uuid import uuid4
    data = OUT/(mode+"-"+uuid4().hex+".npz")
    with data.open("xb") as f:
        np.savez_compressed(f, features=poses, pos=np.stack([q for q,v in states_out]),
                            vel=np.stack([v for q,v in states_out]))
    elapsed = float(np.median([t["elapsed_s"] for t in stats]))
    report = dict(batch=BATCH, mode=mode, identity=identity, solver=mj.__version__,
                  revision=git("rev-parse","HEAD").decode().strip(), setup_s=setup,
                  times=stats, reference=checks, repeats=repeats, data=data.name,
                  sha256=digest(data.read_bytes()), median_batch_s=elapsed, rate=N*STEPS/elapsed)
    store(result, report)
    print(mode, report["rate"], {k:[x["within"] for x in vs] for k,vs in checks.items()})


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["native", "host", "warp"])
    run(p.parse_args().mode)
