"""cxik01. Export actual G7 single-arm grasp proposals to one neutral pose array.

The experimental control uses the frozen Fable 9824e71 PickPlace generator.
Densification uses the straight approach directions in cx.motion. This is
a feasibility filter before collision queries, not an execution planner.
"""
from itertools import product
import json
import os
from pathlib import Path
from uuid import uuid4

import numpy as np

from .frozen import activate
from .motion import moves
from .panel import PLAN
from .reference import FABLE, ROOT, git, sha
from .worker import store

BATCH = "cxik01"
OUT = ROOT/".local/cxjobs"/BATCH
STEP = .006
CAP = 128
GROUPS = tuple(product("ab", (1, -1)))


def lines(skill, kin, skills):
    """Sample without regard to the reach, collision or success of a candidate."""
    d = skill.room
    origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
    goal0, theta = skills.goal_pose(d)
    options = {}
    for goal in skill.placements(origin, goal0):
        for g in skill.grasps(origin, goal, theta):
            put = skills.moved_grasp(g.tcp, origin, goal, theta)
            for kind, endpoint in enumerate((g.tcp, put)):
                for displacement in moves(kin, endpoint, 0.):
                    start = endpoint.copy()
                    start[:3] += displacement
                    for shift in skill.stops():
                        base = d["drive"]+shift
                        key = np.r_[start, endpoint, base].astype("<f8").tobytes()
                        if key not in options:
                            options[key] = (start, endpoint, base, kind)
    return list(options.values())


def densify(candidates):
    """Constant yaw, pitch, roll and base per approach, exactly as in the scalar search."""
    if not candidates:
        raise ValueError("Empty candidate list")
    samples = np.linspace(0, len(candidates)-1, min(CAP, len(candidates)), dtype=int)
    groups, counts, kind = [], [], []
    for i in samples:
        start, end, bx, label = candidates[i]
        delta = end-start
        if np.any(delta[3:] != 0) or not np.isfinite(start+end+bx).all():
            raise ValueError("Expected a fixed, finite approach")
        n = max(2, int(np.ceil(np.linalg.norm(delta[:3])/STEP)))
        along = np.linspace(0., 1., n+1)
        q = start + along[:, None]*delta
        groups.append(np.column_stack((q, np.full(n+1, bx))))
        counts.append(n+1)
        kind.append(label)
    return np.vstack(groups), np.asarray(counts, np.int32), np.asarray(kind, np.int32)


def geometry(arms):
    """Two groups of immutable double-precision parameters, identical across rooms."""
    return np.stack([np.r_[a.side, a.link, a.shoulder, a.x0, a.offset, a.lower, a.upper]
                     for a in (arms["a"], arms["b"])])


def identity():
    return {n:sha((ROOT/"cx"/n).read_bytes())
            for n in ("ik_panel.py", "ik_warp.py", "ik_bench.py", "IK.md", "motion.py")}


def assemble():
    import mujoco as mj
    if mj.__version__ != "3.3.7" or os.environ.get("CUDA_VISIBLE_DEVICES") != "":
        raise ValueError("Use checkpoint CPU guard")
    fingerprint = activate()
    from fable import g7, kin, skills
    from robot import home_domain
    requests = {r["seed"]:dict(r, mode="M") for r in g7.requests()}
    poses, counts, kinds, rooms = [], [], [], []
    params = None
    for seed in PLAN:
        request = requests[seed]
        skill = g7.skill_for(request, home_domain.conditions(request), {})
        spec = geometry(skill.w.arms)
        if params is not None and not np.array_equal(params, spec):
            raise ValueError("Arm dimensions changed")
        params = spec
        candidates = lines(skill, kin, skills)
        q, lengths, labels = densify(candidates)
        poses.append(q)
        counts.append(lengths)
        kinds.append(labels)
        rooms.append(dict(seed=seed, task=request["task"], proposals=len(candidates),
                          lines=len(lengths), stations=len(q), grips=int((labels == 0).sum())))
    return dict(stations=np.vstack(poses), counts=np.concatenate(counts),
                kind=np.concatenate(kinds), geometry=params), rooms, fingerprint


def validate(arrays, rooms):
    p, n, k, g = [arrays[key] for key in ("stations", "counts", "kind", "geometry")]
    if (set(arrays) != {"stations", "counts", "kind", "geometry"} or
            p.shape != (sum(r["stations"] for r in rooms), 7) or g.shape != (2, 17)
            or p.dtype != np.float64 or g.dtype != np.float64 or not np.isfinite(p).all()
            or not np.isfinite(g).all() or g[:, 0].tolist() != [1., -1.]
            or not np.all(g[:, 5:11] < g[:, 11:17]) or np.any(g[:, 1] <= 0)
            or k.shape != n.shape or n.shape != (sum(r["lines"] for r in rooms),)
            or k.dtype != np.int32 or n.dtype != np.int32 or n.sum() != len(p) or np.any(n < 3)
            or not np.isin(k, (0, 1)).all() or [r["seed"] for r in rooms] != list(PLAN)):
        raise ValueError("Invalid proposal panel")


def read():
    meta = json.loads((OUT/"panel.json").read_bytes())
    path = OUT/meta["data"]
    if (OUT.resolve() != OUT or path.resolve().parent != OUT or path.suffix != ".npz"
            or meta["sha256"] != sha(path.read_bytes()) or meta["source"] != identity()
            or meta["batch"] != BATCH or meta["fable"] != FABLE):
        raise ValueError("Different inputs, software or configuration")
    with np.load(path, allow_pickle=False) as data:
        arrays = dict(data)
    validate(arrays, meta["rooms"])
    return arrays, meta


def main():
    if OUT.resolve() != OUT or (OUT/"panel.json").exists():
        raise ValueError("Completed or redirected panel")
    arrays, rooms, fingerprint = assemble()
    validate(arrays, rooms)
    OUT.mkdir(parents=True, exist_ok=True)
    target = OUT/("panel-"+uuid4().hex+".npz")
    with target.open("xb") as f:
        np.savez(f, **arrays)
    meta = dict(batch=BATCH, rooms=rooms, data=target.name, sha256=sha(target.read_bytes()),
                revision=git("rev-parse","HEAD").decode().strip(), fable=FABLE, frozen=fingerprint,
                source=identity())
    store(OUT/"panel.json", meta)
    print(BATCH, len(rooms), len(arrays["counts"]), len(arrays["stations"]))


if __name__ == "__main__":
    main()
