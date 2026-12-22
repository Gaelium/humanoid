"""Independent NumPy route reduction for complete grasp, carry and withdrawal choices."""
import numpy as np

from .co_run import require
from .mug_routes import STEP


def validate(arrays):
    poses,counts,legs,groups = [arrays[k] for k in ("stations","counts","segments","groups")]
    require(poses.shape == (int(counts.sum()),7) and 0 < len(poses) < 1000000 and
            np.all(counts >= 3) and arrays["geometry"].shape == (2,17) and arrays["weight"].shape == (6,))
    require(all(a.dtype == np.float64 and np.isfinite(a).all() for a in
                (poses,arrays["weight"],arrays["geometry"])))
    require(legs[0] == groups[0] == 0 and legs[-1] == len(counts) and groups[-1] == len(legs)-1
            and 0 < len(groups)-1 <= 120 and (len(groups)-1)%3 == 0)
    require(all(a.dtype == np.int32 and a.ndim == 1 for a in (counts,legs,groups)) and
            np.all(np.diff(legs) > 0) and np.all(np.diff(groups) > 0))


def reduce(arrays,ref):
    q,mins = ref["joints"],ref["minimum"]
    starts = np.cumsum(arrays["counts"])-arrays["counts"]
    delta = np.diff(q,axis=1,prepend=q[:,:1])
    delta[:,starts] = 0.
    delta[:,:,3] = (delta[:,:,3]+np.pi)%(2*np.pi)-np.pi
    jump = np.maximum.reduceat(np.abs(delta*arrays["weight"]).max(axis=2),starts,axis=1)
    valid = (mins >= 0.) & (jump <= 4.*STEP+.02)
    paths = np.logical_and.reduceat(valid,arrays["segments"][:-1],axis=1)
    ids = np.arange(paths.shape[1],dtype=np.int32)
    picked = np.minimum.reduceat(np.where(paths,ids,len(ids)),arrays["groups"][:-1],axis=1)
    picked[picked == len(ids)] = -1
    return dict(jump=jump,valid=valid.astype(np.int32),paths=paths.astype(np.int32),picked=picked)


def outcomes(picked):
    require(picked.ndim == 2 and picked.shape[0] == 4 and picked.shape[1]%3 == 0)
    # Proposal first, then arm and elbow, matching the submitted search order.
    paths = picked.reshape(4,-1,3).transpose(1,0,2).reshape(-1,3)
    feasible = np.flatnonzero(np.all(paths >= 0,axis=1))
    return dict(candidates=len(paths),complete_options=int(len(feasible)),
                selected=int(feasible[0]) if len(feasible) else None,
                path_ids=paths[feasible[0]].tolist() if len(feasible) else None)
