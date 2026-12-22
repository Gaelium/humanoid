"""Relate grip loss to the measured free edge, actual rigid tip height and nominal support."""
import json
import os
from pathlib import Path
import sys

import numpy as np

from . import cuff_reach
from .co_report import read
from .co_run import require
from .reference import ROOT, sha


def supported(outer, middle, uv):
    """Planar depth within the nominal middle rectangle in mm, in chart coordinates."""
    from cxcloth.transport import frame
    p = np.column_stack([uv, np.zeros(len(uv))])
    p[:,0] -= 500*outer["size"][0]
    xy = (p @ frame(outer["yaw"]).T)[:,:2] + 1000*np.subtract(outer["center"],middle["center"])
    local = xy @ frame(middle["yaw"])[:2,:2]
    return (500*np.array(middle["size"])-np.abs(local)).min(axis=1)


def inspect(name):
    from cxcloth import coupled_frames as frames, transfer
    from cxcloth.transport import frame, barrel
    original = name in cuff_reach.PARENTS.values()
    panel = transfer if original else cuff_reach
    label = f"{panel.BATCH}_{name}_grip"
    folder = ROOT/"cxcloth/results"
    with panel.configured():
        data = frames.scene(name,"grip")
        raw = read(folder/(label+".json"))
        report = json.loads(raw)
        require(sha(raw) == data.report_sha256)
        # Grip records predate each complete transfer. Do not read later steps.
        a = data.a
        chart = a.sheets[-1].vertices
        outer = a.stack.layers[-1]
        basis = frame(outer["yaw"])
        l = 500*outer["size"][0]
        on_edge = np.abs(1000*chart[:,0]+l) < 1.e-7
        uv = 1000*chart[on_edge,:2].copy()
        uv[:,0] += l
        pad = [a.m.geom(k+"nose") for k in ("al","ar")]
        require(all(np.allclose(g.size[:2], [.002,.032], rtol=0, atol=1.e-12) for g in pad))
        ids = [g.id for g in pad]
        aisle = np.abs(uv[:,1]) <= 32.
        inside = supported(outer, a.stack.layers[1], uv)
        require(aisle.sum() >= 6 and inside.shape == (on_edge.sum(),))
        rows = []

        def sample(tick, poses, cloth, stats, loads):
            if not 40000 <= tick <= 47200:
                return
            pose = poses[ids]
            axis = pose[:,3:].reshape(2,3,3)[:,:,2]
            centers = 1000*(pose[:,:3]-a.origin)@basis
            centers[:,0] += l
            z, lowest = barrel(centers, axis, 2.)
            edge = 1000*(cloth[-len(chart):][on_edge]-a.origin)@basis
            edge[:,0] += l
            rows.append(dict(tick=tick, gap_x_mm=float(centers[0,0]-centers[1,0]-4),
                             nose_uv=centers[:,:2].tolist(), low_mm=lowest.tolist(), mid_mm=z.tolist(),
                             edge_u=edge[aisle,0].tolist(), edge_z=edge[aisle,2].tolist(),
                             mean_tick_N=loads[:,0].tolist()))

        rec = frames.verify(data,sample)
        markers = json.loads(read(folder/(label+"_audit.json")))
        require(len(rows) == 46 and rows[0]["tick"] == 40000 and rows[-1]["tick"] == 47200
                and rec["frames"] == 296 and all(rec[k] == markers[k] for k in rec))
        return dict(source=sha(raw), film=rec["geometry_and_statistics_sha256"], samples=rows,
                    edge_v=uv[aisle,1].tolist(), nominal_inside=inside[aisle].tolist(),
                    interference_tick=report["interference_tick"])


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/gpu")
    if len(sys.argv) == 1:
        cool.MODULES += ("cx.cuff_edge",)
        sys.argv[1:] = ["--light","cx.cuff_edge","checked"]
        cool.main()
    else:
        require(sys.argv[1:] == ["checked"])
        result = {name:inspect(name) for name in ("short1","long1","reachshort","reachlong")}
        print(json.dumps(dict(rows=result, dynamics_steps=0, source=sha(read(Path(__file__)))),
                         sort_keys=True, allow_nan=False))
