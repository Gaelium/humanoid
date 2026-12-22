"""Locate lost opposition on the changed mug using four saved 20 Hz records.

This is a post-run geometry check. No simulation step, controller input or new score.
First recorded Lift is a proxy for the unsaved exact take time. The original
high-rate tip, drift and contact decisions remain authoritative.
"""
import json
import os
from pathlib import Path
import sys
import tempfile

import mujoco as mj
import numpy as np

from . import mug_return, replay, twin, twin_read
from .co_report import read
from .co_run import require
from .reference import ROOT, sha

CARRY = ("Lift", "Transfer", "Place")


def carry(phase):
    """Only summarize the contiguous single-arm interval before Release."""
    phase = np.asarray(phase)
    require(phase.ndim == 1 and all(p in phase for p in CARRY))
    ticks = np.flatnonzero(np.isin(phase, CARRY))
    require(ticks[0] > 0 and ticks[-1]+1 < len(phase) and
            phase[ticks[0]-1] == "Grip" and phase[ticks[-1]+1] == "Release" and
            np.all(np.diff(ticks) == 1) and
            [p for i,p in enumerate(phase[ticks]) if i == 0 or p != phase[ticks[i-1]]] == list(CARRY))
    return ticks


def split(offset, rotation):
    """Resolve TCP movement in the mug frame without confusing it with tilt.

    offset = H.T @ (mug origin - TCP), rotation = mug.R.T @ H.
    Transport the movement of the origin in the hand by the current orientation.
    Rotate the original offset as a second term. The two signed vectors add.
    """
    require(offset.ndim == 2 and offset.shape[1] == 3 and len(offset) and
            rotation.shape == (len(offset), 3, 3) and np.isfinite(offset).all() and
            np.isfinite(rotation).all() and
            np.max(abs(rotation @ rotation.transpose(0, 2, 1) - np.eye(3))) < 1.e-9 and
            np.max(abs(np.linalg.det(rotation)-1.)) < 1.e-9)
    moved = -np.einsum("nij,nj->ni", rotation, offset-offset[0])
    turned = -(rotation-rotation[0]) @ offset[0]
    return moved, turned


def pose(m, z, arm):
    require(arm in ("a","b") and z["qpos"].shape[1] == m.nq)
    state = mj.MjData(m)
    obj, tcp = state.body("article"), state.site(arm+"tcp")
    geoms = set(np.flatnonzero(m.body_rootid[m.geom_bodyid] == m.body("article").id))
    support = {i for i in range(m.ngeom) if m.geom(i).name in ("surface","draining_board","basin")}
    pads = {m.geom(arm+s+"pad").id for s in "lr"}
    require(geoms and support and len(pads) == 2 and not (geoms & (support | pads)))
    ticks = carry(z["phase"])
    local, hand, turn, rows = [], [], [], []
    for i in ticks:
        q = z["qpos"][i]
        state.qpos[:] = q
        mj.mj_fwdPosition(m, state)
        error = float(np.linalg.norm(obj.xpos-z["item"][i])*1000)
        require(not state.warning.number.any() and np.array_equal(state.qpos, q) and error <= .5)
        adjacent = set()
        for c in state.contact:
            if c.efc_address < 0 or c.exclude:
                continue
            a,b = map(int,c.geom)
            if a in geoms:
                adjacent.add(b)
            if b in geoms:
                adjacent.add(a)
        h = tcp.xmat.reshape(3,3)
        r = obj.xmat.reshape(3,3)
        delta = (tcp.xpos-obj.xpos)*1000.
        local.append(delta @ r)
        hand.append(-delta @ h)
        turn.append(r.T @ h)
        rows.append(dict(time_s=float(z["t"][i]), phase=str(z["phase"][i]),
                         support=bool(adjacent & support), pads=len(adjacent & pads),
                         height_mm=float(1000.*(obj.xpos[2]-z["item"][0,2])),
                         reconstruction_mm=error))
    delta = np.asarray(local)-local[0]
    moved,turned = split(np.array(hand),np.array(turn))
    require(np.max(abs(moved+turned-delta)) < 1.e-8)
    for d,xyz,move,rot in zip(rows,delta,moved,turned,strict=True):
        d.update(proxy_mm=float(np.linalg.norm(xyz)),axial_mm=float(xyz[2]),
                 transverse_mm=float(np.linalg.norm(xyz[:2])),
                 origin_motion_mm=float(np.linalg.norm(move)),rotation_term_mm=float(np.linalg.norm(rot)))
    return rows


def summary(rows):
    def first(test):
        return next((d for d in rows if test(d)), None)
    def peak(group):
        return max(group,key=lambda d:d["proxy_mm"],default=None)
    place = [r for r in rows if r["phase"]=="Place"]
    touch = first(lambda d:d["phase"]=="Place" and d["support"])
    return dict(samples=len(rows),start=rows[0],last=rows[-1],
                first_above_8=first(lambda d:d["proxy_mm"]>8.),
                first_pad_loss=first(lambda d:d["pads"]<2),
                landing=touch,airborne_place=peak(d for d in place if touch is None or
                                                 d["time_s"] < touch["time_s"]),
                by_phase={p:dict(peak=peak(d for d in rows if d["phase"]==p),
                                 fewer_than_two_pads=sum(d["phase"]==p and d["pads"]<2 for d in rows),
                                 sample_count=sum(d["phase"]==p for d in rows)) for p in CARRY},
                max_reconstruction_mm=max(d["reconstruction_mm"] for d in rows))


def compare(cell):
    old = mug_return.original(cell)
    published = read(ROOT/("cx/results/cxplace03_"+cell+".json"))
    action = json.loads(published)
    end, = twin.BASE.glob("mug"+cell+"-*/end.json")
    path = end.parent
    guard, result = twin_read.measured(path)
    key, ctl, work = mug_return.decision(cell,live=False)
    require(result["cell"]==cell and result["name"]=="mug"+cell and result["batch"]==mug_return.BATCH
            and not result["human_interventions"] and key==result["decision"]
            and action == dict(**result,guard=guard,baseline=ctl["baseline"],control=work["control"])
            and action["baseline"]["tape"]==old["tape"]["sha256"])
    raw = read(path/"observation.json")
    require(sha(raw)==action["observation"])
    new = json.loads(raw)["raw"]
    require(new["initial_sha256"]==old["initial_sha256"] and new["image_sha256"]==old["image_sha256"])
    pair = {}
    for method,src,row,tape in (("S",ROOT/".local/cxsense/cxview02",old,old["tape"]),
                                ("integrated",path,new,action["tape"])):
        z = replay.unpack(src,dict(tape=tape,duration=row["duration"]))
        with tempfile.NamedTemporaryFile(dir=ROOT/".local/cxcloth",suffix=".mjb") as f:
            f.write(z["model"].tobytes())
            f.flush()
            m = mj.MjModel.from_binary_path(f.name)
        x = row["metrics"]
        pair[method] = dict(tape=tape["sha256"], frames=tape["frames"],notes=row["notes"],
                            events=row["events"],drift_mm=x["drift_mm"],first_loss=x["first_loss"],
                            carry_fraction=x["carry_fraction"],release_event_s=row["event_s"].get("slip"),
                            **summary(pose(m,z,row["notes"]["arm"])))
    return dict(cell=cell,action_sha256=sha(published),methods=pair)


if __name__=="__main__":
    from . import cool
    require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
            os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv" and
            mj.__version__=="3.3.7")
    if not sys.argv[1:]:
        cool.MODULES += ("cx.mug_hold",)
        sys.argv[1:] = ["--light","cx.mug_hold","read"]
        cool.main()
    else:
        require(sys.argv[1:]==["read"])
        print(json.dumps(dict(batch=mug_return.BATCH,source=sha(read(Path(__file__))),
                              method="20 Hz geometry from first recorded Lift, no scoring change",
                              rows=[compare(c) for c in mug_return.CELLS],
                              native=mj.__version__,additional_task_rows=0,dynamics_steps=0),
                         allow_nan=False,indent=2))
