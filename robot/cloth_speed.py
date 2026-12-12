"""Isolated rest integration for a matched flex load. Run time is outside physical scores."""
import mujoco as mj
import numpy as np

from . import thirds
from .ledger import digest
from .machine import Servo


def solve(c,row,capture=None):
    b,m,v,xml,motion=thirds.build(c)
    row["assets_sha256"]=digest(xml.encode())
    servo=Servo(b,m,v)
    initial=v.flexvert_xpos.copy()
    events=[]
    peak=move=constraints=iters=0
    total=0.
    count=0
    for i in range(round(.5/b.dt)):
        if v.time+1e-8>=servo.next:
            servo.drive(motion.command(0.),close=motion.jaws(0.,servo.gap()))
        mj.mj_step(m,v)
        if not np.isfinite(v.qpos).all() or v.time<i*b.dt:
            events.append("solver")
            break
        count+=1
        move=max(move,np.max(np.linalg.norm(v.flexvert_xpos-initial,axis=1)))
        peak=max(peak,np.max(abs(v.flexedge_length/m.flexedge_length0-1)))
        constraints=max(constraints,v.nefc)
        iters=max(iters,np.max(v.solver_niter))
        total+=np.max(v.solver_niter)
    if peak>.25:
        events.append("strain")
    if move>.003:
        events.append("shift")
    row.update(outcome="fail" if events else "pass",events=events,
               cause="simulation" if events else "none",
               metrics=dict(steps=count,displacement_mm=move*1000,strain=peak,
               dofs=m.nv,max_constraints=constraints,peak_iterations=iters,mean_iterations=total/max(count,1)))
