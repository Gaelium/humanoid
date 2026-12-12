"""Unsupported leading-edge deformation over the robot finger reliefs."""
import time

import numpy as np

from . import textile as t
from .ledger import digest,canonical
from .weave import World,device,timing


def solve(c,row,capture=None):
    size=(.48,.36)
    shape=c["mesh"]
    sheet=t.rectangle(shape,size,c.get("diagonal","alternate"))
    start=sheet.vertices+np.array([.32,-.18,c["radius"]+c["drop"]])
    boxes=t.table(c["slot"],c.get("end",.410))
    row["assets_sha256"]=digest(canonical([sheet.hash(),boxes,start[0].tolist()]).encode())
    setup=time.perf_counter()
    with device(c,550+len(start)//7) as meter:
        world=World(c,sheet,start,boxes=boxes)
        per=c.get("group",6)
        world.prepare(per)
        steps=round(c["duration"]/c["dt"])
        if steps%per or not np.isclose(steps*c["dt"],c["duration"]):
            raise ValueError("Non-integral time grid")
        perf=dict(setup_s=time.perf_counter()-setup)
        with timing(meter,perf):
            for i in range(steps//per):
                world.tick()
                if meter and (i+1)%20==0:
                    meter.wp.synchronize_device(meter.dev)
                    meter.check()
        metrics,events=world.scores()
        perf.update(steps_s=steps/perf["wall_s"],sim_s_per_s=steps*c["dt"]/perf["wall_s"])
        if "solver" not in events:
            x=world.positions()
            change=t.probes(x,shape)[:,2]-c["radius"]
            absolute=abs(change).max()
            shift=np.linalg.norm(t.probes(x-start,shape)[:,:2],axis=1).max()
            if absolute>.003:
                events.append("edge")
            if metrics["end_speed95_m_s"]>.05:
                events.append("settle")
            if not metrics["support_pairs"]:
                events.append("unsupported")
            if np.max(abs(x-start))<1e-6:
                events.append("static")
            metrics.update(edge_mm=change*1000,xy_mm=shift*1000,
                           leading_mm=x[:shape[1],2]*1000,high_mm=x[:,2].max()*1000,
                           low_mm=x[:,2].min()*1000,end_support_mm=t.signed_box_distances(x,boxes).min()*1000)
        row.update(metrics=metrics,performance=perf,events=events,
                   outcome="fail" if events else "pass",cause="simulation" if events else "none")
