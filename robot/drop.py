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
        if capture:
            from .sheetfilm import Studio,camera
            studio=Studio(capture,world)
            perf.update(renderer=capture.renderer)
            interval=round(1/(c["dt"]*capture.fps*c.get("slow",1)))
            if interval%per or steps%interval or not np.isclose(interval*c["dt"]*capture.fps*c.get("slow",1),1.):
                raise ValueError("Capture requires aligned steps")
        with timing(meter,perf):
            for i in range(steps//per):
                if capture and (i*per)%interval==0:
                    x=world.positions()
                    z=(c["radius"]-t.probes(x,shape)[:,2])*1000
                    h=world.high.numpy()
                    views=[camera([.54,0.,-.01],-143,31,.54),
                           camera([.338,-.108,-.012],180,4,.109)]
                    images=studio.render(x,views)
                    vals=dict(left=z[0],right=z[1],strain=100*h[2],low=min(x[:,2])*1000)
                    fields=[("Sag at −108","left","mm",3),("Sag at +108","right","mm",3),
                            ("Peak strain","strain","%",25),("Low point","low","mm",None)]
                    capture.composite(images,i*per*c["dt"],vals,fields,f'{shape[0]*shape[1]:,} vertices')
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
