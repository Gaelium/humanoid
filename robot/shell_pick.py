"""A guided hand above a free shell. Gravity, the table and the tips are the external loads."""
import time
import numpy as np
import warp as wp

from .ledger import digest,canonical
from .shell import Shell,Operator
from .guide import Guided
from .self_touch import SelfTouch
from .traction import Load
from .weave import device,timing
from .fingers import Score,fabric


@wp.kernel
def plane_clearance(x:wp.array(dtype=wp.vec3d),start:int,z:wp.array(dtype=float)):
    wp.atomic_min(z,0,float(x[start+wp.tid()][2]))


class Upper(Operator):
    def __init__(self,n):
        self.first=n
        self.low=wp.zeros(1,dtype=float)

    def reset(self,s):
        self.low.fill_(1.)

    def after(self,s,i):
        wp.launch(plane_clearance,len(s.x)-self.first,inputs=[s.x,self.first,self.low])

    def score(self,s,m,events):
        d=float(self.low.numpy()[0])-s.c["radius"]
        m.update(upper_clearance_mm=d*1000,upper_touch=bool(d<0.))


def solve(c,row,capture=None):
    assert c["task"]=="pinch" and c["self_collision"] and c["inspect_faces"]
    sheet,x,n=fabric(c)
    group=round(.01/c["dt"])
    steps=round(c.get("duration",5.6)/c["dt"])
    if group%60 or steps%group or abs(group*c["dt"]-.01)>1.e-7:
        raise ValueError("Expected 100 Hz observation groups")
    start=time.perf_counter()
    with device(c,760+len(x)//4+steps//2500) as meter:
        world=Shell(c,sheet,x)
        world.boxes=[(0.,0.,-.020,.5,.4,.020)]
        hand=Guided(c,world,n)
        geometry=[sheet.hash(),world.boxes,[t.__dict__ for t in hand.tips],x[::n].tolist()]
        row["assets_sha256"]=digest(canonical(geometry).encode())
        table=Load(c,sheet)
        contact=SelfTouch(c,world)
        from . import rejection
        operators,prediction=rejection.operators(c,world,table,contact,hand)
        if c.get("layers",1)==2:
            operators.append(Upper(n))
        world.prepare(60,operators)
        np.testing.assert_allclose(hand.poses()[:,:3],hand.initial,atol=1e-7)
        score=Score(c,sheet,x,n)
        witness=None
        if c.get("patch_audit"):
            from .patch_audit import Hold
            witness=Hold(score)
        perf=dict(setup_s=time.perf_counter()-start)
        if capture:
            from .handview import Gallery
            gallery=Gallery(capture,world,hand)
            perf["renderer"]=capture.renderer
        peak=0.
        edge=0.
        with timing(meter,perf):
            for j in range(steps//group):
                if capture and j%5==0:
                    gallery.frame(j*.01,score)
                for _ in range(group//60):
                    world.tick()
                q=world.positions()
                pose=hand.poses()
                if world.high.numpy()[5] or hand.peak.numpy()[10]:
                    break
                score.sample((j+1)*.01,q,pose)
                if witness:
                    witness.capture(j+1,q,pose)
                peak=max(peak,np.max(abs(sheet.strain(q))))
                edge=max(edge,(np.abs(q[:,:2])/[.5,.4]).max())
                if meter and j%5==4:
                    meter.check()
        metrics,events=world.scores()
        if "focus_mm" in c:
            layers=len(x)//n
            metrics["local_grid"]=dict(n_per_layer=n,faces_per_layer=len(sheet.triangles)//layers,
                                       pitch_mm=c["focus_mm"],area_m2=sheet.area/layers,
                                       rest_sha256=sheet.hash())
        if prediction:
            prediction.finish(world,metrics,events)
        count=world.clock.numpy()[0]
        perf.update(steps_s=count/perf["wall_s"],sim_s_per_s=count*c["dt"]/perf["wall_s"])
        if count!=steps:
            events.append("clock")
            metrics.update(stop_s=count*c["dt"])
        if peak>.25 and "strain" not in events:
            events.append("strain")
        if edge>=1.:
            events.append("off_table")
        if not {"clock","solver","carriage"}.intersection(events):
            scores=hand.signals.numpy()
            score.result(scores,hand.peak.numpy(),metrics,events)
            if witness:
                metrics["material_patch"]=witness.finish(sheet,hand)
            metrics.pop("residual_J",None)
            metrics.update(command_peak=hand.rate,edge_strain=peak,board_extent=edge)
        numerical=set(events)-{"slide","contact","lift","second","release","settle","off_table","lower_bite"}
        if "series" in c:
            from .elastic import LIMITS
            numerical.difference_update(LIMITS)
        row.update(metrics=metrics,performance=perf,events=events,outcome="fail" if events else "pass",
                   cause="simulation" if numerical else "mechanical" if events else "none")
