"""Two guided hands folding a bare, unpinned article. No board mechanism."""
import time
from hashlib import sha256
import numpy as np

from .ledger import digest,canonical
from .fingers import fabric,tips
from .shell import Shell
from .traction import Load
from .self_touch import SelfTouch
from .guide import Guided
from .weave import device,timing
from .fold_path import check,plan,times
from .fold_score import Score

NUMERICAL={"patch_observer","self_penetration","face_into_hand","support_penetration","rigid_overlap",
           "clock","solver","carriage","overflow","stale","strain","raster","finger_penetration"}


def solve(c,row,capture=None):
    assert c["self_collision"] and c["inspect_faces"] and c["layers"]==1
    sheet,x,n=fabric(c)
    execute(c,row,capture,sheet,x,n,Score(c,sheet,x),check(c),times(c)["duration"],plan)


def execute(c,row,capture,sheet,x,n,score,mask,duration,motion,*,panel=None):
    """Every stage shares the live solver, contact state and all integrator clocks."""
    group=round(.01/c["dt"])
    steps=round(duration/c["dt"])
    if steps%group or group%60 or abs(steps*c["dt"]-duration)>1.e-6:
        raise ValueError("Sampling grid incompatible with the fold")
    start=time.perf_counter()
    with device(c,980+len(x)//3+steps//1300) as meter:
        world=Shell(c,sheet,x)
        world.boxes=[(0.,0.,-.020,.30,.40,.020)]
        hand=Guided(c,world,n,command=motion(c),claws=tips(c)*2)
        geometry=[sheet.hash(),world.boxes,[t.__dict__ for t in hand.tips],digest(x.astype("<f8").tobytes())]
        if panel is not None:
            geometry.append(panel.assembly_key())
        row["assets_sha256"]=digest(canonical(geometry).encode())
        if not mask["feasible"]:
            row.update(metrics=mask,events=["reference"],outcome="fail",cause="planning")
            return
        floor=Load(dict(c,task="pinch"),sheet)
        contact=SelfTouch(c,world)
        from .rejection import operators
        sequence,prediction=operators(c,world,floor,contact,hand)
        if panel is not None and c["sewn"]:
            from .stitches import Seams
            sequence.insert(0,Seams(c,panel.pattern,world,hand))
        world.prepare(60,sequence)
        perf=dict(setup_s=time.perf_counter()-start)
        if capture:
            if panel is None:
                from .fold_view import Gallery
            else:
                from .garment_view import Gallery
            gallery=Gallery(capture,world,hand)
            perf["renderer"]=capture.renderer
        track=sha256() if c.get("trace_digest") else None
        observations=0
        gather=None
        if c.get("gather_probe"):
            from .fold_gather import Gather
            gather=Gather(c,score)
        with timing(meter,perf):
            for j in range(steps//group):
                if capture and j%5==0:
                    gallery.frame(j*.01,score)
                for _ in range(group//60):
                    world.tick()
                q=world.positions()
                if world.high.numpy()[5] or hand.peak.numpy()[10]:
                    break
                pose=hand.poses()
                if track is not None:
                    track.update(q.astype("<f8",copy=False).tobytes())
                    track.update(pose.astype("<f8",copy=False).tobytes())
                    observations+=1
                score.observe((j+1)*.01,q,pose,world)
                if gather is not None:
                    gather.observe(j+1,q,pose)
                if meter and j%5==4:
                    meter.check()
        m,events=world.scores()
        if prediction:
            prediction.finish(world,m,events)
        count=world.clock.numpy()[0]
        perf.update(steps_s=count/perf["wall_s"],sim_s_per_s=count*c["dt"]/perf["wall_s"])
        m.update(reference=mask,duration_s=count*c["dt"])
        if track is not None:
            m.update(state_sha256=track.hexdigest(),trace_samples=observations)
        if count!=steps:
            events.append("clock")
        if not {"clock","solver","carriage"}.intersection(events):
            score.result(world,hand,m,events)
            if gather is not None:
                m["gather"]=gather.record(hand.signals.numpy())
        row.update(metrics=m,performance=perf,events=events,outcome="fail" if events else "pass",
                   cause="simulation" if NUMERICAL.intersection(events) else "mechanical" if events else "none")
