"""Check wet pinch retention under a steady gravity load, with a failed-grip control."""
import mujoco as mj
import numpy as np

from .ledger import digest
from .machine import Servo
from .monitor import Monitor
from .sink import build, DIRTY, PARK


def solve(c,row,capture=None):
    if capture is not None:
        raise ValueError("Use the full sink experiment for footage")
    b,m,v,xml,path,when=build(c)
    row["assets_sha256"]=digest(xml.encode())
    servo=Servo(b,m,v)
    mon=Monitor(b,m,v,servo)
    plate=v.body("dish")
    tcp=v.site("btcp").xpos
    pads={m.geom("b"+k+"pad").id:i for i,k in enumerate("lr")}
    item=m.geom("ceramic").id
    allowed={(p,item) for p in pads}
    wrench=np.zeros(6)
    history=[]
    gap=slip=peak=0.
    end=when["lift"]+40
    n=round(.005/b.dt)
    support=True
    for i in range(round(end/b.dt)):
        t=i*b.dt
        if t+1e-7>=servo.next:
            xyz=path.at(min(t,when["lift"]))[0]
            drive=np.clip(1200*(.032-v.qpos[servo.gap_q]),-12.,12.)
            if t>=1.05:
                drive[2:]=-min(1.,.15+(t-1.05)/.22)*b.d.squeeze
            servo.drive([PARK,[*xyz,0,0,0]],close=drive)
        mj.mj_step(m,v)
        if i%n:
            continue
        if v.time<t:
            row.update(outcome="fail",cause="simulation",events=["solver"],metrics=dict(instability_s=t))
            return
        pairs=mon.sample(t,n*b.dt,allowed)
        load=np.zeros(2)
        supported=False
        for j,(a,g) in enumerate(pairs):
            if a in pads and g==item:
                mj.mj_contactForce(m,v,j,wrench)
                load[pads[a]]+=wrench[0]
            elif item in (a,g):
                supported=True
        pose=plate.xmat.reshape(3,3).T@(tcp-plate.xpos)
        if t<=1.50:
            ref=pose
            acquired=min(load)>1
        else:
            slip=np.linalg.norm(pose-ref)
            peak=max(peak,slip)
            mon.flag("slip",slip>.01)
            mon.flag("grip",min(load)<.5,.05)
            if t>=when["lift"]:
                lift=plate.xpos[2]-DIRTY[2]-c["radius"]
                history.append((t,slip,lift,*load))
                mon.flag("support",supported)
                mon.flag("lift",lift<.13)
                support &= min(load)>.5 and not supported
    h=np.array(history)
    mon.flag("acquire",not acquired)
    mon.finish(row,dict(min_normal_N=h[:,3:].min(axis=0),
               weaker_median_N=np.median(np.min(h[:,3:],axis=1)),
               held=support,slip_mm=peak*1000,final_mm=h[-1,1]*1000,
               late_mm=(h[-1,1]-h[round(10/(n*b.dt)),1])*1000,
               minimum_lift_mm=h[:,2].min()*1000,duration_s=end,
               grip_ratio=2*b.d.squeeze*c["mu"]/(c["mass"]*9.81)))
