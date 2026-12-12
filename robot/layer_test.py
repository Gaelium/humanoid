"""Slip metrology. The upper acceleration is a calibration force, never used for gripping."""
import time

import numpy as np
import warp as wp

from .ledger import digest,canonical
from .fingers import fabric
from .textile import rectangle,Sheet
from .shell import Shell,Operator
from .traction import Load
from .self_touch import SelfTouch
from .weave import device,timing


def theory(t,ramp,accel,mu):
    if not 0<=mu<accel:
        raise ValueError("Expected release within the ramp")
    t=np.asarray(t)
    phase=np.maximum(0.,np.minimum(t,ramp)-ramp*mu/accel)
    tail=np.maximum(0.,t-ramp)
    return 9.81*(accel/ramp*(phase**3/6.+.5*phase**2*tail)+.5*(accel-mu)*tail**2)


@wp.kernel
def accelerate(clock:wp.array(dtype=int),dt:float,ramp:float,target:float,n:int,mass:wp.array(dtype=float),
               force:wp.array(dtype=wp.vec3)):
    i=wp.tid()+n
    force[i]+=wp.vec3(mass[i]*target*9.81*wp.min(1.,float(clock[0]+1)*dt/ramp),0.,0.)


@wp.kernel
def measure_bottom(x:wp.array(dtype=wp.vec3d),start:int,low:wp.array(dtype=float)):
    wp.atomic_min(low,0,float(x[start+wp.tid()][2]))


class Pull(Operator):
    def __init__(self,start):
        self.start=start
        self.low=wp.zeros(1,dtype=float)

    def reset(self,s):
        self.low.fill_(1.)

    def before(self,s,i):
        wp.launch(accelerate,len(s.x)-self.start,inputs=[s.clock,s.dt,s.c["ramp_s"],s.c["accel"],
                  self.start,s.mass,s.force])

    def after(self,s,i):
        wp.launch(measure_bottom,len(s.x)-self.start,inputs=[s.x,self.start,self.low])

    def score(self,s,m,events):
        z=self.low.numpy()[0]-s.c["radius"]
        m.update(upper_clearance_mm=1000*z)
        if s.c.get("long") and z<0:
            events.append("plane_touch")


def geometry(c):
    sheet,x,n=fabric(c)
    if not c.get("long"):
        return sheet,x,n
    size=np.asarray(c["size"])+[.13,.02]
    nx,ny=np.rint((np.array(c["mesh"])-1)*size/np.array(c["size"])).astype(int)+1
    low=rectangle((nx,ny),size)
    ix=len(low.vertices)
    ref=np.vstack([low.vertices,sheet.vertices[n:]])
    tri=np.vstack([low.triangles,sheet.triangles[len(sheet.triangles)//2:]+(ix-n)])
    start=low.vertices+x[0]-.01*np.array([1.,1.,0.])
    return Sheet(ref,tri),np.vstack([start,x[n:]]),ix


def solve(c,row,capture=None):
    assert c["layers"]==2 and c["task"]=="layer"
    sheet,x,n=geometry(c)
    row["assets_sha256"]=digest(canonical([sheet.hash(),x[::n].tolist()]).encode())
    group=round(.01/c["dt"])
    steps=round(c["duration"]/c["dt"])
    if steps%group or group%60:
        raise ValueError("Sample grid mismatch")
    start=time.perf_counter()
    with device(c,660+len(x)//4) as meter:
        s=Shell(c,sheet,x)
        table=Load(dict(c,task="pinch"),sheet)
        layers=SelfTouch(c,s)
        s.prepare(60,[table,layers,Pull(n)])
        perf=dict(setup_s=time.perf_counter()-start)
        bottom=sheet.mass_fraction[:n]/sheet.mass_fraction[:n].sum()
        cm=sheet.mass_fraction[n:]/sheet.mass_fraction[n:].sum()
        tr=[]
        with timing(meter,perf):
            for j in range(steps//group):
                for _ in range(group//60):
                    s.tick()
                p=s.positions()-x
                tr.append([(j+1)*group*s.dt,cm@p[n:,0],bottom@p[:n,0],cm@p[n:,2],bottom@p[:n,2]])
                if j%5==4 and meter:
                    meter.check()
                if s.high.numpy()[5]:
                    break
        count=s.clock.numpy()[0]
        perf.update(steps_s=count/perf["wall_s"],sim_s_per_s=count*s.dt/perf["wall_s"])
        m,events=s.scores()
        if count!=steps:
            events.append("clock")
        if "solver" not in events:
            t,top,low,z1,z0=np.array(tr).T
            expected=theory(t,c["ramp_s"],c["accel"],c["layer_mu"])
            err=1000*np.max(abs(top-expected))
            drift=1000*np.max(abs(low))
            m.update(motion_mm=1000*top[-1],target_mm=1000*expected[-1],
                     error_mm=err,bottom_mm=drift,trace=tr)
            if err>1.:
                events.append("layer_travel")
            if drift>=1.:
                events.append("layer_drag")
            if m["strain"]>.05 and "strain" not in events:
                events.append("strain")
            if m["vf_N"]==0:
                events.append("disconnected")
        row.update(metrics=m,performance=perf,events=events,outcome="fail" if events else "pass",
                   cause="simulation" if events else "none")
