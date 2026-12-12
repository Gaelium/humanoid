"""Two measured boundary points for cloth-only validation. No robot contact here."""
import time
import numpy as np
import warp as wp

from .ledger import digest
from .motion_test import score
from .shell import Operator,Shell
from .textile import markers,rectangle,resample
from .weave import device,timing


@wp.kernel
def external(clock:wp.array(dtype=int),ends:wp.array2d(dtype=wp.vec3d),sub:int,last:int,
             dt:float,x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),
             f:wp.array(dtype=wp.vec3),mass:wp.array(dtype=float),
             high:wp.array(dtype=float),total:wp.array2d(dtype=wp.vec3)):
    i=wp.tid()
    load=f[i]+mass[i]*wp.vec3(0.,0.,-9.81)
    if i==0 or i==last:
        j=clock[0]//sub
        r=clock[0]%sub
        side=wp.where(i==0,0,1)
        a=ends[j,side]
        b=ends[j+1,side]
        target=a+(b-a)*(wp.float64(r+1)/wp.float64(sub))
        velocity=wp.vec3((target-x[i])/wp.float64(dt))
        reaction=(mass[i]/dt)*(velocity-v[i])-load
        wp.atomic_max(high,side,wp.length(reaction))
        total[j,side]=total[j,side]+reaction/float(sub)
        v[i]=velocity
        load=wp.vec3()
    f[i]=load


@wp.kernel
def observe(clock:wp.array(dtype=int),sub:int,x:wp.array(dtype=wp.vec3d),
            nodes:wp.array(dtype=int),history:wp.array2d(dtype=wp.vec3d)):
    if (clock[0]+1)%sub==0:
        k=wp.tid()
        history[clock[0]//sub,k]=x[nodes[k]]


def marker_indices(shape,layout):
    stride=[]
    for n,m in zip(shape,layout):
        if n<m or m<2 or (n-1)%(m-1):
            raise ValueError("Marker nodes must coincide")
        stride.append((n-1)//(m-1))
    return np.arange(np.prod(shape),dtype=np.int32).reshape(shape)[::stride[0],::stride[1]].copy()


class Boundary(Operator):
    def __init__(self,ends,ids,sub,group):
        self.group=group
        self.ends=wp.array(ends,dtype=wp.vec3d)
        self.sub=sub
        self.last=int(ids[0,-1])
        self.ids=wp.array(ids.ravel(),dtype=int)
        self.out=wp.zeros((len(ends)-1,ids.size),dtype=wp.vec3d)
        self.total=wp.zeros((len(ends)-1,2),dtype=wp.vec3)
        self.high=wp.zeros(2,dtype=float)

    def reset(self,s):
        for a in (self.out,self.total,self.high):
            a.zero_()

    def before(self,s,i):
        wp.launch(external,len(s.x),inputs=[s.clock,self.ends,self.sub,self.last,s.dt,
                  s.x,s.v,s.force,s.mass,self.high,self.total])

    def after(self,s,i):
        if (i+1)%self.group==0:
            wp.launch(observe,len(self.ids),inputs=[s.clock,self.sub,s.x,self.ids,self.out])

    def score(self,s,m,events):
        a=self.total.numpy().astype(float)
        m.update(driver_peak_N=self.high.numpy(),driver_frame_peak_N=np.linalg.norm(a,axis=2).max(axis=0),
                 driver_mean_weight_N=a[:,:,2].sum(axis=1).mean())


def solve(c,row,capture=None):
    if capture:
        raise ValueError("Keep source trajectories local. No camera export for this test.")
    source,raw=markers(c["trial"])
    length=c.get("frames") or len(source)-1
    values=source[:length+1]
    if length<60 or len(values)!=length+1 or not np.isfinite(values).all():
        raise ValueError("Incomplete measurement")
    sub=round(1/(c["dt"]*120))
    group=50
    if sub%group or abs(c["dt"]*120*sub-1)>1.e-8 or group%c.get("refit",5):
        raise ValueError("Boundary clock mismatch")
    shape=c["mesh"]
    ids=marker_indices(shape,values.shape[1:3])
    sheet=rectangle(shape,c["size"],c.get("diagonal","alternate"))
    initial=resample(values[0],shape).reshape(-1,3)
    row["assets_sha256"]=digest((raw+sheet.hash()).encode())
    setup=time.perf_counter()
    with device(c,650+len(initial)//5) as meter:
        boundary=Boundary(values[:,0,[0,-1]],ids,sub,group)
        world=Shell(c,sheet,initial)
        ops=[]
        if c["self_collision"]:
            from .self_touch import SelfTouch
            ops.append(SelfTouch(c,world))
        ops.append(boundary)
        world.prepare(group,ops)
        perf=dict(setup_s=time.perf_counter()-setup)
        with timing(meter,perf):
            for i in range(length):
                for _ in range(sub//group):
                    world.tick()
                if (i+1)%6==0:
                    high=world.high.numpy()
                    if meter:
                        meter.check()
                    if high[5]:
                        break
        m,events=world.scores()
        count=world.clock.numpy()[0]
        perf.update(steps_s=count/perf["wall_s"],sim_s_per_s=count*c["dt"]/perf["wall_s"])
        m.update(total_intervals=len(source)-1,unused_intervals=len(source)-1-length,
                 duration_s=count*c["dt"],initial_strain=abs(sheet.strain(initial)).max())
        if count!=length*sub:
            events.append("clock")
        pred=boundary.out.numpy()
        if not np.isfinite(pred).all():
            events.append("nonfinite")
        elif not {"clock","solver"}.intersection(events):
            stats,extra=score(values,pred)
            m.update(stats)
            events.extend(extra)
        row.update(metrics=m,performance=perf,events=events,
                   outcome="fail" if events else "pass",cause="simulation" if events else "none")
