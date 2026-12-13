"""Two measured boundary points for cloth-only validation. No robot contact here."""
import time
from typing import Any
from . import reduction
import numpy as np
import warp as wp

from .ledger import digest
from .motion_test import score
from .shell import Operator,Shell
from .textile import markers,rectangle,resample,marker_indices
from .weave import device,timing


@wp.kernel
def external(clock:wp.array(dtype=int),ends:wp.array2d(dtype=wp.vec3d),sub:int,last:int,
             dt:float,x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),
             f:wp.array(dtype=Any),mass:wp.array(dtype=float),
             high:wp.array(dtype=float),total:wp.array2d(dtype=wp.vec3),high_control:wp.array(dtype=float)):
    i=wp.tid()
    gravity=mass[i]*wp.vec3(0.,0.,-9.81)
    if i==0 or i==last:
        j=clock[0]//sub
        r=clock[0]%sub
        side=wp.where(i==0,0,1)
        a=ends[j,side]
        b=ends[j+1,side]
        target=a+(b-a)*(wp.float64(r+1)/wp.float64(sub))
        velocity=wp.vec3((target-x[i])/wp.float64(dt))
        load=reduction.read(f,i)+gravity
        reaction=(mass[i]/dt)*(velocity-v[i])-load
        wp.atomic_max(high,side,wp.length(reaction))
        total[j,side]=total[j,side]+reaction/float(sub)
        v[i]=velocity
        reduction.clear(f,i)
    else:
        reduction.add(f,i,gravity,high_control)


@wp.kernel
def observe(clock:wp.array(dtype=int),sub:int,x:wp.array(dtype=wp.vec3d),
            nodes:wp.array(dtype=int),history:wp.array2d(dtype=wp.vec3d)):
    if (clock[0]+1)%sub==0:
        k=wp.tid()
        history[clock[0]//sub,k]=x[nodes[k]]


@wp.kernel
def diagnose(tick:wp.array(dtype=int),dt:float,v:wp.array(dtype=wp.vec3),
             force:wp.array(dtype=Any),mass:wp.array(dtype=float),
             first:wp.array(dtype=int),peak:wp.array(dtype=float),guard:float,last:int):
    i=wp.tid()
    step=tick[0]
    predicted=v[i]+(dt/mass[i])*reduction.read(force,i)
    if not wp.isfinite(predicted):
        wp.atomic_min(first,1,step)
    else:
        speed=wp.length(predicted)
        if speed>=guard:
            wp.atomic_min(first,0,step)
        if float(step)*dt<.05 and not (i==0 or i==last):
            wp.atomic_max(peak,0,speed)
        if i==0 or i==last:
            wp.atomic_max(peak,1,speed)


class Boundary(Operator):
    def __init__(self,ends,ids,sub,group,initial_check=False):
        self.group=group
        self.ends=wp.array(ends,dtype=wp.vec3d)
        self.sub=sub
        self.last=int(ids[0,-1])
        self.ids=wp.array(ids.ravel(),dtype=int)
        self.out=wp.zeros((len(ends)-1,ids.size),dtype=wp.vec3d)
        self.total=wp.zeros((len(ends)-1,2),dtype=wp.vec3)
        self.high=wp.zeros(2,dtype=float)
        self.initial_check=initial_check
        if initial_check:
            self.first=wp.zeros(2,dtype=int)
            self.peak=wp.zeros(2,dtype=float)

    def reset(self,s):
        for a in (self.out,self.total,self.high):
            a.zero_()
        if self.initial_check:
            self.first.fill_(2147483647)
            self.peak.zero_()

    def before(self,s,i):
        wp.launch(external,len(s.x),inputs=[s.clock,self.ends,self.sub,self.last,s.dt,
                  s.x,s.v,s.force,s.mass,self.high,self.total,s.high])
        if self.initial_check:
            wp.launch(diagnose,len(s.x),inputs=[s.clock,s.dt,s.v,s.force,s.mass,
                      self.first,self.peak,s.c.get("safety_speed",10.),self.last])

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
    setup=time.perf_counter()
    check=None
    signature=raw+sheet.hash()
    if "initial_state" in c:
        from .initial_sheet import prepare
        initial,check=prepare(sheet,initial,ids,c)
        signature+=digest(initial.astype("<f8").tobytes())
    row["assets_sha256"]=digest(signature.encode())
    with device(c,650+len(initial)//5) as meter:
        boundary=Boundary(values[:,0,[0,-1]],ids,sub,group,check is not None)
        world=Shell(c,sheet,initial)
        ops=[]
        if "rest_sign" in c:
            from .rest_torque import Rest
            ops.append(Rest(world,values[0]))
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
        if check is not None:
            speed,nan=[None if k==2147483647 else int(k) for k in boundary.first.numpy()]
            early,driver=boundary.peak.numpy()
            check.update(speed_step=speed,nonfinite_step=nan,early_m_s=early,
                         measured_drive_m_s=np.linalg.norm(np.diff(values[:,0,[0,-1]],axis=0),
                                                          axis=2).max()*120,
                         driver_m_s=driver,overflow=bool(world.high.numpy()[6]))
            if not check["valid"]:
                events.append("initial_shape")
            if speed is not None:
                events.append("initial_speed" if speed*c["dt"]<.05 else "excess_speed")
            if "solver" in events and nan is None and speed is not None:
                # The historic generic solver flag also represents a velocity stop.
                m.pop("nonfinite",None)
            if nan is not None:
                events.append("nonfinite")
            m["startup"]=check
        perf.update(steps_s=count/perf["wall_s"],sim_s_per_s=count*c["dt"]/perf["wall_s"])
        m.update(total_intervals=len(source)-1,unused_intervals=len(source)-1-length,
                 duration_s=count*c["dt"],initial_strain=abs(sheet.strain(initial)).max())
        if count!=length*sub:
            events.append("clock")
        pred=boundary.out.numpy()
        if not np.isfinite(pred).all():
            if "nonfinite" not in events:
                events.append("nonfinite")
        elif not {"clock","solver"}.intersection(events):
            stats,extra=score(values,pred)
            m.update(stats)
            if c.get("decompose"):
                from .marker_error import analyze
                m.update(residual=analyze(values,pred,c["size"],stats["rmse_mm"]))
            events.extend(extra)
        row.update(metrics=m,performance=perf,events=events,
                   outcome="fail" if events else "pass",cause="simulation" if events else "none")
