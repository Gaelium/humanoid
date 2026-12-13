"""Read-only force decomposition for guided cloth, immediately before integration."""
from typing import Any
import numpy as np
import warp as wp
from . import reduction
from .shell import Operator


@wp.kernel
def checkpoint(force:wp.array(dtype=Any),slot:int,part:wp.array2d(dtype=wp.vec3)):
    i=wp.tid()
    part[slot,i]=reduction.read(force,i)


@wp.kernel
def predict(clock:wp.array(dtype=int),dt:float,limit:float,
            x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),mass:wp.array(dtype=float),
            force:wp.array(dtype=Any),part:wp.array2d(dtype=wp.vec3),
            step:wp.array(dtype=int),maximum:wp.array(dtype=float),
            first:wp.array(dtype=int),state:wp.array2d(dtype=wp.vec3)):
    i=wp.tid()
    total=reduction.read(force,i)
    # Use the same expression as shell.move.
    velocity=v[i]+(dt/mass[i])*total
    speed=wp.length(velocity)
    finite=wp.isfinite(velocity) and wp.isfinite(speed)
    if not finite:
        wp.atomic_min(first,1,clock[0])
    elif speed>=limit:
        wp.atomic_min(first,0,clock[0])
    # Stop changing this vertex's entry at its own first rejection.
    if maximum[i]<limit and (not finite or speed>maximum[i]):
        maximum[i]=wp.where(finite,speed,limit)
        step[i]=clock[0]
        state[0,i]=wp.vec3(x[i])
        state[1,i]=v[i]
        state[2,i]=velocity
        state[3,i]=part[0,i]
        state[4,i]=part[1,i]-part[0,i]
        state[5,i]=part[2,i]-part[1,i]
        state[6,i]=total-part[2,i]


class Stage(Operator):
    def __init__(self,part,index):
        self.part=part
        self.index=index

    def before(self,s,i):
        wp.launch(checkpoint,len(s.x),inputs=[s.force,self.index,self.part])


class Record(Operator):
    def __init__(self,s):
        n=len(s.x)
        self.part=wp.zeros((3,n),dtype=wp.vec3)
        self.step=wp.zeros(n,dtype=int)
        self.maximum=wp.zeros(n,dtype=float)
        self.first=wp.zeros(2,dtype=int)
        self.state=wp.zeros((7,n),dtype=wp.vec3)
        self.limit=s.c.get("safety_speed",10.)

    def stages(self,table,contact,hand):
        return [Stage(self.part,0),table,Stage(self.part,1),contact,Stage(self.part,2),hand,self]

    def reset(self,s):
        self.first.fill_(2147483647)
        self.step.fill_(-1)
        self.maximum.fill_(-1.)

    def before(self,s,i):
        wp.launch(predict,len(s.x),inputs=[s.clock,s.dt,self.limit,s.x,s.v,s.mass,s.force,
                  self.part,self.step,self.maximum,self.first,self.state])

    def finish(self,s,m,events):
        speed,nan=[None if x==2147483647 else int(x) for x in self.first.numpy()]
        peak=self.maximum.numpy()
        step=self.step.numpy()
        least=min((x for x in (speed,nan) if x is not None),default=None)
        if least is None:
            valid=(peak==peak.max())
            least=int(step[valid].min())
        else:
            valid=(peak>=self.limit)
            if "solver" not in events:
                raise ArithmeticError("Diagnostic disagrees with the integrator guard")
        i=int(np.flatnonzero(valid & (step==least))[0])
        row=dict(speed_step=speed,nonfinite_step=nan,limit_m_s=self.limit,step=least,vertex=i,
                 t_s=least*s.dt,mass_mg=float(s.mass.numpy()[i])*1.e6)
        x,v,u,internal,table,contact,hand=self.state.numpy()[:,i].astype(float)
        if np.isfinite(self.state.numpy()[:,i]).all():
            row.update(point_mm=x*1000.,prior_m_s=v,proposed_m_s=u,speed_m_s=np.linalg.norm(u),
                       internal_N=internal,table_gravity_N=table,self_N=contact,hand_N=hand)
        if nan is None and speed is not None and "overflow" not in events:
            # Only disambiguate the historic label when all stored arrays are finite.
            if all(np.isfinite(a.numpy()).all() for a in (s.x,s.v,s.high)):
                m.pop("nonfinite",None)
                row["velocity_rejected"]=True
        m["prediction"]=row


def operators(c,world,table,contact,hand):
    if not c.get("observe_rejection"):
        return [table,contact,hand],None
    if c.get("watch_contact"):
        from .edge_watch import Region
        trace=Region(world,hand)
    elif "watch_vertex" in c:
        from .watch_vertex import Watch
        trace=Watch(world)
    else:
        trace=Record(world)
    return trace.stages(table,contact,hand),trace
