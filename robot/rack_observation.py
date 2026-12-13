"""F40g. Observe only the dish state before the original rack-out update."""
from collections import Counter
import numpy as np
import mujoco as mj
from . import appliance


def law(c):
    """Higher-priority ceramic parameters. Preserve the original MJCF string for the control."""
    x=c.get("outbound")
    if x is None:
        return 'condim="4"'
    if x not in (0.,.10,.50) or c["model"]!="cycle" or c["task"]!="unload":
        raise ValueError("Unknown rolling challenge")
    return 'condim="6"'


def resistance(c):
    if c.get("outbound") is None:
        return ".0001"
    return f'{c["outbound"]*.001:.10g}'


class Record:
    def __init__(self,c,m,v,source):
        if c["task"]!="unload" or c["mode"] not in ("E","A") or not c.get("inspect"):
            raise ValueError("Use a tracked rack return")
        self.c=c
        self.m=m
        self.v=v
        self.origin=source[0]
        self.basket=v.body("rack")
        self.plate=v.body("dish")
        self.disk=m.geom("ceramic").id
        self.deck=m.geom("rack").id
        self.left=m.geom("wellstop-1").id
        self.right=m.geom("wellstop1").id
        self.every=round(.01/m.opt.timestep)
        self.trace=[]
        self.vel=np.zeros(6)
        self.contacts=Counter()
        self.first={}
        self.last=None
        self.completed=False
        self.deck_velocity=np.zeros(6)

    def state(self,t):
        v=self.v
        mj.mj_objectVelocity(self.m,v,mj.mjtObj.mjOBJ_BODY,self.plate.id,self.vel,0)
        # Match the two body transforms used for the original observation.
        mj.mj_objectVelocity(self.m,v,mj.mjtObj.mjOBJ_BODY,self.basket.id,self.deck_velocity,0)
        rack=appliance.STROKE+self.basket.xpos[0]-appliance.RACK[0]
        world=self.plate.xpos[0]-self.origin
        relative=world-rack
        speed=self.vel[3]-self.deck_velocity[3]
        roll=self.vel[1]*self.c["radius"]
        codes=0
        for i,(a,b) in enumerate(v.contact.geom):
            if a!=self.disk and b!=self.disk:
                continue
            contact=v.contact[i]
            if contact.efc_address<0:
                continue
            other=b if a==self.disk else a
            key=self.m.geom(int(other)).name
            codes|={self.deck:1,self.left:2,self.right:4}.get(other,8)
            self.first.setdefault(key,t)
            code=(key,int(contact.dim),round(float(contact.friction[3])*1000.,7))
            self.contacts[code]+=1
        return [t,1000.*rack,1000.*world,1000.*relative,1000.*self.plate.xpos[2],
                1000.*self.deck_velocity[3],1000.*speed,1000.*roll,1000.*(speed-roll),codes]

    def sample(self,i,t):
        if not self.completed and i%(self.every*(5 if t<30.-1.e-7 else 1))==0:
            self.trace.append(self.state(t))
            self.last=i

    def finish(self,i,t,observed,stages,events,row):
        if self.completed:
            raise ValueError("Duplicate observation")
        self.completed=True
        if i!=self.last:
            self.trace.append(self.state(t))
        c=self.c
        z=np.asarray(self.trace)
        rack,dish,relative=z[-1,1:4]
        correction=observed["correction_mm"][0]
        size=observed["reference_radius"]
        checks=observed.get("checks",{})
        expected=4 if c["outbound"] is None else 6
        flags=events.copy()
        actual=[list(pair)+[n] for pair,n in sorted(self.contacts.items())]
        if not actual or any(dim!=expected for name,dim,length,count in actual):
            flags["contact_dimension"]=t
        if expected==6 and any(abs(length-max(.010,c["outbound"]))>1.e-6 for name,dim,length,count in actual):
            flags["rolling_length"]=t
        if abs(rack+relative-dish)>.01 or (c["mode"]=="E" and abs(dish-correction)>.01):
            flags["decomposition"]=t
        if set(stages)!={"dooropen","rackout"}:
            flags["prefix_stages"]=t
        depth=checks.get("rackout",{}).get("frame_sha256")
        m=dict(correction_mm=observed["correction_mm"],center_error_mm=observed["center_error_mm"],
               reference_radius=size,stages=stages,rack_mm=rack,plate_mm=dish,relative_mm=relative,
               sensing_mm=correction-dish,check_s=t,checked_frame=depth,trace=self.trace,
               contacts=actual,first_contact_s=self.first,relative_min_mm=z[:,3].min(),
               relative_max_mm=z[:,3].max(),peak_rack_mm_s=max(abs(z[:,5])),
               rackout=observed["jaw_schedule"]["rackout"])
        row.update(metrics=m,events=list(flags),event_s=flags)

    def complete(self,t,stages,events,row):
        if not self.completed:
            raise ValueError("Missing rack observation")
        # The last 240 ms still contribute to original final stage scores.
        flags=dict(row["event_s"],**events)
        metrics=row["metrics"]
        metrics.update(stages=stages,duration_s=t)
        row.update(events=list(flags),event_s=flags,outcome="fail" if flags else "pass",
                   cause="simulation" if flags else "none")
