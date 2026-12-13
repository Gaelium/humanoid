"""Collision screen for a short list of whole-robot reference programs.

The search never steps dynamics, reads a rollout, moves a target or relaxes a score.
The sampled sweep can miss interference. Report the actual monitored contacts too.
"""
import mujoco as mj
import numpy as np

from . import home_room,home_motion as motion,home_domain as domain
from .home_layout import FURNITURE
from .ledger import canonical,digest


class Screen:
    margin=.004

    def __init__(self,c,p):
        b,m,v,_,_=home_room.build(c,p)
        self.m,self.v=m,v
        self.kind=c["task"]
        self.q=m.jnt_qposadr[[m.joint(n).id for n in b.names]]
        self.pad=m.jnt_qposadr[[m.joint(t+s).id for t in "ab" for s in "lr"]]
        self.weight=m.jnt_qposadr[[m.joint(t+"weight").id for t in "ab"]]
        self.offset=1.44 if b.low_return else 1.63
        self.x=m.joint("chassis").qposadr[0]
        self.robot=m.body_rootid[m.geom_bodyid]==m.body("base").id
        self.object=m.body_rootid[m.geom_bodyid]==m.body("article").id
        self.static=(~self.robot)&(~self.object)
        self.static[m.geom("floor").id]=False
        # Change the margin only in this planning copy.
        m.geom_margin[self.static]=self.margin
        if self.kind in FURNITURE:
            self.static[self.object]=True
            self.static[m.geom("bar").id]=False
            self.opening=v.joint("opening").qpos
        self.finger=np.array([m.geom(i).name[1:] in
                              ("lpad","rpad","lstrip","rstrip","lnose","rnose")
                              for i in range(m.ngeom)])
        self.names=[m.geom(i).name for i in range(m.ngeom)]

    def inspect(self,p):
        # Exact stage endpoints plus samples spaced at most 75 ms apart.
        m,v=self.m,self.v
        t=np.unique(np.r_[p.path.t,np.linspace(0.,p.duration,int(np.ceil(p.duration/.075))+1)])
        request=np.stack([p.sample(i)[0] for i in t])
        poses=request[:,1:].reshape(-1,2,6)
        q,_=motion.project(poses,p.d)
        start=p.path.t[p.names.index("Grip")]
        end=p.path.t[p.names.index("Release")]
        opening=motion.contact(p.scene)[1]
        grip={"a":np.array([True,True,False,False]),"b":np.array([False,False,True,True]),
              "ab":np.ones(4,bool),"":np.zeros(4,bool)}
        seen=0
        worst=self.margin
        first=pair=None
        column=0 if getattr(p,"primary","a")=="a" else 1
        for j,time in enumerate(t):
            v.qpos[self.x]=request[j,0]
            v.qpos[self.q]=q[j].ravel()
            v.qpos[self.weight]=self.offset-q[j,:,0]
            i=min(len(p.names)-1,int(np.searchsorted(p.path.t,time,side="right"))-1)
            # Keep the wide pose on approach. Approximate seated fingers when carrying.
            v.qpos[self.pad]=.5*np.where(grip[p.grips[i]],opening,p.gap)
            if self.kind in FURNITURE:
                if time<start:
                    self.opening[0]=0.
                elif self.kind=="cupboard":
                    self.opening[0]=motion.ANGLE if time>=end else poses[j,column,3]
                else:
                    self.opening[0]=motion.PULL if time>=end else p.scene["x"]-poses[j,column,0]
            mj.mj_fwdPosition(m,v)
            near=self.margin
            witness=None
            for (a,b),dist in zip(v.contact.geom,v.contact.dist):
                if self.robot[b]:
                    a,b=b,a
                if not self.robot[a]:
                    continue
                if (self.static[b] or (time<start and self.object[b] and
                                       not self.finger[a] and self.kind not in FURNITURE)):
                    if dist<near:
                        near=dist
                        witness=[self.names[a],self.names[b]]
            if witness:
                if first is None:
                    first=time
                seen+=1
                if near<worst:
                    worst=near
                    pair=witness
        return dict(mm=1000.*worst,counts=seen,pair=pair,first_s=first,samples=len(t))


def options(d):
    k=d["item"]
    # Include a more distant stop so an elbow can straighten in a narrow aisle.
    offsets=list(dict.fromkeys((*domain.offsets(d),-round(min(.167,d["drive"]-.035),7))))
    can_switch=k in ("drawer","cupboard","cup","mug","shelf","spoon","block","sink","rack")
    fit=k in ("cup","mug","shelf","block","scrubber","palmbrush","sink","rack")
    # Original grasp first. A new side or a lower grip is used only after a conflict.
    for delta in offsets:
        for altered in ((False,True) if fit else (False,)):
            for arm in ("ab" if can_switch else "a"):
                yield dict(shift=delta,primary=arm,fit=altered)


def paths(settings,d):
    # Try the original vertical program on the rack before the
    # inclined approach. On a circular lip, test a short set of grip
    # directions against the fixed shifts and the actual room.
    if settings.get("carrier"):
        if d["item"]=="rack":
            for opt in options(d):
                yield opt,{"clearance":False}
            for opt in options(d):
                if not opt["fit"]:
                    for steep,a in ((True,0.),(False,0.),(False,-.785),(False,.785)):
                        yield opt,dict(azimuth=a,steep=steep)
            return
        if d["item"] in ("bowl","plate"):
            for opt in options(d):
                for azimuth in (-motion.TURN*.5,0.,motion.TURN*.5,-motion.TURN):
                    yield opt,{"azimuth":azimuth}
            return
    for opt in options(d):
        yield opt,{}


def choose(settings,d,faults):
    screen=None
    trials=[]
    best=None
    for opt,extra in paths(settings,d):
        if d.get("fixed_stop") and opt["shift"]:
            continue
        z=dict(settings,room=domain.shift(d,opt["shift"]),primary=opt["primary"],fit=opt["fit"])
        z.update(extra)
        p=motion.make(z)
        issues=faults(p)
        history=dict(mm=opt["shift"]*1000,arm=opt["primary"],fit=opt["fit"],flags=issues)
        if settings.get("carrier"):
            history.update(extra)
            history.update(path="confined" if z["clearance"] else "vertical")
        trials.append(history)
        if issues:
            continue
        if screen is None:
            screen=Screen(z,p)
        hit=screen.inspect(p)
        history["screen"]=hit
        rank=(hit["mm"],-hit["counts"])
        if best is None or rank>best[0]:
            best=rank,z,p,len(trials)-1
        if hit["pair"] is None:
            break
    chosen=None
    if best is not None:
        _,z,p,chosen=best
    return z,p,dict(stops=trials,selected=chosen,room_sha256=digest(canonical(d).encode()),
                    time_s=p.duration,executed=chosen is not None)
