"""One free chassis and a shared kitchen with no state resets across actions."""
from bisect import bisect_right
from dataclasses import dataclass
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import home,home_layout as layout,home_motion as motion,home_room as room,instruments
from .ledger import digest
from .monitor import Monitor
from .wrist_load import on_path


def scenario(mode="M",dt=.00025):
    c=layout.trial("drawer",mode,x=.54,z=.654)
    d=c["room"]
    block=dict(layout.nominal("block"),x=d["x"]+.136,y=-.021,z=d["z"]-.075,yaw=.03)
    cup=dict(layout.nominal("cup"),x=.678,y=.227,z=d["z"]+.161)
    return dict(c,task="Kitchen sequence",maneuver="arc",sequence=[block,cup],
                dt=dt,start_label="One approach  /  three actions  /  no resets")


def renamed(xml,prefix):
    root=ET.fromstring(xml)
    for n in root.iter():
        if "name" in n.attrib:
            n.set("name",prefix+n.get("name"))
    return ET.tostring(root,encoding="unicode")


def kitchen(c):
    d=c["room"]
    block,cup=c["sequence"]
    x=d["x"]+d["drive"]
    y=d["y"]
    z=d["z"]
    scene=room.room(d)+room.furnishing(d)
    top=f'<geom name="lintel"'
    scene=scene.replace(top,f'<geom name="surface" priority="2" friction="{d["floor_mu"]} .003 .0001"')
    # Add rails and a back to the drawer. The declared inertia already includes the shell.
    drawer=room.article(d)
    walls=room.block("rear_rail",(.289,0.,-.034),(.008,.232,.049),room.MINT,mass=0.)
    for i in (-1,1):
        walls+=room.block("side_rail"+str(i),(.178,i*.225,-.034),(.103,.007,.049),room.MINT,mass=0.)
    drawer=drawer.replace("</body>",walls+"</body>")
    # Static cabinet trim, floor and wall contacts stay live for the whole take.
    for sign in (-1,1):
        scene+=room.block("pilaster"+str(sign),(x+.078,y-.095+.342*sign,.268),
                          (.014,.021,.268),room.EDGE)
    scene+=room.block("backsplash",(d["wall"]+d["drive"]-.009,y-.095,z+.301),
                      (.009,.40,.14),room.CREAM)
    return scene+drawer+renamed(room.article(block),"small_")+renamed(room.article(cup),"cup_")


@dataclass
class Action:
    plan:motion.Program
    prefix:str
    target:np.ndarray
    start:float=0.

    @property
    def item(self):
        return self.plan.c["room"]["item"]

    @property
    def end(self):
        return round(self.start+self.plan.duration,6)

    def begin(self,mon):
        d=self.plan.c["room"]
        t=home.Task(mon,d,self.plan,self.prefix+"article",self.prefix,self.start)
        t.goal[:]=self.target+[d["drive"],0.,0.]
        if self.prefix:
            t.support={mon.m.geom("surface").id}
        return t


def continue_from(action,d,tag):
    p=motion.Program(dict(action.plan.c,room=d))
    p.primary=tag
    p.start(action.plan.poses)
    p.base=action.plan.base
    p.rows[0][1]=p.base
    return p


def programs(c):
    d=c["room"]
    block,cup=c["sequence"]
    # Expected motion follows the drawer reference. No readback of actual object motion.
    d2=dict(block,x=block["x"]-motion.PULL)
    one=Action(motion.make(c),"",motion.destination(d)[0])
    p=continue_from(one,d2,"b")
    grab=motion.contact(p.scene)[0]
    grab[2]+=c.get("tray_raise",0.)
    target=np.array([.664,-.176,cup["z"]])
    put=grab.copy()
    put[:3]=target+[0.,0.,grab[2]-d2["z"]]
    above=grab.copy()
    above[2]=put[2]+.102
    stand=np.array([.317,.235,1.019,0.,motion.DOWN,0.])
    # Stay clear of the drawer handle before rolling the now empty wrist.
    p.add("Clear",2.58,{"a":motion.moved(p.poses[0],z=.254)})
    p.add("Fold wrist",2.14,{"a":stand,"b":above})
    p.add("Descend",3.42,{"b":grab})
    p.add("Grip",1.88,grip="b")
    p.add("Lift",3.42,{"b":above},"b")
    p.add("Transfer",2.47,{"b":motion.moved(put,z=.102)},"b")
    p.add("Place",1.65,{"b":put},"b")
    p.add("Release",1.46)
    p.add("Withdraw",1.68,{"b":motion.moved(put,z=.095)})
    p.add("Settle",.48)
    two=Action(p.finish(),"small_",target,one.end)
    p=continue_from(two,cup,"a")
    grab,approach,transfer,put=[x for _,x in motion.targets(p.scene)]
    p.add("Park B",2.7,{"b":np.array([.312,-.24,.969,0.,motion.DOWN,0.])})
    p.add("Align",2.72,{"a":approach})
    p.add("Descend",1.55,{"a":grab})
    p.add("Grip",1.70,grip="a")
    p.add("Lift",1.55,{"a":approach},"a")
    p.add("Transfer",2.27,{"a":transfer},"a")
    p.add("Place",1.55,{"a":put},"a")
    p.add("Release",1.25)
    p.add("Withdraw",1.68,{"a":motion.moved(put,z=.095)})
    p.add("Settle",.47)
    three=Action(p.finish(),"cup_",motion.destination(cup)[0],two.end)
    return one,two,three


def build(c):
    actions=programs(c)
    b=room.mobile(c,actions[0].plan)
    b.bodies.append(kitchen(c))
    m,v,xml=b.create()
    return b,m,v,xml,actions

def run(c,row,capture):
    b,m,v,xml,actions=build(c)
    row["assets_sha256"]=digest(xml.encode())
    checks=[a.plan.check for a in actions]
    if not all(q["feasible"] for q in checks):
        row.update(outcome="fail",metrics={"programs":checks},events=["reference"],
                   event_s={"reference":0.},cause="reference")
        return
    servo=instruments.loop(b,m,v,c)
    mon=Monitor(b,m,v,servo)
    metrics={"programs":checks,"initial_sha256":home.state_hash(v),"actions":[]}
    guides=mon.center_recorder(metrics)
    frames=0
    sample=round(.005/b.dt)
    ends=[a.end for a in actions]
    def phase_at(t):
        a=actions[min(len(actions)-1,bisect_right(ends,round(t,7)))]
        return a.item+" "+a.plan.phase(round(t-a.start,7))
    total=round(ends[-1]/b.dt)
    wrist=on_path(servo,c,total,phase_at)
    def other_centers():
        return np.array([v.body(name+"article").xpos.copy() for name in ("small_","cup_")])
    before=other_centers()
    for index,a in enumerate(actions):
        task=a.begin(mon)
        plan=a.plan
        start=round(a.start/b.dt)
        last=round(a.end/b.dt)
        first=home.state_hash(v)
        old=set(mon.events)
        for i in range(start,last):
            t=i*b.dt
            local=round(t-a.start,7)
            if t+1e-7>=servo.next:
                phase,poses,x,vel,closed=plan.at(local)
                forces=tuple(-plan.effort if tag in closed else None for tag in "aabb")
                servo.drive(poses,x,vel,close=instruments.Jaws(plan.gap*.5,force=forces))
            guides.before()
            wrist.drive.update(i)
            mj.mj_step(m,v)
            wrist.sample()
            guides.observe(t)
            if i%sample:
                continue
            if v.time<t or not np.isfinite(v.qpos).all():
                row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],
                           event_s={"solver":t},cause="simulation")
                return
            pairs=mon.sample(t,sample*b.dt,task.allowed)
            values=task.sample(local,sample*b.dt,phase,closed,pairs)
            if capture and t+1e-7>=frames/capture.fps:
                home.film(capture,task,t,values,str(index+1)+"   "+a.item.title()+"   /   "+phase)
                frames+=1
        result=task.result()
        after=other_centers()
        displacement=np.linalg.norm(after-before,axis=1)
        # A loose item should move with the drawer and stay put after transfer.
        if index==0:
            moved=after[0]-before[0]+np.array([task.opening()*.001,0.,0.])
            result["tray_relative_mm"]=home.norm(moved)*1e3
            if home.norm(moved)>.008:
                task.failures["tray_slip"]=a.end
        if displacement[0 if index==2 else 1]>.008:
            task.failures["neighbor"]=a.end
        before=after
        for event,when in task.failures.items():
            mon.events[a.item+"_"+event]=when
        result.update(item=a.item,begin_s=a.start,end_s=a.end,
                      initial_sha256=first,final_sha256=home.state_hash(v),
                      observed_events=sorted(set(mon.events)-old),free_centers_mm=after*1000.)
        metrics["actions"].append(result)
    metrics.update(final_sha256=home.state_hash(v),open_end_mm=v.joint("opening").qpos[0]*1e3,
                   duration_s=v.time)
    mon.flag("drawer_closed",metrics["open_end_mm"]<120.)
    mon.flag("timeout",getattr(servo,"stale",False))
    wrist.finish(metrics,mon)
    mon.finish(row,metrics)
