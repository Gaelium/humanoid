"""G8. Camera-only initialization of the household controller and paired known-world controls."""
from math import degrees,cos,sin,atan2,hypot
import numpy as np

from . import depth_pose as pose,home_view as view,home_transfer as transfer,home
from .ledger import digest,canonical


class ContactCheck:
    """Shadow warning. The binary strips do not identify what touched each pad."""
    def __init__(self,p):
        j=p.names.index("Grip")
        self.arms=p.grips[j]
        self.take=p.path.t[j+1]
        self.release=p.path.t[p.names.index("Release")]
        self.duration=p.duration
        self.pick=[]
        self.aperture=[]
        self.held=[]
        self.end=[]

    def sample(self,t,phase,closed,sensor):
        if t<self.take-.12001:
            return
        if t<self.take-.00001:
            gap=sensor.gap()
            self.pick.append(all(sensor.contacts(arm)==2 for arm in self.arms))
            self.aperture.append(min(sum(gap[i:i+2]) for i,arm in ((0,"a"),(2,"b")) if arm in self.arms))
        elif t<self.release-.00001:
            arms="a" if phase=="Share" else closed
            self.held.append(bool(arms) and all(sensor.contacts(arm)==2 for arm in arms))
        elif t>self.duration-.30001:
            self.end.append(sensor.contacts()==0)

    def report(self):
        if not (self.pick and self.held and self.end):
            raise ValueError("Missing sensor window")
        gap=float(1000*np.median(self.aperture))
        got=np.mean(self.pick)
        held=np.mean(self.held)
        return dict(gap_mm=gap,grip=got,present=held,clear=all(self.end),
                    flag_grip=bool(gap<2. or got<.90),flag_carry=bool(held<.90))


def pose_score(world,estimate):
    k=world["item"]
    x=lambda z:z["x"]+z["drive"]
    dx,dy,dz=[1000*q for q in (x(estimate)-x(world),estimate["y"]-world["y"],estimate["z"]-world["z"])]
    a=estimate["yaw"]-world["yaw"]
    yaw=abs(.5*degrees(atan2(sin(2*a),cos(2*a))))
    dims=1000.*(np.asarray(estimate["dims"][:3])-world["dims"][:3])
    i=0 if k in view.layout.FURNITURE else 1
    success=hypot(dx,dy)<=10 and abs(dz)<=5. and abs(dims[i])<=5.
    if k in pose.LONG:
        success&=yaw<=6.
    if k not in view.layout.FURNITURE:
        success&=abs(dims[2])<=6.
    return dict(dx_mm=dx,dy_mm=dy,dz_mm=dz,xy_mm=hypot(dx,dy),angle_deg=yaw,
                width_error_mm=dims[i],size_error_mm=dims,meets=bool(success))


def policy(c,estimate):
    # Explicit input boundary. Room seed, stratum and simulator model are absent.
    # The actual channel seed is restored only after choosing the path.
    keys=("task","camera_mount","design","repark","low_return","swing","routes","short_end",
          "clearance","carrier","align","along","shallow","trim_force","load_audit","landing","upward")
    choices={k:c[k] for k in keys if k in c}
    choices.update(mode=c["mode"],seed=0)
    return transfer.plan_in_room(choices,estimate)


def solve(c,row,capture=None):
    world=view.environment(c)
    task=c["task"]
    mode=c["mode"]
    initial=view.initial(c,world)
    _,model,data,xml=initial
    scene=digest(canonical(world).encode())
    state=home.state_hash(data)
    row["assets_sha256"]=digest(xml.encode())
    info=dict(room_sha256=scene,initial_sha256=state,executed=False,stops=[])
    def refuse(events,cause):
        row.update(metrics=info,outcome="fail",events=events,event_s={k:0. for k in events},cause=cause)
    if mode=="A":
        cam,_,image=view.camera_frame(c,model,data)
        info["image_sha256"]=digest(image.astype("<u2").tobytes())
        try:
            d,obs=pose.estimate(task,cam,image)
        except pose.Unseen as exc:
            refuse(["range_"+str(exc)],"observation")
            return
        if c.get("sense_sides"):
            from .side_view import include
            d=include(cam,image,d)
        info.update(observation=obs,estimate=d)
    elif mode in ("E","M") and not c.get("static_pose"):
        d=world
    else:
        raise ValueError("Use mode A for range estimation")
    if c.get("static_pose"):
        if capture:
            raise ValueError("No motion was requested")
        info["error"]=pose_score(world,d)
        if not info["error"]["meets"]:
            refuse(["pose"],"observation")
            return
        row.update(metrics=info,outcome="pass",events=[],event_s={},cause="none")
        return
    cmd,p,path=policy(c,d)
    cmd["seed"]=c["seed"]
    if "feedback_ms" in c:
        if mode not in ("E","A"):
            raise ValueError("Use instrumented observations")
        cmd["feedback_ms"]=c["feedback_ms"]
    if mode=="A":
        # Scoring begins only once the path is selected.
        info.update(error=pose_score(world,d))
        if c.get("sense_sides"):
            from .side_view import score
            info.update(walls=score(world,d))
    path["model_sha256"]=path.pop("room_sha256")
    info.update(path)
    if not path["executed"]:
        refuse(sorted(set(f for step in path["stops"] for f in step["flags"])),"reference")
        return
    chosen=path["stops"][path["selected"]]
    if chosen["screen"]["mm"]<0.:
        info["executed"]=False
        refuse(["predicted_overlap"],"reference")
        return
    knots=[p.names,p.grips,float(p.gap),float(p.effort),list(map(float,p.path.t)),np.asarray(p.path.values).tolist()]
    info["path_sha256"]=digest(canonical(knots).encode())
    assets=row["assets_sha256"]
    home.solve(cmd,row,capture,world=world)
    assert assets==row["assets_sha256"] and row["metrics"]["initial_sha256"]==state
    transfer.summarize(c,row,info)
