"""Empty-hand reference programs and joint checks for the G1 household tasks."""
from bisect import bisect_right
from math import pi,cos,sin,ceil

import numpy as np

from .machine import DESIGNS,BOUNDS
from .home_layout import DISHES,FURNITURE,SOFT
from .wrist_load import Plant
from .path import Path

DOWN=pi/2.
TURN=.66
PULL=.156
ANGLE=.56
RAISE=.084


def rotate(theta,offset):
    x,y=offset
    return np.array([x*cos(theta)-y*sin(theta),x*sin(theta)+y*cos(theta)])


def command_scene(c):
    """Derive controller options without altering mass, shape or truth for scoring."""
    d=dict(c["room"],strategy=c.get("maneuver","direct"))
    if c.get("shallow"):
        d["shallow"]=True
    if c.get("fit"):
        d["fit"]=True
        # A circular article can be acquired at any azimuth. Its orientation
        # in the world and the requested change in heading remain unchanged.
        if d["item"] in ("cup","shelf","sink","rack","palmbrush"):
            d["yaw"]=0.
    if c.get("clearance"):
        from .clearance import configure
        configure(d)
        if c.get("carrier"):
            d["carrier"]=True
        if "azimuth" in c:
            d["yaw"]=c["azimuth"]
        if c.get("steep"):
            d["steep"]=True
    if c.get("trim_force"):
        d["trim_force"]=True
    return d


def two_hands(d):
    return d["item"]=="bin" or (d["item"] in ("bowl","plate") and d.get("strategy") in ("opposed","arc","normal"))


def contact(d):
    k=d["item"]
    if d.get("strategy")=="normal":
        from .rim_path import contact as rim_contact
        return rim_contact(d)
    a,b,h,_=d["dims"]
    x,y,z=d["x"],d["y"],d["z"]
    yaw=d["yaw"]
    # End pose, object width at contact, squeeze per jaw, grip offset in object frame.
    above=max(.0305,h-.018)
    width,force=b,9.
    grip=[0.,0.]
    pitch,roll=DOWN,0.
    if k in ("plate","bowl"):
        width=.009
        grip=[0.,b/2.-.004]
        force=13.
    if k in ("spoon","scrubber","block"):
        above=.0305 if k!="block" else .035
        force=5. if k!="scrubber" else 7.
    if k in ("drawer","cupboard"):
        above=0.
        pitch=0.
        roll=DOWN if k=="drawer" else 0.
        width=a
        force=12.
    if k=="shelf":
        above=.55*h
        pitch=0.
    if k=="handoff":
        above=h-.069
        pitch=0.
    if k=="bin":
        width=.011
        force=11.
        grip=[0.,.5*b-.0055]
    if k in SOFT:
        width=.004
        above=.029+min(h,.006)
        force=4.
    if d.get("strategy","direct")!="direct":
        if k=="shelf":
            above=max(.056,.355*h)
        if k=="handoff":
            above=h+.009 if d["strategy"]=="arc" else h-.014
        if k=="scrubber" and d["strategy"]=="arc":
            above=.036
        if k=="spoon":
            shaft=d["strategy"]=="stem"
            grip=[(-.05 if shaft else .375)*a,0.]
            width=(.60 if shaft else 1.56)*b
            above=.0294
        if k in ("plate","bowl"):
            # Catch a shallow arc below the lip. Leave space for the curved inside wall.
            grip=[0.,b/2.-.010]
            if d["strategy"]=="arc":
                grip[1]=max(.084,grip[1])
            above=h+.0165
            width=.025
            force=9. if two_hands(d) else 13.
    if d.get("fit"):
        if k in ("cup","mug","sink","rack"):
            lip=d["lip"] if k in ("sink","rack") else 0.
            # Use more of the sidewall below the rim on high worktops.
            above=max(.041,min(above,1.30-.155-.009-z-lip-.069))
        if k=="block" and any(u<0 and v<-.1 for u,v,_ in d.get("neighbors",())):
            grip=[min(.023,.49*a),0.]
    if d.get("clearance"):
        from .clearance import shallow_grip,rack_height
        if k=="rack":
            if d.get("carrier"):
                from .clearance import rack_side
                above,pitch,grip=rack_side(d)
            else:
                above=rack_height(d)
        if k in ("handoff","shelf"):
            grip[0]=shallow_grip(d)
            if k=="shelf":
                above=.056
    u,v=rotate(yaw,grip)
    return np.array([x+u,y+v,z+above,yaw,pitch,roll]),width,force,np.array(grip)


def gap(d):
    if d.get("strategy")=="normal":
        return .026 if d.get("shallow") else .018
    k=d["item"]
    width=contact(d)[1]
    return min(.104,width+(.026 if k!="handoff" else .034))


def destination(d):
    x,y,z=d["x"],d["y"],d["z"]
    k=d["item"]
    if k=="drawer":
        return np.array([x-PULL,y,z]),0.
    if k=="cupboard":
        center=np.array([x+.064,y-.312])
        return np.r_[center+rotate(ANGLE,[-.064,.312]),z],ANGLE
    if k=="bin":
        return np.array([x-.085,y,z]),0.
    if k=="shelf":
        return np.array([x-.176,y,z]),0.
    if k in ("sink","rack"):
        return np.array([x,y-.313,z+d["lip"]]),0.
    if k in ("scrubber","palmbrush"):
        return np.array([x,y,z]),0.
    if k=="handoff":
        return np.array([x,-y,z]),0.
    if k in ("bowl","plate"):
        return np.array([x,y-.202,z]),TURN
    return np.array([x-.026,y-.149,z]),TURN if k in DISHES else 0.


def targets(d):
    """Identify the required waypoints independently of any time allocation."""
    k=d["item"]
    if d.get("strategy")=="normal":
        from .rim_path import targets as rim_targets
        return rim_targets(d)
    pick,_,_,g=contact(d)
    point,theta=destination(d)
    put=pick.copy()
    if k in FURNITURE:
        put[:3]=point
    else:
        put[:2]=point[:2]+rotate(theta+d["yaw"],g)
        put[2]+=point[2]-d["z"]
    put[3]+=theta
    if k=="block" and d.get("fit") and g[0]:
        # Use 17 mm of the 25 mm placement tolerance to leave the neighbor clear.
        put[0]+=.017
    up=RAISE if k not in ("rack","sink") else d["lip"]+RAISE
    if d.get("fit") and k not in FURNITURE+("shelf","handoff"):
        lip=d["lip"] if k in ("sink","rack") else 0.
        up=min(up,max(.054,lip+.034,1.30-.155-.009-pick[2]))
    if k=="shelf":
        up=min(.065,max(.042,d["headroom"]-d["dims"][2]-.012))
        if d.get("strategy","direct")!="direct":
            up=min(.052,max(.042,d["headroom"]-.164-(pick[2]-d["z"])))
    if d.get("clearance"):
        from .clearance import lift,meeting
        up=lift(d,pick,up)
    poses=[]
    if k in FURNITURE:
        poses=[(1,pick),(1,put)]
    elif k=="handoff":
        for tag,y,x,sign in ((1,d["y"],d["x"],1),(-1,-d["y"],d["x"],-1)):
            end=pick.copy()
            end[1]=y
            if sign<0:
                end[2]=d["z"]+(.056 if d.get("strategy")=="arc" else .067)
            center=end.copy()
            center[0:3]=[x-.04,0.,center[2]+up]
            if d.get("clearance"):
                end[:2]=meeting(d,x,y)
                center[:2]=meeting(d,x-.04,0.)
            poses.extend(((tag,end),(tag,center)))
    else:
        for sign in ([1,-1] if two_hands(d) or k in ("pile","towel") else [1]):
            start=pick.copy()
            stop=put.copy()
            if sign==-1 and two_hands(d):
                for p in (start,stop):
                    p[:2]-=2.*rotate(p[3],g)
            if k in ("pile","towel"):
                start[1]=stop[1]=d["y"]+sign*.09
            u=start.copy()
            v=stop.copy()
            u[2]+=up
            v[2]=u[2]
            poses.extend(((sign,start),(sign,u),(sign,v),(sign,stop)))
    return poses


def project(poses,design):
    """Vectorized elbow-out IK. Each row is local to the driven base."""
    a=poses[:,:,3]
    dx=design.offset*np.cos(poses[:,:,4])
    x=poses[:,:,0]-design.x0-dx*np.cos(a)
    y=poses[:,:,1]-np.array([1.,-1.])*design.shoulder-dx*np.sin(a)
    r=np.hypot(x,y)
    alpha=np.arccos(np.minimum(1.,r/(2.*design.link)))*np.array([1.,-1.])
    shoulder=np.arctan2(y,x)+alpha
    yaw=(a-shoulder+2.*alpha+pi)%(2.*pi)-pi
    z=poses[:,:,2]+design.offset*np.sin(poses[:,:,4])
    q=np.stack((z,shoulder,-2.*alpha,yaw,poses[:,:,4],poses[:,:,5]),axis=-1)
    return q,np.minimum(r,2.*design.link-r)


def limits(c):
    bounds=BOUNDS.copy()
    bounds[0,0]=DESIGNS[c["design"]].zmin
    if "wrist_plant" in c:
        plant=Plant(**c["wrist_plant"])
        for j in range(3):
            bounds[j+3]=plant.bounds(j,bounds[j+3])
    return bounds


class Program:
    """Rest-to-rest joint-speed retiming. Each row names a scored phase."""
    def __init__(self,c):
        self.c=c
        self.d=DESIGNS[c["design"]]
        self.rows=[]
        self.names=[]
        self.grips=[]
        self.t=0.
        self.base=0.
        self.scene=command_scene(c)
        self.effort=contact(self.scene)[2]
        self.gap=gap(self.scene)

    def start(self,pair):
        self.poses=np.array(pair)
        self.rows.append([0.,0.,*self.poses.ravel()])

    def add(self,name,seconds,change=None,grip="",base=None):
        target=self.poses.copy()
        for tag,values in (change or {}).items():
            target["ab".index(tag)]=values
        if base is None:
            base=self.base
        if not np.array_equal(self.poses,target):
            x=np.linspace(0.,1.,101)[:,None,None]
            phase=x**3*(10-15*x+6*x*x)
            samples=self.poses+phase*(target-self.poses)
            joints,_=project(samples,self.d)
            ratio=np.abs(np.diff(joints,axis=0))/np.asarray(self.d.velocity)*100.
            if ratio.max()<10.:
                seconds=max(seconds,ratio.max()*1.15)
        seconds=max(seconds,1.875*abs(base-self.base)/.31)
        self.t=round(self.t+ceil(100.*seconds)/100.,5)
        self.poses,self.base=target,base
        self.rows.append([self.t,base,*target.ravel()])
        self.names.append(name)
        self.grips.append(grip)

    def sample(self,t):
        values,vel=self.path.at(t)
        if self.scene["strategy"]=="normal" and self.phase(t)=="Transfer":
            from .rim_path import transfer
            transfer(self.scene,values[1:].reshape(2,6))
        if (self.scene["strategy"]=="arc" and self.scene["item"] in ("plate","bowl")
            and self.phase(t)=="Transfer"):
            # Rotate the two grasp offsets about one transported center.
            pair=values[1:].reshape(2,6)
            center=pair[:,:2].mean(axis=0)
            offset=rotate(pair[0,3],contact(self.scene)[-1])
            pair[0,:2],pair[1,:2]=center+offset,center-offset
        return values,vel

    def finish(self):
        self.path=Path(self.rows)
        self.duration=self.t
        t=np.arange(round(self.t*200)+1)*.005
        poses=np.stack([self.sample(i)[0][1:] for i in t]).reshape(-1,2,6)
        q,r=project(poses,self.d)
        low,high=limits(self.c).T
        margin=np.minimum(q-low,high-q)
        speed=np.max(np.abs(np.diff(q,axis=0))/self.d.velocity*200.,axis=(0,1))
        ai=np.unravel_index(margin.argmin(),margin.shape)
        self.check=dict(reach_mm=1000.*r.min(),axis_margin=np.min(margin,axis=(0,1)),
                        worst_axis=int(ai[-1]),worst_s=t[ai[0]],ratios=speed,
                        speed_ratio=speed.max(),time_s=self.t,
                        feasible=bool(r.min()>=0. and margin.min()>=0. and speed.max()<=1.001))
        return self

    def at(self,t):
        values,vel=self.sample(t)
        i=min(len(self.names)-1,bisect_right(self.path.t,t)-1)
        poses=values[1:].reshape(2,6)
        poses[:,0]+=values[0]
        return self.names[i],poses,values[0],vel[0],self.grips[i]

    def phase(self,t):
        return self.names[min(len(self.names)-1,bisect_right(self.path.t,t)-1)]


def moved(pose,x=0.,y=0.,z=0.):
    p=pose.copy()
    p[:3]+=[x,y,z]
    return p


def stowed():
    return np.array([[.208,sign*.274,1.056,0.,DOWN,0.] for sign in (1,-1)])


def unfold(p,poses,closed,far):
    """Open from an invariant pose. Turn the empty hand on the near side first."""
    k=p.scene["item"]
    if far:
        goal={"a":poses[0][1]}
        if k=="handoff":
            goal["b"]=poses[2][1]
        rotate_at={}
        for i,(tag,v) in enumerate(goal.items()):
            # Keep the vertical swing outside the counter footprint.
            hand=np.array([.226,(1.-2*i)*.274,1.013,0.,0.,v[5]])
            if p.c.get("swing"):
                hand[:2]=[.274,(1.-2*i)*(p.d.shoulder+.034)]
            rotate_at[tag]=hand
        p.add("Unfold",2.13,rotate_at)
        p.add("Set height",1.75,{tag:moved(q,z=goal[tag][2]-q[2]) for tag,q in rotate_at.items()})
        align={tag:moved(v,x=-.124) for tag,v in goal.items()}
        if p.c.get("clearance") and k=="handoff":
            from .clearance import approach as step_back
            align={tag:step_back(v,.124) for tag,v in goal.items()}
        p.add("Align",2.02,align)
        p.add("Enter",1.65,{"a":goal["a"]})
    else:
        approach={tag:poses[4*i+1][1] for i,tag in enumerate(closed)}
        if p.c.get("clearance") and p.scene.get("skirt"):
            from .clearance import align_over
            align_over(p,approach)
        else:
            p.add("Set height",1.74,{tag:moved(hand,z=approach[tag][2]-hand[2])
                                     for tag,hand in zip(closed,p.poses)})
            p.add("Align",2.81,approach)
        aim={tag:poses[4*i][1] for i,tag in enumerate(closed)}
        if p.c.get("along"):
            from .rim_path import runway
            p.add("Set entry",1.48,runway(aim))
        p.add("Descend",1.50,aim)


def second_arm(c):
    """Use B's own outward elbow from stow. No reflection of the scene."""
    original=make(dict(c,primary="a"))
    p=Program(c)
    if not c.get("neutral") or two_hands(p.scene) or p.scene["item"] in ("handoff","scrubber","palmbrush"):
        raise ValueError("Need an independent single-hand action")
    p.primary="b"
    p.start(stowed())
    for i,(name,grip) in enumerate(zip(original.names,original.grips)):
        t,base,*pose=original.rows[i+1]
        target=np.array(pose[:6])
        if name in ("Stand by","Approach","Park","Unfold","Set height"):
            target[1]*=-1.
        p.add(name,round(t-original.rows[i][0],5),{"b":target},grip.replace("a","b"),base)
    return p.finish()


def make(c):
    if c.get("primary")=="b":
        return second_arm(c)
    d=command_scene(c)
    k=d["item"]
    poses=targets(d)
    p=Program(c)
    touch=poses[0][1]
    closed="ab" if two_hands(d) else "a"
    far=k in FURNITURE+("shelf","handoff")
    tight=bool(c.get("clearance"))
    if k in SOFT:
        raise ValueError("Textile contacts require a deformable scene")
    idle=np.array([.335 if d["strategy"]=="direct" else .261,-.26,.96,0.,DOWN,0.])
    if far:
        start=moved(touch,x=-.132)
        if k=="handoff":
            idle=moved(poses[2][1],x=-.124,y=-.03)
    else:
        start=moved(poses[1][1],x=-.106,z=.051)
        if two_hands(d):
            idle=moved(poses[5][1],x=-.106,z=.051)
    p.start(stowed() if c.get("neutral") else (start,idle))
    p.add("Stand by",.4)
    p.add("Approach",1.98,base=d["drive"])
    p.add("Park",.60)
    if c.get("neutral"):
        unfold(p,poses,closed,far)
    elif far:
        p.add("Enter",1.5,{"a":touch})
    else:
        p.add("Align",1.25,{tag:poses[4*i+1][1] for i,tag in enumerate(closed)})
        p.add("Descend",1.50,{tag:poses[4*i][1] for i,tag in enumerate(closed)})
    p.add("Grip",1.70,grip=closed)
    if k in FURNITURE:
        put=poses[1][1]
        if k=="drawer":
            p.add("Pull",2.12,{"a":put},closed)
        else:
            # Interpolate about the hinge with short chords. Later programs can
            # use a single continuously differentiable angle trajectory.
            hinge=touch[:2]+[.064,-.312]
            for angle in np.linspace(0.,ANGLE,9)[1:]:
                pt=touch.copy()
                pt[:2]=hinge+rotate(angle,[-.064,.312])
                pt[3]=angle
                p.add("Pull",.46,{"a":pt},closed)
    elif k=="handoff":
        _,meet,other,receive=[q for _,q in poses]
        from .clearance import approach,donor_clear
        height=meet[2]-touch[2] if tight else RAISE
        if tight:
            start=approach(touch,.132)
        def back(point,distance):
            return approach(point,distance) if tight else moved(point,x=-distance)
        p.add("Lift",1.55,{"a":moved(touch,z=height)},"a")
        p.add("Present",1.90,{"a":meet,"b":back(receive,.118)},"a")
        p.add("Receive",1.35,{"b":receive},"a")
        p.add("Share",1.82,grip="ab")
        p.add("Yield",1.36,grip="b")
        if c.get("upward"):
            # Lift the open donor off the carton before the wrist sweeps
            # toward the receiver's upper transmission.
            rise=max(0.,min(.072,1.294-meet[2]))
            p.add("Separate",1.44,{"a":moved(meet,z=rise)},"b")
        else:
            p.add("Separate",1.44,{"a":back(meet,.11)},"b")
        if c.get("high_exit"):
            away=donor_clear(start,height) if tight else moved(start,z=RAISE+.024)
            if c.get("upward"):
                away=away.copy()
                away[2]=meet[2]+rise
            p.add("Clear donor",1.64,{"a":away},"b")
            p.add("Transfer",2.0,{"b":moved(other,z=height)},"b")
        else:
            p.add("Transfer",2.0,{"b":moved(other,z=RAISE),"a":start},"b")
        p.add("Place",1.58,{"b":other},"b")
    else:
        def section(n):
            return {tag:poses[4*i+n][1] for i,tag in enumerate(closed)}
        p.add("Lift",1.55,section(1),closed)
        p.add("Transfer",2.27,section(2),closed)
        if tight and k=="shelf":
            from .clearance import raise_outside
            raise_outside(p,section,closed)
        if k in ("scrubber","palmbrush"):
            press=-c.get("press_depth",.0006)
            p.add("Press",1.6,{"a":moved(touch,z=press)},closed)
            stroke=-.109 if d.get("fit") and touch[0]>.56 else .109
            p.add("Wipe",1.57,{"a":moved(touch,x=stroke,z=press)},closed)
            p.add("Wipe",1.57,{"a":moved(touch,z=press)},closed)
        if c.get("landing"):
            pre={k:moved(v,z=.008) for k,v in section(3).items()}
            near={k:moved(v,z=.0015) for k,v in section(3).items()}
            p.add("Approach support",1.55,pre,closed)
            p.add("Tare",.40,grip=closed)
            p.add("Place",1.40,near,closed)
            p.add("Land",.88,grip=closed)
        else:
            p.add("Place",1.55,section(3),closed)
    p.add("Release",1.25)
    if c.get("along"):
        from .rim_path import runway
        p.add("Clear lip",1.35,runway(section(3)))
    if k in FURNITURE:
        end={"a":moved(put,x=-.092*cos(put[3]),y=-.092*sin(put[3]))}
    elif k=="handoff":
        end={"b":back(other,.114)}
    elif k=="rack" and tight:
        from .clearance import approach
        end={"a":approach(poses[3][1],.11) if d.get("carrier") else moved(poses[3][1],x=-.11)}
    elif k=="shelf":
        end={"a":moved(poses[3][1],x=-.107)}
    else:
        retreat=.068 if d.get("fit") else .095
        end={t:moved(poses[4*i+3][1],z=retreat) for i,t in enumerate(closed)}
    # The cupboard hinge leaves the wrist near its yaw limit. Supply the
    # X retreat with rolling base travel, preserving the same world path.
    off=.072 if k=="cupboard" else 0.
    end["a"]=moved(end.get("a",p.poses[0]),x=off)
    p.add("Withdraw",1.68,end,base=p.base-off)
    p.add("Settle",.47)
    return p.finish()
