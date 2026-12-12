"""Quasi-dynamic load and clearance screens. These are not contact simulations."""
import math
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from .ledger import canonical, digest
from .machine import DESIGNS, TWIN, BOUNDS, inverse, rot
from .path import Path

# Scene coordinates relative to the parked base. Each segment is rest to rest.
# Waypoint columns are t x y z yaw pitch roll. External force at hand is the
# load on the robot, exclusive of payload, gripper and arm masses.
def demand(case, side):
    task = case["task"]
    high = case["stress"]
    revised = case["revision"] != "direct"
    extra = np.zeros(3)
    extra_moment = np.zeros(3)
    payload = 0
    allowance = .015
    mu = .42 if high else .68
    active = [1]
    keyed = False
    if task in ("vacuum", "swiffer"):
        active = [1,-1]
        floor = task == "vacuum"
        along = (.85 if floor else .97) - (.42 if side == -1 else 0)
        # Base follows 78% of the fore/aft stroke. Head supports much of the weight.
        offset = math.sin(.55)*along
        z = .063+math.cos(.55)*along
        rows = [[t, x-offset*math.cos(yaw), y-offset*math.sin(yaw), z, yaw, -.55, 0]
                for t,x,y,yaw in [(0,.82,0,0),(2.4,.874,0,0),(4,.854,0,0),
                                  (6.1,.854,.135,.33),(8.5,.82,.046,.33)]]
        drag = ((15 if high else 10) if floor else (10 if high else 2))
        # A vertical drag lever induces opposing hand loads. Equilibrium of
        # a shaft with a horizontal reaction at the neck: F1+F2=F, s1*F1+s2*F2=0.
        upper = .85 if floor else .97
        ratio = -(upper-.42)/.42 if side == 1 else upper/.42
        extra = np.array([-drag*ratio, -.15*drag*ratio, 0])
        payload = .52 if floor else .14
        allowance = .020
    elif task == "counter":
        front = .29
        back = front+(.66 if high else .61)-.045
        # Optional pad carrier extends the face a further 60 mm from the grip.
        dx = .060 if revised else 0
        z = .99
        rows = [[t,x-dx,y,z,0,0,0] for t,x,y in
                [(0,.42,.16),(2.6,back,.16),(4,back,.29),(5.4,back,.09),
                 (8,.34,.09),(9.5,.34,.26)]]
        payload = .22
        extra = np.array([0, -(9 if high else 6), 15 if high else 10])
        extra_moment = np.cross([dx,0,-.09], extra)
        allowance = .020
    elif task in ("load","unload","sink"):
        wet = .20 if high else .29
        mu = wet
        payload = .90 if high else .50
        keyed = revised  # removable ledge below dish lip
        if task == "sink":
            rows = [[t,x,y,z,0,0,0] for t,x,y,z in
                   [(0,.36,.22,1.12),(1.6,.52,.16,1.22),(3.6,.69,.14,1.16),
                    (5.4,.69,.14,.988),(7.3,.58,.14,1.17),(9.3,.38,.22,1.08)]]
            extra = np.array([0,-4,-2])
        else:
            allowance = .008
            x = .79 if high else .69
            rows = [[t,x,y,z,0,0,0] for t,x,y,z in
                   [(0,.385,.31,1.1),(2.6,.43,.28,.78),(4.85,x,.145,.74),
                    (6.5,x,.145,.52),(7,x,.145,.52)]]
            if task == "unload":
                rows = [[7-t,*pose] for t,*pose in reversed(rows)]
    elif task == "door":
        # Drive backs away during opening. Pull at the handle tangent to the arc.
        rows = [[0, .56, .14,.81,0,0,0],[1.5,.46,.14,.722,0,.28,0],
                [3,.36,.14,.52,0,.63,0],[5,.29,.14,.23,0,.78,0]]
        extra = np.array([20 if high else 12, 0, 5])
        keyed = revised
    elif task == "rack":
        rows = [[0,.8,.12,.39,0,0,0],[3.5,.375,.12,.39,0,0,0]]
        extra = np.array([18 if high else 8,0,0])
        keyed = revised
    elif task == "fold":
        active = [1,-1]
        payload = .36 if high else .16
        mu = .32 if high else .5
        y = side*(.29 if high else .215)
        xend = .86 if high else .76
        rows = [[t,x,y,z,0,0,side*math.pi/2] for t,x,z in
                [(0,.345,.845),(1.2,.37,.96),(2.8,.535,1.095),
                 (4.4,xend,.92),(5.6,xend,.85),(6.8,xend,.99)]]
        extra = np.array([-1,side*-3,0])
    else:
        raise ValueError(task)
    if revised and task in ("door", "rack"):
        active = [1,-1]
        for row in rows:
            row[2] = .12*side
        extra = extra*.5
    if case["revision"] in ("retimed","costed"):
        for row in rows:
            row[0] *= 2 if case["revision"] == "costed" else 1.25
    return rows, active, np.array(extra,dtype=float), extra_moment, payload, mu, allowance, keyed


def limits(case):
    name = case["design"]
    d = DESIGNS.get(name, TWIN)
    qlim = BOUNDS.copy()
    qlim[0,0] = d.zmin
    peak, rating, speed, stiffness = [np.array(x,dtype=float) for x in
                     (d.peak, d.continuous, d.velocity, d.stiffness)]
    play = np.array([.0005]+[d.play]*5)
    root = 35.
    if name == "aha":
        root = 23.
    if name == "boom":
        # Lift, transverse carriage, two-stage straight telescoping boom
        qlim[:3] = [[.05,1.30],[-.265,.265],[.10,.71]]
        peak[:3], rating[:3], speed[:3] = [125,95,95],[80,50,50],[.38,.35,.38]
        stiffness[:3], play[:3] = [27000,18000,13000],[.0005,.0006,.0015]
        root = 30.
    if name == "serial":
        qlim[:3] = [[-2.7,2.7],[-2.1,1.3],[.03,2.96]]
        peak[:3], rating[:3], speed[:3] = [16,24,16],[7,9,7],[2.5,2,2.5]
        stiffness[:3], play[:3] = [1050,1400,950],[.0015]*3
        root = 35.
    if case["revision"] in ("structure","retimed"):
        if name == "boom":
            qlim[1] = [-.345,.345]
        if name == "twin":
            rating[1:3] = 8.1
    if case["stress"]:
        rating *= .82
        stiffness *= .75
        play *= 1.6
    return d, qlim, peak, rating, speed, stiffness, play, root


def chain(d, architecture, pose, side, transverse=.265):
    """Screw axes, points, link mass centers and axis incidence at a requested pose."""
    tcp = np.array(pose[:3])
    rotation = rot(*pose[3:])
    wrist = tcp-rotation[:,0]*d.offset
    root = np.array([d.x0,side*d.shoulder,wrist[2]])
    x, y, z = np.eye(3)
    dx, dy, dz = wrist-root
    r = math.hypot(dx,dy)
    pre = np.eye(3)
    if architecture == "serial":
        root[2] = .78
        dz = wrist[2]-.78
        distance = math.hypot(r,dz)
        margin = min(.890-distance, distance)
        theta = math.atan2(dy,dx)
        q3 = 2*math.acos(min(1,distance/.89))
        q2 = -math.atan2(dz,r)-q3/2
        upper = rot(theta,q2)
        pre = rot(theta,q2+q3)
        elbow = root+.445*upper[:,0]
        axes = [z,upper[:,1],upper[:,1]]
        origins = [root,root,elbow]
        slides = [False]*3
        q = [theta,q2,q3]
        masses = [1.25,1.03]
        starts = [1,2]
    elif architecture == "boom":
        margin = min(.71-dx,dx-.10,transverse-abs(dy))
        elbow = root+dy*y
        axes, origins, slides = [z,y,x],[root,root,elbow],[True]*3
        q = [wrist[2],dy,dx]
        masses = [1.48,1.20]
        starts = [1,2]
    else:
        q0, margin = inverse(d, side, pose)
        q = q0[:3]
        elbow = root + d.link*np.array([math.cos(q[1]),math.sin(q[1]),0])
        pre = rot(q[1]+q[2],0)
        axes, origins, slides = [z,z,z],[root,root,elbow],[True,False,False]
        masses, starts = [d.upper_kg,d.fore_kg],[1,2]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)
        orientation = Rotation.from_matrix(pre.T@rotation).as_euler("ZYX")
    axes.extend([pre[:,2],(pre@rot(orientation[0],0))[:,1],rotation[:,0]])
    origins.extend([wrist]*3)
    slides.extend([False]*3)
    masses.extend([d.palm_kg+.218])
    starts.append(5)
    coords = [(root+elbow)/2,(elbow+wrist)/2,wrist+.065*rotation[:,0]]
    if architecture != "serial":
        coords.append(root)
        masses.append(d.lift_kg)
        starts.append(0)
    return (np.array(q+orientation.tolist()), margin, np.array(axes), np.array(origins),
            np.array(slides), np.array(coords), np.array(masses), starts, root)


def jacobian(axes, origins, slides, p):
    return np.where(slides[:,None], axes, np.cross(axes,p-origins))


def evaluate(case):
    design = case["design"]
    d, qlim, peak, rated, vmax, stiffness, play, capacity = limits(case)
    sides = demand(case, 1)[1]
    metrics = dict(domain_mm=9999., travel=0., speed=0., peak=0., duty=0.,
                   root_Nm=0., grip_factor=99., play_mm=0., elastic_mm=0., residual_mm=0.)
    maxima = np.zeros(6)
    used = np.zeros(6)
    events = {}
    gravity = np.array([0.,0.,-9.81])
    support = None
    inputs = []
    for side in sides:
        rows, _, force, moment, payload, mu, allowance, keyed = demand(case, side)
        inputs.append([rows,force.tolist(),moment.tolist(),payload,mu,allowance,keyed])
        path = Path(rows)
        times = np.r_[np.concatenate([np.linspace(a,b,25,endpoint=False)
                                      for a,b in zip(path.t,path.t[1:])]),path.duration]
        poses = np.array([path.at(t)[0] for t in times])
        kinematics = [chain(d,design,pose,side,qlim[1,1]) for pose in poses]
        q = np.unwrap(np.array([item[0] for item in kinematics]),axis=0)
        speed = np.abs(np.gradient(q,times,axis=0))/vmax
        coords = np.stack([item[5] for item in kinematics])
        def accel(a):
            return np.gradient(np.gradient(a,times,axis=0),times,axis=0)
        acc, tip_acc = accel(coords), accel(poses[:,:3])
        demands = []
        if support is None:
            support = np.zeros((len(times),5))
            support[:,0] = d.mass*9.81
            support[:,1] = -.015*support[:,0]
        for i,(kin, pose) in enumerate(zip(kinematics,poses)):
            _,margin,axes,origins,slides,centers,masses,starts,root = kin
            tcp = pose[:3]
            load = force+payload*(gravity-tip_acc[i])
            jt = jacobian(axes,origins,slides,tcp)
            efforts = jt@load + (axes@moment)*(~slides)
            bending = np.cross(tcp-root,load) + moment
            support[i,:] += [-load[2],load[0]*tcp[2]-load[2]*tcp[0]+moment[1],
                           load[1]*tcp[2]-load[2]*tcp[1]-moment[0],load[0],load[1]]
            for k,(point,mass,last) in enumerate(zip(centers,masses,starts)):
                f = mass*(gravity-acc[i,k])
                contribution = jacobian(axes,origins,slides,point)@f
                if design=="boom" and k<2:
                    contribution[k+1] *= .5
                efforts[:last+1] += contribution[:last+1]
                bending += np.cross(point-root,f)
                support[i,0] += -f[2]-mass*9.81
                support[i,1:3] += point[:2]*(-f[2])+f[:2]*point[2]+mass*9.81*.015
                support[i,3:] += f[:2]
            if d.counter_kg:
                efforts[0] += d.counter_kg*(9.81-acc[i,-1,2])
                support[i,1] += (-.127+.015)*d.counter_kg*9.81
                support[i,2] += side*d.shoulder*d.counter_kg*9.81
            demands.append(efforts)
            root_nm = np.linalg.norm(bending[:2])
            # Conservative directional clearance bound includes lost motion,
            # elastic compliance, and 1 mm registration/homing scatter.
            lost = np.linalg.norm(np.abs(jt).T@play)
            elastic = np.linalg.norm(jt.T@(efforts/stiffness))
            residual = lost+.2*elastic+.001
            # Assume wet ledge or handle hook bears up to 12 N in shear.
            local = rot(*pose[3:]).T@load
            shear = math.hypot(local[0],local[2])
            reserve = (2*d.squeeze*mu+(12 if keyed else 0))/max(.001,shear)
            reserve = min(reserve, 2*d.squeeze/max(.001,abs(local[1])))
            travel = max(0.,(qlim[:,0]-q[i]).max(),(q[i]-qlim[:,1]).max())
            peak_ratio = (abs(efforts)/peak).max()
            metrics["domain_mm"] = min(metrics["domain_mm"],margin*1000)
            metrics["grip_factor"] = min(metrics["grip_factor"],reserve)
            for key, reading in dict(travel=travel,speed=speed[i].max(),peak=peak_ratio,
                root_Nm=root_nm,play_mm=lost*1000,elastic_mm=elastic*1000,
                residual_mm=residual*1000).items():
                metrics[key] = max(metrics[key],reading)
            for flag,bad in (("reach",margin<0),("travel",travel>1e-8),("speed",speed[i].max()>1),
                             ("peak",peak_ratio>1),("bearing",root_nm>capacity),("grip",reserve<1.3),
                             ("accuracy",residual>allowance)):
                if bad:
                    events[flag]=min(events.get(flag,path.duration),round(float(times[i]),4))
        demands = np.array(demands)
        rms = np.sqrt(np.trapezoid(demands**2,times,axis=0)/path.duration)
        maxima = np.maximum(maxima,abs(demands).max(axis=0))
        used = np.maximum(used,rms/rated)
        if np.any(rms>rated):
            events["duty"] = path.duration
    x,y = (support[:,1:3]/support[:,0:1]).T
    traction = np.linalg.norm(support[:,3:],axis=1)
    limit = (.38 if case["stress"] else .6)*support[:,0]*(x+.21)/.37
    tip = np.minimum(.16-x,((x+.21)*.215-abs(y)*.37)/math.hypot(.37,.215))
    if tip.min()<.03:
        events["tip"] = float(times[np.argmin(tip)])
    if np.any(traction>limit):
        events["traction"] = float(times[np.argmin(limit-traction)])
    metrics.update(axis_peak=maxima,axis_duty=used,duty=used.max(),tip_mm=tip.min()*1000,
                   traction_N=(limit-traction).min(),samples=len(times)*len(sides))
    return metrics,events,inputs


def solve(case, row, capture=None):
    metrics,events,inputs = evaluate(case)
    row.update(outcome="fail" if events else "pass",events=list(events),event_s=events,
               cause="analytical-constraint" if events else "none",metrics=metrics,
               assets_sha256=digest(canonical(inputs).encode()))
