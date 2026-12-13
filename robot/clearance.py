"""Waypoints limited by available height, mouth clearance and grip direction."""
from math import cos,sin

from .home_motion import moved,rotate,TURN


def configure(d):
    d["clearance"]=True
    # Split the change in heading between pickup and setdown. The vessel's
    # own heading and requested rotation are independent of hand location.
    if d["item"] in ("plate","bowl") and d["strategy"]=="normal":
        d["yaw"]=-.5*TURN
    if d["item"] in ("shelf","rack"):
        d["yaw"]=0.


def approach(pose,back):
    return moved(pose,x=-back*cos(pose[3]),y=-back*sin(pose[3]))


def shallow_grip(d):
    # G6a assumed 49 mm. The actual carriage with the elastic drive
    # extends to 33.6 mm from the TCP. Keep 6.6 mm for tracking.
    limit=.027 if d.get("carrier") else .040
    return min(0.,limit-.5*d["dims"][0])


def lift(d,pick,up):
    k=d["item"]
    if k=="shelf":
        # Leave the underside of the belt case at least 6 mm from the
        # upper shelf. Full-height lift happens after pulling forward.
        return min(.014,max(.006,d["headroom"]-.160-(pick[2]-d["z"])))
    if k=="handoff":
        return .054
    if k=="rack":
        return d["lip"]+.027
    return up


def donor_clear(start,dz):
    # Do not spend the last 8 mm before the top stop on an empty retreat.
    return moved(start,z=min(dz+.014,1.292-start[2]))


def raise_outside(p,section,closed):
    # Keep the true placement goal. A jar pulled out only at low lift
    # still has to demonstrate 40 mm of free carriage before placement.
    high={k:moved(q,z=.052) for k,q in section(3).items()}
    p.add("Raise outside",1.25,high,closed)


def align_over(p,approach):
    # Hold the elbow high during the lateral sweep over the side return.
    lifted={}
    for tag,v in approach.items():
        level=1.228-p.d.offset*sin(v[4])
        lifted[tag]=moved(v,z=max(0.,level-v[2]))
    p.add("Align above",2.81,lifted)
    p.add("Lower in place",1.96,approach)


def rack_side(d):
    # Incline the wrist with the heel below a 155 mm wrist. Place
    # the TCP 30 mm toward the base. A sideward approach keeps the
    # expanded drive outside the cup during descent and release.
    if d.get("steep"):
        return .064,.935,[-.031,0.]
    return .073,.56,[-.030,0.]


def rack_height(d):
    # 29 mm distal reach and 4 mm nominal support allowance.
    return max(.033,min(.057,1.292-.155-d["z"]-d["lip"]-.027))


def meeting(d,x,y):
    # Apply the same local handle offset in both hands to keep one pose.
    u,v=rotate(d["yaw"],[shallow_grip(d),0.])
    return x+u,y+v
