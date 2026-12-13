"""G2. Paired item and environment streams, in SI, with structural support checks."""
from math import cos,sin
import numpy as np

from . import home_layout as layout

CELLS=("same","item","room","both")
TASKS=layout.FULL+layout.SOFT


def generate(task,seed,cell):
    if task not in TASKS or cell not in CELLS:
        raise ValueError("Unknown transfer stratum")
    home=cell in ("room","both")
    novel=cell in ("item","both")
    # Do not condition a home on the selected article. Keep enough support
    # for the largest member of its family while leaving access uncertain.
    d=layout.draw(task,seed,seed+700000,home,novel)
    if task=="palmbrush":
        # Scale the dry handle and base in XY together.
        d["dims"][1]=d["dims"][0]
    if task in ("sink","rack"):
        d["x"]=max(d["front"]+.184,d["x"])
        d["wall"]=max(d["wall"],d["x"]+.234)
    if task=="shelf":
        d["x"]=max(d["front"]+.241,d["x"])
        # The jar must fit in the cavity. Lift or wrist clearance is not assured.
        d["headroom"]=max(.163,d["headroom"])
    if task in layout.FURNITURE:
        d["wall"]=max(d["wall"],d["x"]+.349)
        d["y"]-=.038
        d["aisle"]=max(.997,d["aisle"])
    if task in ("plate","bowl","bin"):
        d["x"]=max(d["x"],d["front"]+.203)
        d["wall"]=max(d["wall"],d["x"]+.218)
    if task in layout.SOFT:
        d["x"]=max(d["x"],d["front"]+.291)
        d["wall"]=max(d["wall"],d["x"]+.30)
    d["aisle"]=max(d["aisle"],.929)
    # Hold the worktop fixed while moving the base in a route comparison.
    d["front"]=round(d["front"],7)
    d["skirt"]=0
    rng=np.random.default_rng([seed,layout.ALL.index(task),687])
    if home:
        d["skirt"]=int(rng.choice([-1,1]))
    d["layout"]="return" if home else "open"
    d["shape"]="variant" if novel else "standard"
    d["neighbors"]=[]
    if task not in layout.FURNITURE+layout.SOFT:
        for j in range(d["clutter"]):
            # Fixed 58 mm canisters. Some obstruct a destination or a hand.
            x,y,level=.104,.14,0.
            if j:
                x,y=.153,-.109
            if task in ("plate","bowl"):
                x,y=(.115,.146) if not j else (.15,-.119)
            if task=="bin":
                x,y=(-.05 if not j else .09),(.302 if not j else -.302)
            if task=="shelf":
                x,y=(.074 if not j else -.083),(.13 if not j else -.106)
            if task in ("sink","rack"):
                x,y,level=(.119 if not j else -.112),-.32,d["lip"]
            if task in ("block","cup","mug","palmbrush","spoon","scrubber") and j:
                x,y=(-.073,-.153) if rng.random()<.5 else (.148,-.099)
            d["neighbors"].append([x,y,level])
    d["clutter"]=len(d["neighbors"])
    return {k:round(v,7) if isinstance(v,float) else v for k,v in d.items()}


def shift(d,delta):
    """Change only final standoff. Every room feature keeps its world position."""
    e=dict(d)
    for field in ("x","wall","front"):
        e[field]=round(d[field]-delta,7)
    e["drive"]=round(d["drive"]+delta,7)
    return e


def offsets(d):
    # 245 mm front tire envelope, 16 mm projecting handle, 16 mm allowance.
    close=min(.122,d["front"]-.277)
    if d["item"] in layout.FURNITURE:
        close=min(.128,d["x"]-.296)
    if d["item"]=="sock":
        close=.128
    return (0.,round(close,7),-.070)


def conditions(c):
    if "cohort" in c:
        if c["cohort"]!="unseen1":
            raise ValueError("Unknown transfer test")
        from .home_holdout import unseen
        return unseen(c["task"],c["seed"],c["cell"])
    return generate(c["task"],c["seed"],c["cell"])


def program(c,d):
    # Same controller version as the final G1 development comparisons.
    z=dict(layout.machine(),mode=c["mode"],seed=c["seed"],task=d["item"],model="home",room=d,
           maneuver="arc",load_control=d["item"] in ("scrubber","palmbrush"))
    if d["item"]=="handoff":
        z["high_exit"]=True
    if d["item"]=="scrubber":
        z["gain"]=.00024
    return z


def support(d):
    """Initial bottom envelope versus furniture. No claims about access or stability."""
    k=d["item"]
    x,y=d["x"],d["y"]
    if k in layout.FURNITURE or k=="sock":
        return []
    w,b,h,_=d["dims"]
    if k in layout.DISHES+("rack","sink","shelf","palmbrush"):
        dx=dy=.51*w
    else:
        u,v=abs(cos(d["yaw"])),abs(sin(d["yaw"]))
        dx,dy=.5*(u*w+v*b),.5*(u*b+v*w)
    half=min(.66,d["aisle"]*.5-.03)
    values=[x-dx-d["front"],d["wall"]-x-dx,half-abs(y)-dy]
    for u,v,_ in d.get("neighbors",()):
        values.extend([x+u-.029-d["front"],d["wall"]-x-u-.029,half-abs(y+v)-.029])
    if k=="shelf":
        values.append(d["headroom"]-h)
    return values
