"""Household transfer cohorts. Sample the room and object without looking at a path."""
from math import hypot

import numpy as np

from . import home_domain as domain,home_layout as layout


def unseen(task,seed,cell):
    """Structural validity by construction, independent of arm and controller success."""
    if task not in layout.FULL:
        raise ValueError("Use a registered rigid task")
    d=domain.generate(task,seed,cell)
    j=layout.ALL.index(task)
    # A second stream within each change keeps shape independent of the surroundings.
    home=np.random.default_rng([seed,j,2767])
    object_rng=np.random.default_rng([seed+700000,j,2731])
    if cell in ("room","both"):
        # A U return on the far side, with an overhead cabinet on open worktops.
        # Accommodate the whole shelf, even at the maximum lateral offset.
        if task=="shelf":
            d["aisle"]=max(1.10,d["aisle"])
        d["layout"]="alcove"
        d["other_return"]=home.uniform(.61,1.065)
        if task not in (*layout.FURNITURE,"shelf"):
            d["overhang"]=home.uniform(.217,.349)
            d["under"]=home.uniform(.375 if task in ("sink","rack") else .323,.548)
        for p in d["neighbors"]:
            # Bound the radial displacement by 12 mm even on a wide plate.
            delta=home.uniform(-.008,.008,2)
            p[:2]=[round(x+float(u),7) for x,u in zip(p[:2],delta,strict=True)]
    if cell in ("item","both"):
        # Keep the scaled sections, altered aspect, yaw and friction of this family.
        # Change the circular section count and slope instead of scaling a mesh.
        if task in (*layout.DISHES,"rack","sink"):
            d["facets"]=int(object_rng.choice([12,20]))
            limits={"bowl":(.66,.745),"plate":(.815,.88)}.get(task,(.774,.846))
            d["base_fraction"]=object_rng.uniform(*limits)
        if task=="palmbrush":
            d["brush_k"]=object_rng.uniform(1550.,3350.)
    d["cohort"]="unseen1"
    return {k:round(float(v),7) if isinstance(v,(float,np.floating)) else v for k,v in d.items()}


def structural_margins(d):
    """Conservative initial extents. Do not resample bad scenes or use as reach tests."""
    k=d["item"]
    a,b,h,_=d["dims"]
    margins=domain.support(d)
    if k in layout.FURNITURE:
        # Fixed frame has 400 mm half-width about the offset center.
        margins.extend([.5*d["aisle"]-.021-abs(d["y"]-.095)-.400,d["wall"]-d["x"]-.31])
    if k=="shelf":
        margins.append(.5*d["aisle"]-.030-abs(d["y"])-.295)
    if k in ("sink","rack"):
        margins.extend([d["x"]-d["front"]-.171,d["wall"]-d["x"]-.206,
                        d["y"]-.485+min(.66,d["aisle"]*.5-.030)])
    if d.get("under"):
        margins.append(d["under"]-max(h+.002,.34 if k=="sink" else .0,d["lip"]+.124 if k in ("sink","rack") else .124))
    if k=="mug":
        r=.5*a+.049
        margins.extend((d["x"]-r-d["front"],d["wall"]-d["x"]-r))
    elif k in (*layout.DISHES,"shelf","palmbrush","sink","rack"):
        r=.52*a
    elif k=="spoon":
        r=hypot(.525*a,.78*b)
    else:
        r=.5*hypot(a,b)
    for u,v,_ in d["neighbors"]:
        margins.append(hypot(u,v)-.029-r)
    return margins


def diagnostics(d):
    margins=structural_margins(d)
    return dict(initial_clearance_mm=1000.*min(margins),valid=min(margins)>=0.,
                item_id=d["item_id"],room_id=d["room_id"],layout=d["layout"])


def initial_contacts(m,v):
    """Report penetration before dynamics. Robot interference remains a benchmark miss."""
    base=m.body("base").id
    article=m.body("article").id
    root=m.body_rootid[m.geom_bodyid]
    out={"article_overlap_mm":0.,"robot_overlap_mm":0.}
    floor=m.geom("floor").id
    for (a,b),gap in zip(v.contact.geom,v.contact.dist):
        if gap>=0. or root[a]==root[b]:
            continue
        if base in (root[a],root[b]):
            if floor in (a,b):
                continue
            name="robot_overlap_mm"
        elif article in (root[a],root[b]):
            name="article_overlap_mm"
        else:
            continue
        out[name]=max(out[name],float(-1000.*gap))
    return out


def audit(d,settings,p):
    from . import home_room
    # Use a separate copy for uncommandable paths too. Stow is always the first state.
    _,m,v,_,_=home_room.build(settings,p)
    z=diagnostics(d)
    z.update(initial_contacts(m,v))
    z["valid"]=z["valid"] and z["article_overlap_mm"]<=.01
    return z
