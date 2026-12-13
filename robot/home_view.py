"""One rigid onboard range camera. Geometric label access is confined to visibility scoring."""
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from . import depth,home_room as room,home_motion as motion,home_layout as layout,home_domain as domain
from .ledger import digest,canonical

EYES={"left":.235,"center":0.,"right":-.235}


def calibration(view):
    y=EYES[view]
    return depth.Camera((.002,y,1.475),(.873,.074,.807))


def mount(view):
    """Mass and solid camera envelope are part of the robot throughout each simulated run."""
    camera=calibration(view)
    y=EYES[view]
    parts=[]
    for tag in ((1,-1) if y==0 else ((1,) if y>0 else (-1,))):
        parts.append(room.block("riser"+str(tag),(-.065,.235*tag,1.431),(.013,.013,.066),room.STEEL,mass=.069))
    if not y:
        parts.append(room.block("camera_tie",(-.065,0.,1.510),(.013,.248,.013),room.STEEL,mass=.196))
    parts.append(room.block("camera_seat",(-.046,y,1.494),(.022,.014,.013),room.DARK,mass=.047))
    center=np.array(camera.eye)-.025*camera.axes[2]
    parts.append(room.block("depth_unit",center,(.054,.017,.017),room.DARK,mass=.116,
                            extra=f'xyaxes="{room.vec(camera.axes[:2].ravel())}"'))
    return "".join(parts)


def configuration(c,d):
    z=domain.program(c,d)
    z.update(design="outboard155",neutral=True,short_end="ab",low_return=True,swing=True,
             camera_mount=c["camera_mount"])
    return z


def environment(c):
    if "room_spec" in c:
        return c["room_spec"]
    if c["cell"]=="nominal":
        return layout.nominal(c["task"])
    return domain.conditions(c)


def initial(c,d):
    # Neither scene geometry nor task-specific motion changes stow for a better view.
    pose=np.r_[0.,motion.stowed().ravel()]
    p=SimpleNamespace(gap=.092,path=SimpleNamespace(values=pose[None]))
    return room.build(configuration(c,d),p)[:4]


def camera_frame(c,m,v):
    camera=calibration(c["camera_mount"])
    sensor=depth.Synthetic(camera,c["seed"],blind=c.get("blind",0))
    return camera,sensor,sensor.read(m,v)


def labels(m,v,sensor,hide_robot):
    """Independent scorer. Optionally remove robot occlusion for a counterfactual count."""
    raw=m.geom_group.copy()
    mask=np.array([1,0,1,1,1,1],dtype=np.uint8)
    n=len(sensor.vec)
    ids=np.empty(n,np.int32)
    ds=np.empty(n)
    try:
        if hide_robot:
            m.geom_group[:]=(m.body_rootid[m.geom_bodyid]==m.body("base").id)
        extra=(None,) if mj.mj_version()>=4001000 else ()
        mj.mj_multiRay(m,v,sensor.origin,sensor.vec.ravel(),mask if hide_robot else None,1,-1,
                       ids,ds,*extra,n,3.2)
    finally:
        m.geom_group[:]=raw
    z=ds*sensor.cos
    ids[(z<=.28)|(z>=3.)]=-1
    return ids.reshape(sensor.cam.height,sensor.cam.width)


def visible(k,m,v,sensor,image):
    article=m.body_rootid[m.geom_bodyid]==m.body("article").id
    if k in layout.FURNITURE:
        names=["bar"]
    elif k=="palmbrush":
        names=["grip"]
    elif k=="spoon":
        names=["stem"]
    elif k=="shelf":
        names=["jar"]
    elif k=="bin":
        names=["long1","long-1"]
    elif k in (*layout.DISHES,"sink","rack"):
        names=[m.geom(i).name for i in np.flatnonzero(article) if m.geom(i).name.startswith("wall")]
    else:
        names=[]
    target=np.flatnonzero(article) if not names else [m.geom(n).id for n in names]
    tag=labels(m,v,sensor,False)
    unobstructed=labels(m,v,sensor,True)
    measured=(image>0)
    observed=np.isin(tag,target)
    available=observed&measured
    count=int(available.sum())
    def span(index):
        return int(np.ptp(index)+1) if len(index) else 0
    iy,ix=np.nonzero(available)
    heights=span(iy)
    widths=span(ix)
    open_view=int(np.isin(unobstructed,target).sum())
    in_view=int(observed.sum())
    hidden=max(0,open_view-in_view)
    return dict(handle_px=count,article_px=int((np.isin(tag,np.flatnonzero(article))&measured).sum()),
                width_px=widths,height_px=heights,clear_px=open_view,visible_px=in_view,
                blocked_px=hidden,blocked_fraction=hidden/open_view if open_view else None,
                image_px=int(measured.sum()),image_sha256=digest(image.astype("<u2").tobytes()),
                evidence=bool(count>=40 and min(widths,heights)>=4 and max(widths,heights)>=10))


def solve(c,row,capture=None):
    if c["mode"]!="A" or capture:
        raise ValueError("Static range visibility only")
    d=environment(c)
    b,m,v,xml=initial(c,d)
    _,sensor,image=camera_frame(c,m,v)
    z=visible(c["task"],m,v,sensor,image)
    z.update(view=c["camera_mount"],room_sha256=digest(canonical(d).encode()),
             total_kg=m.body_subtreemass[m.body("base").id])
    events=[] if z["evidence"] else ["visibility"]
    row.update(metrics=z,outcome="fail" if events else "pass",assets_sha256=digest(xml.encode()),
               events=events,event_s={k:0. for k in events},cause="observation" if events else "none")
