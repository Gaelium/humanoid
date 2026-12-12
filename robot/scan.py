"""Score both head estimators on each unseen range image. No motion."""
import math

from . import register, depth, stand, floor
from .ledger import digest


def solve(c,row,capture=None):
    _,m,v,xml,s=stand.build(c)
    row["assets_sha256"]=digest(xml.encode())
    sensor=depth.Synthetic(register.FLOOR,c["seed"])
    z=sensor.read(m,v)
    shape=floor.TOOLS[c["tool"]]
    metrics=dict(frame_sha256=digest(z.tobytes()),valid_pixels=int((z>0).sum()))
    events=[]
    try:
        fit=register.tool(sensor.cam.cloud(z),shape[2],footprint=shape[5]+.011)
        dx,dy,a=c["park_shift"]
        position=math.hypot(fit.x-floor.START-dx,fit.y-dy)
        error=math.degrees(abs(fit.yaw-a))
        metrics.update(shaft_points=fit.points,position_mm=position*1000,
                       pca_deg=math.degrees(abs(fit.pca_yaw-a)),angle_deg=error,
                       slope_deg=math.degrees(abs(fit.slope-s.angle)))
        if position>.005:
            events.append("location")
        if error>1.:
            events.append("heading")
    except register.Missing as exc:
        events.append(str(exc))
    row.update(metrics=metrics,events=events,cause="perception" if events else "none",
               outcome="fail" if events else "pass")
