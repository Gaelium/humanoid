"""Optional F38t camera of the stationary trigger. Never writes to the plant."""
import math
from .film import camera

START=-400
END=800
EVERY=5


def relative(i,release,dt):
    tick=i-round(release/dt)
    stride=round(EVERY*.001/dt)
    if tick%stride:
        return None
    stamp=(tick//stride)*EVERY
    if not START<=stamp<END:
        return None
    if not math.isclose(stride*dt,.005) or not math.isclose(release,dt*round(release/dt)):
        raise ValueError("Alignment of the release window is required")
    return stamp


def draw(capture,m,v,t,stamp,dt,travel,reader,target):
    # Keep the handle in the field as the button springs outward.
    focus=v.geom("trigger").xpos
    cams=[camera(focus,.213,180.,-6.),camera((.49,0.,.65),2.30,122.,-20.)]
    request=-.5*(reader.a[0]+reader.c[0])
    values=dict(offset_ms=stamp,close_N=request,spring_N=-reader.force,trigger=1000.*travel,
                target_N=target,end_ms=stamp+1000.*dt)
    guard=stamp>=170
    fields=[("From release","offset_ms","ms",None),("Close request","close_N","N",None),
            ("Spring load","spring_N","N",None),("Button travel","trigger","mm",1.60 if guard else None)]
    phase="Check switch" if guard else "Open" if request<0. else "Hold"
    capture.frame(m,v,t,values,cams,fields,f"{target} N parked   /   {phase}")
