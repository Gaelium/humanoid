"""Dimensions for F39m test strip. X along a slot, Y across, +Z open, mm."""
from math import cos,sin
from robot import follower_fit as fit
from scripts.follower_trials import selected
from robot.ledger import records

WIDTH=40.
HEIGHT=42.
BASE=1.70
WALL=5.10
CAP=2.
ROOF=BASE+fit.DEPTH
LEDGE=3.
TIP=2.
EPS=1.e-6
ANGLES=(-fit.STOP,-.270,-.1195,-.003,0.,.003,.1195,.270,fit.STOP)
BOARD=[(-20.,0.),(20.,0.),(20.,42.),(-18.,42.),(-20.,40.)]
BLOCKS={"old_shoe":(1.,4.80,4.88),"long_shoe":(1.50,4.80,5.18),
        "wide_reject":(1.50,5.05,5.18),"depth_short":(4.,3.50,5.18),
        "depth_flush":(4.,3.50,5.30),"depth_reject":(4.,3.50,5.45)}


def channels():
    data=sorted((r for r in records(batch="follower") if r["outcome"] in ("pass","fail")),
                key=lambda r:r["case"])
    assert len(data)==180
    choice=selected(data)
    for i,r in enumerate(choice):
        c=r["initial"]
        assert c["track"]==i and c["error_um"]==15
        assert (c["thickness"],fit.WIDTH,c["length"])==BLOCKS["long_shoe"]
        for j in range(2):
            inner=c["inner"] if j else fit.INNER[i]
            t=c["thickness"] if j else 1.
            l=c["length"] if j else 4.88
            src=next(q for q in data if q["initial"]==dict(c,inner=inner,thickness=t,length=l))
            k=i*2+j
            yield dict(label="ABCD"[k],track=i,center=6.+10.*k,thickness=t,length=l,
                       id=src["id"],**fit.dimensions(i,inner,t))


def slot(ch):
    end=ch["end"]
    head=ch["head"]
    inner,outer=ch["inner"],ch["outer"]
    w=.5*fit.CHANNEL
    loop=[(-end,-w),(-head,-w),(-head,-inner),(head,-inner),(head,-w),(end,-w),
          (end,w),(head,w),(head,outer),(-head,outer),(-head,w),(-end,w)]
    return [(x,y+ch["center"]) for x,y in loop]


def pose(ch,theta):
    if abs(theta)>fit.STOP:
        raise ValueError("Outside the swept fit range")
    x=ch["radius"]*sin(theta)
    y=ch["center"]+ch["radius"]*(cos(theta)-1.)
    t=ch["thickness"]
    return dict(pin=(x,y),shoe_centers=[d*(max(d*x+fit.PIN,ch["head"])+t*.5)
                                          for d in (-1.,1.)])
