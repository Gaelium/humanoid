"""Two opposed pinch grasps and a free, self-contacting towel on a slotted worktop."""
import math

import mujoco as mj
import numpy as np

from .ledger import digest
from .machine import Build, DESIGNS, Servo, vec
from .monitor import Monitor
from .path import Path

HEIGHT = .82
X = .32


def table(c,y):
    pieces = []
    # Rectangular reliefs cut from the leading edge. No hidden cloth supports.
    front = c.get("front",.307)
    end = c.get("end",.88)
    cut = .41 if c.get("slot",True) else front
    def slab(name,x1,x2,y1,y2):
        if x2-x1>1e-6 and y2-y1>1e-6:
            pieces.append(f'<geom type="box" name="{name}" size="{vec([(x2-x1)/2,(y2-y1)/2,.017])}" '
                          f'pos="{vec([(x2+x1)/2,(y2+y1)/2,HEIGHT-.017])}" '
                          'rgba=".69 .59 .47 1" friction=".55 .003 .0001"/>')
    w = c.get("board",.305)
    half = c.get("slot_width",.12)/2
    slab("main",cut,end,-w,w)
    slab("outer1",front,cut,-w,-y-half)
    slab("inner",front,cut,-y+half,y-half)
    slab("outer2",front,cut,y+half,w)
    pieces.append(f'<geom name="support" type="box" size=".175 .205 .392" '
                  f'pos=".62 0 .392" rgba=".25 .37 .43 1"/>')
    return "".join(pieces)


def fabric(c):
    nx,ny = c.get("mesh",[9,7])
    L,W = c.get("length",.48),c.get("width",.36)
    radius = c.get("radius",.005)
    elastic = c.get("elastic","bend")
    friction = c.get("mu",.55)
    center = (X+L/2+c.get("dx",0),c.get("dy",0),HEIGHT+radius+.00035)
    eq = '<edge equality="true" solref=".005 1" solimp=".95 .995 .001"/>' if elastic=="bend" else ""
    return f"""
        <flexcomp name="towel" type="grid" dim="2" count="{nx} {ny} 1"
                  spacing="{vec([L/(nx-1),W/(ny-1),.04])}" pos="{vec(center)}"
                  radius="{radius}" mass="{c.get('mass',.2)}" rgba=".08 .62 .58 1">
          <contact selfcollide="auto" friction="{friction} .002 .0001" condim="3"
              solref="{c.get('cloth_contact',.004)} 1" solimp=".95 .995 .001"/>
          {eq}
          <elasticity young="{c.get('young',55000)}" poisson=".25"
              damping=".001" thickness="{c.get('thickness',.003)}" elastic2d="{elastic}"/>
        </flexcomp>"""


def motion(c):
    Y = c.get("grip_y",.108)
    r = c.get("radius",.005)
    grip = X+c.get("inset",.018)
    end = X+c.get("length",.48)-c.get("inset",.018)
    # Horizontal pinch across z. Opposing rolls expose the lower and upper pad.
    z = HEIGHT+r
    pitch = c.get("pitch",0.)
    release = c.get("release",.105)
    rows = [[0,.246,z,0],[1.15,grip,z,0],[1.6,grip,z,0],
            [3.35,grip+.042,z+.155,0],[5.1,(grip+end)/2,z+.25,0],
            [7.,end-.04,z+.16,pitch],[8.2,end,HEIGHT+release,pitch],
            [8.8,end,HEIGHT+release,pitch],[10.5,end-.05,z+.23,0],
            [11.5,end-.05,z+.23,0]]
    tempo = c.get("tempo",1.)
    for p in rows:
        p[0] *= tempo
    return Path(rows),Y,1.2*tempo,1.6*tempo,8.35*tempo


def poses(values,y):
    x,z,pitch = values
    return [[x,side*y,z,0,pitch,side*math.pi/2] for side in (1,-1)]


def build(c):
    path,y,close,lift,release = motion(c)
    b = Build(DESIGNS[c["design"]],c.get("dt",.001),c.get("contact",.005))
    b.base(list(zip((1,-1),poses(path.at(0)[0],y))),c.get("gap",.042))
    for tag in ("a","b"):
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    b.bodies += [table(c,y),fabric(c)]
    m,v,xml = b.create()
    return b,m,v,xml,path,y,close,lift,release


def folded(points,initial,nx,ny):
    mid = nx//2
    grid = points.reshape(nx,ny,3)
    folded_half = grid[:mid]
    far = grid[-mid:][::-1]
    start = initial.reshape(nx,ny,3)
    err = np.linalg.norm(folded_half[:,:,:2]-far[:,:,:2],axis=2)
    shifted = np.linalg.norm(far[:,:,:2]-start[-mid:][::-1,:,:2],axis=2)
    over = np.mean(folded_half[:,:,0]>np.mean(start[mid,:,0]))
    return dict(fold_mm=np.median(err)*1000,p90_mm=np.percentile(err,90)*1000,
                stationary_mm=np.median(shifted)*1000,across=over)


def solve(c,row,capture=None):
    b,m,v,xml,path,y,close,lift,release = build(c)
    row["assets_sha256"] = digest(xml.encode())
    servo = Servo(b,m,v)
    mon = Monitor(b,m,v,servo)
    pads = [{m.geom(tag+k+"pad").id for k in "lr"} for tag in ("a","b")]
    allowed = {(p,-1) for p in mon.pad}
    initial = v.flexvert_xpos.copy()
    nx,ny = c.get("mesh",[9,7])
    assert m.nflex==1 and m.nflexvert==nx*ny
    pts = v.flexvert_xpos
    idx = [np.argmin(np.linalg.norm(initial[:,:2]-np.array([X,sign*y]),axis=1)) for sign in [1,-1]]
    rising = np.zeros(2)
    acquired = np.zeros(2,dtype=bool)
    kept = np.zeros(2)
    peak = self_contacts = 0.
    frames = 0
    release_at = None
    sample = round(.005/b.dt)
    steps = round(path.duration/b.dt)
    previous = pts.copy()
    for i in range(steps):
        t = i*b.dt
        if t+1e-7 >= servo.next:
            if t<close or t>=release:
                drive = np.clip(1200*(c.get("gap",.042)/2-v.qpos[servo.gap_q]),-9.,9.)
            else:
                drive = -min(1.,.15+(t-close)/.15)*c.get("squeeze",7.)
            servo.drive(poses(path.at(t)[0],y),close=drive)
        mj.mj_step(m,v)
        if i%sample:
            continue
        if v.time<t or np.any(~np.isfinite(v.qpos)):
            row.update(outcome="fail",metrics={"instability_s":t},events=["solver"],cause="simulation")
            return
        pairs = mon.sample(t,sample*b.dt,allowed)
        held = {x for x,z in pairs if x in mon.pad and z==-1}
        both = np.array([len(held&p)==2 for p in pads])
        speed = np.linalg.norm(pts-previous,axis=1)/(sample*b.dt)
        previous[:] = pts
        strain = np.max(abs(v.flexedge_length/m.flexedge_length0-1))
        peak = max(peak,strain)
        self_contacts = max(self_contacts,sum(1 for a,g in pairs if a==g==-1))
        if close<t<=lift:
            acquired |= both
        if lift<t<release:
            mon.flag("grip",not both.all(),.10)
            kept += both*sample*b.dt
            rising = np.maximum(rising,pts[idx,2]-HEIGHT)
        if t>release and not held and release_at is None:
            release_at = t
        if capture and t+1e-6>=frames/capture.fps:
            from .film import camera
            cams = [camera((.43,0,.76),1.77,142,-47),camera(v.site("btcp").xpos,.51,119,-15)]
            phase = "Approach" if t<close else "Pinch" if t<lift else "Fold" if t<release else "Release" if t<release+.45 else "Retreat"
            capture.frame(m,v,t,dict(grips=int(both.sum()),lift_mm=np.min(pts[idx,2]-HEIGHT)*1000,
                    strain=strain*100,error=folded(pts,initial,nx,ny)["fold_mm"]),
                    cams,[("Pinch pairs","grips","",None),("Edge height","lift_mm","mm",None),
                     ("Peak strain","strain","%",25),("Fold error","error","mm",None)],phase)
            frames += 1
    metrics = folded(pts,initial,nx,ny)
    clearance = min(v.site(tag+"tcp").xpos[2]-HEIGHT for tag in "ab")
    on_board = np.mean((abs(pts[:,2]-HEIGHT)<=.06)&(pts[:,0]>=c.get("front",.307))&
                (pts[:,0]<=c.get("end",.88))&(abs(pts[:,1])<=c.get("board",.305)))
    settled = np.percentile(speed,95)
    for name,flag in [("acquire",not acquired.all()),("lift",np.min(rising)<.13),
                ("release",bool(held) or clearance<.08),("strain",peak>.25),
                ("alignment",metrics["fold_mm"]>45 or metrics["p90_mm"]>80),
                ("anchor",metrics["stationary_mm"]>45),("incomplete",metrics["across"]<.85),
                ("board",on_board<.95 or np.min(pts[:,2])<HEIGHT-.04),
                ("settle",settled>.05)]:
        mon.flag(name,flag)
    mon.finish(row,dict(**metrics,grasp=acquired.tolist(),lift_mm=rising*1000,
                 held_fraction=kept/(release-lift),strain=peak,self_contacts=self_contacts,
                 release_s=release_at,retreat_mm=clearance*1000,on_board=on_board,
                 settled_mps=settled,steps=steps,duration_s=path.duration,
                 end_mm=np.rint(1000*pts).astype(int).tolist()))
    if "strain" in row["events"]:
        row["cause"]="simulation"
