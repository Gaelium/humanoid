"""Two opposed pinch grasps and a free, self-contacting towel on a slotted worktop."""
import math

import mujoco as mj
import numpy as np

from .ledger import digest,ROOT,atomic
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
    material = f'<elasticity young="{c.get("young",55000)}" poisson=".25" damping=".001" thickness="{c.get("thickness",.003)}" elastic2d="{elastic}"/>' if c.get("young",55000)>0 else ""
    extra='internal="true" ' if c.get("internal") else ""
    mesh=f'type="grid" dim="2" count="{nx} {ny} 1" spacing="{vec([L/(nx-1),W/(ny-1),.04])}"'
    if "crease" in c:
        if (nx-1)%3 or not X<c["crease"]<X+2*L/3:
            raise ValueError("invalid parallel folds")
        xs=np.interp(np.arange(nx),np.linspace(0,nx-1,4),[X,c["crease"],X+2*L/3,X+L])-X-L/2
        xy=[[x,y,0.] for x in xs for y in np.linspace(-W/2,W/2,ny)]
        cells=[i*ny+j for i in range(nx-1) for j in range(ny-1)]
        faces=[[k,k+ny,k+ny+1,k,k+ny+1,k+1] for k in cells]
        mesh=f'type="direct" dim="2" point="{vec(np.ravel(xy))}" element="{" ".join(map(str,np.ravel(faces)))}"'
    return f"""
        <flexcomp name="towel" {mesh} pos="{vec(center)}"
                  radius="{radius}" mass="{c.get('mass',.2)}" rgba=".08 .62 .58 1">
          <contact {extra}selfcollide="auto" friction="{friction} .002 .0001" condim="3"
              solref="{c.get('cloth_contact',.004)} 1" solimp=".95 .995 .001"/>
          {eq}
          {material}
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
    if c.get("rotate"):
        pitch = c.get("pitch",1.2)
        release = c.get("release",.048)
        height = c.get("rise",.205)
        end += c.get("advance",0.)
        rows = [[0,.246,z,0],[1.15,grip,z,0],[1.6,grip,z,0],
                [4.,grip+.055,z+.135,pitch*.48],[5.8,(grip+end)/2,z+height,pitch],
                [7.9,end-.055,z+.132,pitch],[9.25,end,HEIGHT+release,pitch],
                [9.85,end,HEIGHT+release,pitch],[12.1,end-.06,z+.227,pitch*.65],
                [13.,end-.06,z+.227,pitch*.65]]
    if c.get("early"):
        end = c.get("target_x",.775)
        pitch = c.get("pitch",1.10)
        release = c.get("release",.082)
        rows = [[0,.246,z,0],[1.15,grip,z,0],[1.6,grip,z,0],
                [4.,grip+.075,z+.140,pitch*.52],[5.8,.54,z+.190,pitch],
                [7.65,.655,z+.080,pitch],[9.25,end,HEIGHT+release,pitch],
                [9.85,end,HEIGHT+release,pitch],[12.1,end-.06,z+.215,pitch*.65],
                [13.,end-.06,z+.215,pitch*.65]]
    if c.get("laydown"):
        angle = c.get("final_pitch",1.35)
        x_end = c.get("final_x",.775)
        if c["laydown"]=="taper":
            rows[6][1],rows[6][3] = x_end,angle
            rows[7][1],rows[7][3] = x_end,angle
        else:
            # Sweep a raised edge with the separated pads before final retreat.
            rows[8:] = [[11.55,x_end,HEIGHT+.083,angle],
                        [13.05,.813,HEIGHT+.073,.92],
                        [15.35,.72,z+.215,.80],[16.25,.72,z+.215,.80]]
    tempo = c.get("tempo",1.)
    for p in rows:
        p[0] *= tempo
    return Path(rows),Y,1.2*tempo,1.6*tempo,(9.4 if c.get("rotate") or c.get("early") else 8.35)*tempo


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
    if c.get("bar"):
        b.bodies.append(f"""
        <body name="rail" pos=".56 0 .837">
          <joint type="slide" axis="0 0 1" range="-.015 .10" damping="2"/>
          <geom type="capsule" name="crease" fromto="0 -.24 0 0 .24 0"
              size=".006" mass="{c.get('bar_mass',.5)}" rgba=".90 .53 .16 1"/>
        </body>""")
    xml = b.xml().replace('iterations="35"',f'solver="{c.get("solver","Newton")}" iterations="{c.get("iterations",35)}"')
    m,v,xml = b.create(xml)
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
    grip_samples = 0
    peak = self_contacts = 0.
    iterations = 0
    frames = 0
    release_at = None
    sample = round(.005/b.dt)
    steps = round(path.duration/b.dt)
    previous = pts.copy()
    wrench = np.zeros(6)
    traces = ["t,x,y,z,theta,gap,cloth_x,cloth_z,inner_x,inner_z,mid_x,mid_z,last_x,last_z,base_x,left_N,right_N,rear_N,static_mm,held,iterations,pad_N,other_N,self_N"]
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
        iterations = max(iterations,int(np.max(v.solver_niter)))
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
            kept += both
            grip_samples += 1
            rising = np.maximum(rising,pts[idx,2]-HEIGHT)
        if t>release and not held and release_at is None:
            release_at = t
        if c.get("probe") and i%round(.05/b.dt)==0:
            section = pts.reshape(nx,ny,3)[:,idx[0]]
            q = v.joint("apitch").qpos[0]
            forces = np.zeros(3)
            for ci,(x1,x2) in enumerate(pairs):
                if -1 in (x1,x2):
                    mj.mj_contactForce(m,v,ci,wrench)
                    category = 0 if x1 in mon.pad else 2 if x1==x2 else 1
                    forces[category] += wrench[0]
            values = [t,*v.site("atcp").xpos,q,sum(v.qpos[servo.gap_q[:2]]),
                      *section[[0,1,nx//2,-1]][:,[0,2]].ravel(),v.qpos[0],*mon.loads,
                      mon.static*1000,len(held),max(v.solver_niter),*forces]
            traces.append(",".join(f"{val:.6g}" for val in values))
            if i%round(.5/b.dt)==0:
                atomic(ROOT/".local/traces"/(row["id"]+".csv"),"\n".join(traces)+"\n")
        if capture and t+1e-6>=frames/capture.fps:
            from .film import camera
            cams = [camera((.43,0,.76),1.77,142,-47),camera(v.site("btcp").xpos,.51,119,-15)]
            phase = "Approach" if t<close else "Pinch" if t<lift else "Fold" if t<release else "Release" if t<release+.45 else "Retreat"
            if c.get("laydown")=="sweep" and release+.45<=t<13.05*c.get("tempo",1.):
                phase="Open-pad sweep"
            capture.frame(m,v,t,dict(grips=int(both.sum()),lift_mm=np.min(pts[idx,2]-HEIGHT)*1000,
                    strain=strain*100,error=folded(pts,initial,nx,ny)["fold_mm"]),
                    cams,[("Pinch pairs","grips","",None),("Edge height","lift_mm","mm",None),
                     ("Max current strain","strain","%",25),("Fold error","error","mm",None)],phase)
            frames += 1
    if c.get("probe"):
        atomic(ROOT/".local/traces"/(row["id"]+".csv"),"\n".join(traces)+"\n")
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
                 held_fraction=kept/max(1,grip_samples),strain=peak,self_contacts=self_contacts,
                 release_s=release_at,retreat_mm=clearance*1000,on_board=on_board,
                 settled_mps=settled,steps=steps,duration_s=path.duration,iterations=iterations,
                 end_mm=np.rint(1000*pts).astype(int).tolist()))
    if "strain" in row["events"]:
        row["cause"]="simulation"
