"""G3e. Carry a free edge across the ordinary counter with the common two-arm robot."""
import numpy as np

from . import home_motion as motion
from .fold_score import placement,longest_miss
from .metrology import footprint

SHAPE=(61,81)
TRAVEL=("Round edge","Crest","Over center","Lay down")
LANDMARKS=("Grip","Hold",*TRAVEL,"Release","Settle")


def extend(program,z,goal):
    if (z["task"]!="towel" or z["grasp"]!="ab" or abs(z["room"]["yaw"])>1.e-9 or
            not np.allclose(z["room"]["dims"][:2],[.24,.32])):
        raise ValueError("Use the declared bimanual towel and orientation")
    def moved(dx,dz):
        return {a:motion.moved(p,x=dx,z=dz) for a,p in goal.items()}
    for name,(dx,dz,seconds) in zip(TRAVEL,((.026,.091,.60),(.120,.108,1.18),
                                            (.204,.086,1.12),(.235,.010,1.40)),strict=True):
        program.add(name,seconds,moved(dx,dz),"ab")
    program.add("Release",1.60)
    program.add("Withdraw",1.46,moved(.235,.104))
    program.add("Settle",.82)


def indices(vertices):
    """Material pairs stay at the same 4 mm abscissae even when the grasp region refines."""
    xy=np.asarray(vertices)[:,:2]*1000.
    at=np.rint((xy+[120.,160.])/4.).astype(int)
    match=np.max(abs(4*at-xy-[120.,160.]),axis=1)<1.e-6
    grid=np.full(SHAPE,-1,dtype=int)
    if match.sum()!=grid.size or np.any(at[match]<0) or np.any(at[match]>=SHAPE):
        raise ValueError("Not the registered material grid")
    grid[tuple(at[match].T)]=np.flatnonzero(match)
    if grid.min()<0:
        raise ValueError("Missing material correspondence")
    return grid


def shape(sheet,grid,x):
    """Material mismatch and projection in a frame fixed to the initial center."""
    pos=x[grid.ravel()]
    score=placement(pos,sheet.vertices[grid.ravel()],SHAPE)
    a,b=[footprint(x,sheet.triangles,h)/footprint(sheet.vertices,sheet.triangles,h)
         for h in (.0005,.00025)]
    score.update(projection=b,raster=abs(a-b),projection_coarse=a,
                 useful_alignment=bool(score["fold_mm"]<=15 and score["p90_mm"]<=30
                                       and score["stationary_mm"]<=15))
    return score


def geometry_flags(s):
    return [k for k,bad in (("alignment",s["fold_mm"]>45 or s["p90_mm"]>80),
                         ("anchor",s["stationary_mm"]>45),("incomplete",s["across"]<.85),
                         ("ordering",s["above"]<.85),("area",not .43<=s["projection"]<=.62),
                         ("raster",s["raster"]>=.01)) if bad]


def possession(loads):
    a=np.asarray(loads)
    if a.ndim!=2 or a.shape[1]!=2 or not np.isfinite(a).all():
        raise ValueError("Both jaws need a full sample history")
    contact=a>=.05
    fractions=contact.mean(axis=0)
    loss=[5*longest_miss(row) for row in contact.T]
    return dict(occupancy=fractions,loss_ms=loss,both=float(np.mean(contact.all(axis=1))),
                carry_ok=bool(fractions.min()>=.9 and max(loss)<60))


class Record:
    def __init__(self,task):
        self.grid=indices(task.facets[-1].vertices)
        self.sections={round(task.p.path.t[task.p.names.index(s)+1]*200)-1:s for s in LANDMARKS}
        self.state=dict(loads=[],peak_mm=[0.,0.],profiles=[])

    def sample(self,task,t,phase):
        k=round(t*200)
        xyz=task.x-task.origin
        if phase in TRAVEL:
            self.state["loads"].append(task.forces[0].reshape(2,2).min(axis=1).tolist())
            for i,tcp in enumerate(task.tcp):
                ids,start=task.patches[i]
                shift=np.linalg.norm(task.x[ids]-tcp-start,axis=1)
                high=self.state["peak_mm"]
                high[i]=max(high[i],float(1000*np.percentile(shift,90)))
        if k in self.sections:
            if phase!=self.sections[k]:
                raise ValueError("Unexpected phase boundary")
            # Sections through the center line and the positive-y grasp. Both hems at 16 mm.
            mm=np.round(xyz[self.grid]*1000,3)
            self.state["profiles"].append(dict(s=t,phase=phase,center=mm[:,40].tolist(),
                 finger=mm[:,62].tolist(),near=mm[0,::4].tolist(),far=mm[-1,::4].tolist()))

    def finish(self,task,earlier):
        a=shape(task.facets[-1],self.grid,task.x-task.origin)
        grip=possession(self.state["loads"])
        t0=task.p.path.t[task.p.names.index(TRAVEL[0])]
        assert len(self.state["loads"])==round(200*(task.release-t0))
        assert [s["phase"] for s in self.state["profiles"]]==list(LANDMARKS)
        flags=geometry_flags(a)
        for k in flags:
            task.mon.flag(k,True)
        task.mon.flag("transport",not grip["carry_ok"])
        task.mon.flag("withdrawal",earlier["retreat_mm"]<80)
        return dict(**a,**grip,transport_s=task.release-t0,geometry_pass=not flags,
                    carry_drift_mm=self.state["peak_mm"],profiles=self.state["profiles"])
