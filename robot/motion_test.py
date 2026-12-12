"""Cloth-only boundary validation. Never attach simulated robot hands to particles."""
import time
import numpy as np
import warp as wp

from .ledger import digest
from .textile import markers,rectangle,resample
from .weave import World,device,timing


@wp.kernel
def drive(clock:wp.array(dtype=int),corners:wp.array2d(dtype=wp.vec3),
          last:int,sub:int,goal:wp.array(dtype=wp.vec3)):
    i=wp.tid()
    frame=clock[0]//sub
    w=float(clock[0]%sub+1)/float(sub)
    goal[i*last]=wp.lerp(corners[frame,i],corners[frame+1,i],w)


@wp.kernel
def sample(clock:wp.array(dtype=int),sub:int,ids:wp.array(dtype=int),
           x:wp.array(dtype=wp.vec3),out:wp.array2d(dtype=wp.vec3)):
    if (clock[0]+1)%sub==0:
        j=wp.tid()
        out[clock[0]//sub,j]=x[ids[j]]


@wp.kernel
def advance_time(clock:wp.array(dtype=int)):
    clock[0]=clock[0]+1


class Hanger:
    def __init__(self,corners,indices,sub):
        self.corners=wp.array(corners,dtype=wp.vec3)
        self.ids=wp.array(indices.ravel(),dtype=int)
        self.last=int(indices[0,-1])
        self.sub=sub
        self.out=wp.zeros((len(corners)-1,indices.size),dtype=wp.vec3)
        self.clock=wp.zeros(1,dtype=int)

    def build(self,b):
        pass

    def reset(self,w):
        if w.control.particle_target_q is None:
            raise RuntimeError("Missing kinematic targets")
        self.clock.zero_()
        self.out.zero_()

    def before(self,w,a,b):
        wp.launch(drive,2,inputs=[self.clock,self.corners,self.last,self.sub,w.control.particle_target_q])

    def after(self,w,a,b):
        wp.launch(sample,len(self.ids),inputs=[self.clock,self.sub,self.ids,b.particle_q,self.out])
        wp.launch(advance_time,1,inputs=[self.clock])


def rigid(ends,first):
    """Move the initial marker field by the hanger's translation and yaw."""
    delta=ends[:,1]-ends[:,0]
    yaw=np.unwrap(np.arctan2(delta[:,1],delta[:,0]))
    cs,sn=np.cos(yaw-yaw[0]),np.sin(yaw-yaw[0])
    r=np.repeat(np.eye(3)[None],len(ends),axis=0)
    r[:,0,0]=cs
    r[:,1,1]=cs
    r[:,0,1]=-sn
    r[:,1,0]=sn
    mid=.5*(ends[:,0]+ends[:,1])
    return np.einsum("tij,nj->tni",r,first-mid[0])+mid[:,None]


def score(values,pred):
    frames,nr,nc,_=values.shape
    ends=values[:,0,[0,-1]]
    truth=values.reshape(frames,-1,3)
    baseline=rigid(ends,truth[0])
    target=truth[60:]
    mask=np.ones(nr*nc,bool)
    mask[[0,nc-1]]=False
    errors=np.linalg.norm(pred[59:]-target,axis=2)*1000
    free=errors[:,mask]
    reference=np.linalg.norm((baseline[60:]-target)[:,mask],axis=2)*1000
    constrained=np.max(np.linalg.norm(pred[:,~mask]-ends[1:],axis=2))*1000
    def rmse(x):
        return np.sqrt(np.mean(x*x))
    last=free[:,-nc:]
    out=dict(rmse_mm=rmse(free),p50_mm=np.median(free),p95_mm=np.percentile(free,95),
             worst_mm=np.max(free),baseline_mm=rmse(reference),hem_mm=rmse(last),
             pin_mm=constrained,free_points=int(mask.sum()),frames=len(free),
             within_3mm=np.mean(free<=3.),all_in_3mm=bool(np.max(free)<=3.),
             errors_by_marker_mm=np.sqrt(np.mean(free**2,axis=0)),
             bins_mm=[[i/120+.5,round(rmse(free[i:i+30]),3),round(rmse(reference[i:i+30]),3)]
                      for i in range(0,len(free),30)])
    events=[k for k,failed in (("corner",constrained>.1),("rigid_better",out["rmse_mm"]>=out["baseline_mm"]),
             ("rmse",out["rmse_mm"]>15),("tail",out["p95_mm"]>30)) if failed]
    return out,events


def solve(c,row,capture=None):
    source,raw=markers(c["trial"])
    length=c.get("frames") or len(source)-1
    values=source[:length+1]
    if len(values)!=length+1 or not np.isfinite(values).all():
        raise ValueError("Incomplete measurement")
    sub=c["substeps"]
    if sub%2 or not np.isclose(c["dt"],1/(120*sub),atol=1e-10,rtol=0.):
        raise ValueError("Incompatible sample clock")
    nx,ny=shape=c["mesh"]
    ids=np.arange(nx*ny).reshape(shape)[::(nx-1)//2,::(ny-1)//3]
    if (nx-1)%2 or (ny-1)%3 or ids.shape!=values.shape[1:3]:
        raise ValueError("Marker nodes must coincide")
    corners=values[:,0,[0,-1]]
    sheet=rectangle(shape,c["size"],c.get("diagonal","alternate"))
    initial=resample(values[0],shape).reshape(-1,3)
    row["assets_sha256"]=digest((raw+sheet.hash()).encode())
    setup=time.perf_counter()
    with device(c,650+len(initial)//7) as meter:
        guide=Hanger(corners,ids,sub)
        world=World(c,sheet,initial,pins=[0,ny-1],moving=guide)
        world.prepare(sub)
        perf=dict(setup_s=time.perf_counter()-setup)
        with timing(meter,perf):
            for i in range(length):
                world.tick()
                if meter and (i+1)%60==0:
                    meter.wp.synchronize_device(meter.dev)
                    meter.check()
        metrics,events=world.scores()
        perf.update(steps_s=length*sub/perf["wall_s"],sim_s_per_s=length/(perf["wall_s"]*120))
        if guide.clock.numpy()[0]!=length*sub:
            events.append("clock")
        predicted=guide.out.numpy().astype(float)
        if not np.isfinite(predicted).all():
            events.append("nonfinite")
        else:
            stats,extra=score(values,predicted)
            metrics.update(stats)
            events.extend(extra)
        row.update(metrics=metrics,performance=perf,events=events,
                   outcome="fail" if events else "pass",cause="simulation" if events else "none")
