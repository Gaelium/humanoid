"""F35f. Attribute local changes of kinetic energy up to the first rejected proposal."""
import numpy as np

WINDOW=(4.80,5.36)
TIMES_MS=(.1,.5,1.,5.,20.,100.,500.)
SPEED=(1.,2.,5.,8.,10.)


def neighborhood(vertex,faces,hinges):
    triangles=faces[(faces==vertex).any(axis=1)].astype(int)
    incident=hinges[(hinges==vertex).any(axis=1)].astype(int)
    ids=np.unique(np.concatenate([triangles.ravel(),incident.ravel()]))
    ids=np.r_[vertex,ids[ids!=vertex]]
    if not len(triangles) or not len(incident) or len(ids)>32:
        raise ValueError("Expect a complete local mesh at the watched vertex")
    def local(a):
        return (a[...,None]==ids).argmax(axis=-1)
    return ids,local(triangles),local(incident)


def area_angle(x,rest,tri,hinges):
    length=lambda a:np.linalg.norm(a,axis=-1)
    def areas(p):
        a,b,c=[p[...,tri[:,j],:] for j in range(3)]
        return length(np.cross(b-a,c-a))
    ratio=(areas(x)/areas(rest)).min(axis=1)
    i,j,l,r=[x[:,hinges[:,k]] for k in range(4)]
    first=np.cross(j-i,l-i)
    second=np.cross(r-i,j-i)
    cross=length(np.cross(first,second))
    dot=np.sum(first*second,axis=-1)
    angle=np.arctan2(cross,dot).max(axis=1)
    if not np.all(np.isfinite(angle)) or not np.all(ratio>0):
        raise ValueError("Cannot assign local angle to a degenerate face")
    return ratio,angle


def summary(ids,rest,tri,hinges,masses,start,dt,velocity,position,components):
    # N+1 velocities include the unapplied proposal. Geometry is pre-step.
    v=velocity.astype(float)
    n=len(position)
    assert len(v)==n+1 and len(components)==n
    times=(start+np.arange(n))*dt
    area,angle=area_angle(position.astype(float),rest,tri,hinges)
    kinetic=.5e6*np.sum(v*v,axis=2)*masses
    speeds=np.linalg.norm(v[1:],axis=2)
    near=kinetic.sum(axis=1)
    work=np.einsum("tcj,tj->tc",components.astype(float),v[1:,0]+v[:-1,0])*(dt*.5e6)
    magnitudes=np.linalg.norm(components.astype(float),axis=2)
    assert np.all(np.isfinite(work))
    hand=np.flatnonzero(magnitudes[:,3]>1.e-6)
    def interval(a,b):
        effects=work[a:b].sum(axis=0)
        net=kinetic[b,0]-kinetic[a,0]
        total=np.abs(work[a:b]).sum()
        error=net-effects.sum()
        if abs(error)>.005+.001*total:
            raise ArithmeticError("Force stages do not explain local motion")
        return dict(steps=b-a,prior_uJ=kinetic[a,0],end_uJ=kinetic[b,0],work_uJ=effects,
                    gross_uJ=total,residual_uJ=error,
                    local_in_uJ=near[a],local_out_uJ=near[b],
                    maximum_m_s=speeds[a:b,0].max(),neighbors_m_s=speeds[a:b,1:].max(),
                    force_N=magnitudes[a:b].max(axis=0),
                    min_area=area[a:b].min(),angle_rad=angle[a:b].max())
    def first(level):
        k=np.flatnonzero(speeds[:,0]>=level)
        if not len(k):
            return None
        i=k[0]
        return dict(t_s=times[i],lead_us=(n-1-i)*dt*1.e6,step=start+i,speed_m_s=speeds[i,0],
                    point_mm=1000.*position[i,0],location_area=area[i],angle_rad=angle[i],
                    local_uJ=near[i+1],point_uJ=kinetic[i+1,0])
    # Ten adjacent 1 ms bins and ten more 0.1 ms bins ending on the proposal.
    edges=(50.,20.,10.,9.,8.,7.,6.,5.,4.,3.,2.,1.,.9,.8,.7,.6,.5,.4,.3,.2,.1,0.)
    bins=[]
    for a,b in zip(edges,edges[1:]):
        i,j=n-round(.001*a/dt),n-round(.001*b/dt)
        if not (0<=i<j<=n):
            raise ValueError("Logging window does not cover the pre-stop intervals")
        bins.append(dict(start_us=(i-n)*dt*1.e6,end_us=(j-n)*dt*1.e6,**interval(i,j)))
    return dict(ids=ids,start_step=start,end_step=start+n-1,first=[first(h) for h in SPEED],
                last_hand_s=times[hand[-1]] if len(hand) else None,
                window=interval(0,n),last=[interval(n-round(.001*a/dt),n) for a in TIMES_MS],bins=bins)
