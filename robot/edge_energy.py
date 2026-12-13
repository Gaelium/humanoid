"""F35g. Independent contact reconstruction on a fixed set of material samples.

Arrays contain pre-step states (time, incident sample, tip, xyz), in SI.
Stop before the rejected velocity proposal. No reaction is applied here.
"""
import numpy as np
from .constitutive import modulus

WINDOW=(5.325,5.360)
DURATIONS_MS=(.1,.5,1.,5.,20.)
REGIONS=("round","end","rim","back")


def norm(a):
    return np.linalg.norm(a,axis=-1)


def dot(a,b):
    return np.einsum("...i,...i->...",a,b)


def unit(a):
    return a/np.maximum(norm(a),1.e-30)[...,None]


def rounded(p,h):
    """Axis-aligned full pad. Circular nose on the lower end of a box."""
    q=p.copy()
    q[...,2]+=h[...,2]-h[...,0]
    low=q[...,2]<0.
    # The flat part is handled separately where the lower half-cylinder joins it.
    d=abs(p)-h
    a=np.maximum(d,0.)
    outside=norm(a)>1.e-9
    bd=np.where(outside,norm(a),np.max(d,axis=-1))
    bn=np.where(outside[...,None],unit(a),np.eye(3)[np.argmax(d,axis=-1)])*np.where(p>=0.,1.,-1.)
    cap=q[...,1:2]*np.array([0.,1.,0.])
    q[...,1]=0.
    radial=norm(q)-h[...,0]
    end=norm(cap)-h[...,1]
    ca=np.zeros_like(cap)
    ca[...,1]=np.where(cap[...,1]<0.,-1.,1.)
    r=unit(q)
    rim=(radial>0.)&(end>0.)
    edge=radial[...,None]*r+end[...,None]*ca
    nd=np.where(rim,norm(edge),np.maximum(radial,end))
    nn=np.where(rim[...,None],unit(edge),np.where((radial>end)[...,None],r,ca))
    area=np.where(low,np.where(rim,2,(radial<=end).astype(int)),3)
    return np.where(low,nd,bd),np.where(low[...,None],nn,bn),area


def force(c,p,h,slip,relative,mu,area):
    """One previous shear sample for each state, before the contact update."""
    k=area[None,:,None]*c.get("rubber",c["stiffness"])
    mass=c["density"]*area[None,:,None]
    d,n,region=rounded(p,h)
    overlap=np.maximum(c["radius"]-d,0.)
    v=dot(n,relative)
    tangent=relative-v[...,None]*n
    gamma=2.*c["damping"]*np.sqrt(k*mass)
    normal=np.where(overlap>0.,np.maximum(0.,k*overlap-gamma*v),0.)
    xi=slip-n*dot(slip,n)[...,None]+tangent*c["dt"]
    shear=.5*k[...,None]*xi+(gamma/np.sqrt(2.))[...,None]*tangent
    result=normal[...,None]*n-unit(shear)*np.minimum(norm(shear),mu*normal)[...,None]
    return dict(normal=.5*k*overlap**2,friction=.25*k*dot(slip,slip),force=result,
                distance=d,region=region)


def strain(c,rest,x,tri,hinges):
    ab=rest[tri[:,1:],:2]-rest[tri[:,:1],:2]
    area=.5*np.linalg.det(ab)
    assert np.all(area>0.)
    coeff=np.linalg.inv(ab)
    moved=x[:,tri[:,1:]]-x[:,tri[:,:1]]
    f=coeff@moved
    u=norm(f[:,:,0])-1.
    v=norm(f[:,:,1])-1.
    a,b,j,k=modulus(c)
    g=dot(f[:,:,0],f[:,:,1])
    membrane=.5*(a*u*u+b*v*v+2.*j*u*v+k*g*g)@area
    i,l,m,n=hinges.T
    edge=rest[l]-rest[i]
    weight=2.*dot(edge,edge)/norm(np.cross(edge,rest[m]-rest[n]))
    delta=x[:,l]-x[:,i]
    first=np.cross(delta,x[:,m]-x[:,i])
    second=np.cross(x[:,n]-x[:,i],delta)
    angle=np.arctan2(norm(np.cross(first,second)),dot(first,second))
    bend=.5*c["bend"]*(angle*angle)@weight
    return dict(membrane=membrane,bend=bend,stretch=np.max(np.maximum(abs(u),abs(v)),axis=1),
                shear=abs(g).max(axis=1),angle=np.max(angle,axis=1))


def measure(c,rest,tri,hinges,masses,ids,w,area,mu,half,p,relative,history,velocity,
            points,speeds,actual,stamp):
    # Discard the first state, which lacks an incoming tangential displacement.
    # The final position is before the stop. Every work interval ends there.
    assert c["gripper"]=="round" and c["order"]==2
    dt=c["dt"]
    data=force(c,p[1:],half,history[:-1],relative[1:],mu,area)
    elastic=strain(c,rest,points[1:],tri,hinges)
    speed=speeds[1:]
    time=(stamp[1:]-stamp[-1])*dt
    assert np.all(np.diff(time)>0.) and time[0]<-.020
    f=data["force"]
    local=np.sum(f*w[None,:,None,None],axis=(1,2))
    error=norm(local-actual[1:])
    ke=.5*np.sum(masses*dot(speed,speed),axis=1)
    normal=data["normal"].sum(axis=(1,2))
    tangential=data["friction"].sum(axis=(1,2))
    storage=normal+tangential
    # Each sample stays fixed in material coordinates. Average its two
    # velocities as for the watched vertex. The tip update uses its
    # current velocity for the pre-step relative speed in the friction law.
    vv=velocity[1:,None,:,:]
    material=relative[1:]+vv
    average=.5*(material+np.roll(material,-1,axis=0))
    work=dot(f,average).sum(axis=(1,2))*dt
    drive=dot(f,.5*(vv+np.roll(vv,-1,axis=0))).sum(axis=(1,2))*dt
    point=dot(local[:-1],(speed[:-1,0]+speed[1:,0])*.5)*dt
    load=norm(f)
    def extreme(field,d):
        i,j,k=np.unravel_index(np.argmax(d),d.shape)
        return dict(sample=int(ids[j]),tip=k,lead_us=-1.e6*time[i],
                    local_mm=1000.*p[i+1,j,k],region=REGIONS[data["region"][i,j,k]],
                    distance_mm=1000.*data["distance"][i,j,k],
                    overlap_mm=1000.*max(0.,c["radius"]-data["distance"][i,j,k]),
                    force_N=load[i,j,k],weight=w[j],value=d[i,j,k],metric=field)
    marks=[extreme("negative_distance",-data["distance"]),extreme("force_N",load),
           extreme("stored_uJ",1.e6*(data["normal"]+data["friction"]))]
    terms=dict(contact=normal,history=tangential,membrane=elastic["membrane"],
               bend=elastic["bend"],kinetic=ke,point=.5*masses[0]*dot(speed[:,0],speed[:,0]))
    def interval(t):
        n=round(.001*t/dt)
        i=-1-n
        a=sum(work[i:-1])
        b=sum(drive[i:-1])
        ds=storage[-1]-storage[i]
        return dict(ms=t,steps=n,sample_uJ=a*1.e6,tip_uJ=b*1.e6,vertex_uJ=sum(point[-n:])*1.e6,
                    storage_change_uJ=ds*1.e6,relative_plus_change_uJ=(a-b+ds)*1.e6,
                    start_uJ={k:v[i]*1.e6 for k,v in terms.items()})
    # Extra samples in the last millisecond resolve the hand release.
    lag=np.unique(np.rint(np.r_[np.linspace(0.,.001,51),np.linspace(.001,.005,21),
                                 np.linspace(.005,.020,16)]/dt).astype(int))[::-1]
    i=len(time)-1-lag
    summary=dict(windows=[interval(t) for t in DURATIONS_MS],maxima=marks,
                 peak_uJ={k:1.e6*np.max(u) for k,u in terms.items()},
                 terminal_uJ={k:1.e6*u[-1] for k,u in terms.items()},
                 max_stretch=max(elastic["stretch"]),max_shear=max(elastic["shear"]),
                 max_angle=max(elastic["angle"]),max_error_N=max(error),samples=len(ids),observations=len(time),
                 loaded_steps=int(np.sum(norm(local)>1.e-6)),
                 limit_N=.001,valid=bool(np.isfinite(error).all() and np.max(error)<=.001),
                 lead_us=-time[i]*1.e6,series_uJ={k:v[i]*1.e6 for k,v in terms.items()})
    return summary
