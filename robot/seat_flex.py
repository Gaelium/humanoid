"""Coupled small-motion support at the flat screw seat of a 64 mm shoe."""
from dataclasses import dataclass
from math import cos,pi
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import cad_load as cad
from .ledger import digest

ARM=.025
SCALE=np.array([1.,ARM,-ARM])
CLOCKS=(4000,8000,16000,32000)
CASES=((155.,0.,10.),(155.,0.,36.),(176.,25.,10.))
END=.090
RELEASE=.040
EXTENDED=.240
EXTREMA=((126.,52.),(170.,52.),(170.,32.),(184.,32.))


def cross(a):
    return np.array([[0.,-a[2],a[1]],[a[2],0.,-a[0]],[-a[1],a[0],0.]])


def location(side):
    if side not in (0,1):
        raise ValueError("Unknown jaw")
    return np.array([.130,.005*(1-2*side),0.])


def point(x,z):
    return np.array([1.,(x-130.)/25.,z/25.])


def shoe_metric(side):
    return cad.body("wrap",f"tip{side}")


def mass(side):
    """Rigid shoe mass matrix in the three equivalent translation coordinates."""
    g,c,j=shoe_metric(side)
    s=1-2*side
    v=np.array([[0.,0.,0.],[s,0.,0.],[0.,0.,0.]])
    w=np.array([[0.,0.,-1./ARM],[0.,0.,0.],[0.,s/ARM,0.]])
    v-=cross(c*.001-location(side))@w
    m=.001*g*v.T@v+w.T@(1.e-9*j)@w
    if np.linalg.eigvalsh(m).min()<=0.:
        raise ValueError("Invalid shoe acceleration")
    return m


@dataclass
class Modes:
    M:np.ndarray
    K:np.ndarray
    D:np.ndarray
    omega:np.ndarray
    axis:np.ndarray
    damping:np.ndarray
    stiffness:np.ndarray


def modes(side,C,zeta):
    """Use mass-normalized modes of an isolated rigid tip."""
    C=np.asarray(C,dtype=float)
    if (C.shape!=(3,3) or not np.allclose(C,C.T,atol=1.e-12,rtol=0.) or
            np.linalg.eigvalsh(C).min()<=0. or not 0.<zeta<1.):
        raise ValueError("Check compliance and damping")
    M=mass(side)
    K=1000.*np.linalg.inv(C)
    L=np.linalg.cholesky(M)
    inverse=np.linalg.inv(L)
    w2,axes=np.linalg.eigh(inverse@K@inverse.T)
    omega=np.sqrt(w2)
    raw=L@axes
    norm=np.linalg.norm(raw,axis=0)
    axis=(raw/norm).T
    k=w2*norm**2
    damping=2.*zeta*omega*norm**2
    D=axis.T@np.diag(damping)@axis
    np.testing.assert_allclose(axis.T@np.diag(k)@axis,K,rtol=1.e-9,atol=1.e-7)
    return Modes(M,K,D,omega,axis,damping,k)


def attach(parent,tendons,tag,side,C,zeta):
    model=modes(side,C,zeta)
    body=ET.SubElement(parent,"body",name=tag+"shoe")
    cad.inertia(body,shoe_metric(side))
    s=1-2*side
    axes=([0.,s,0.],[0.,0.,s],[1.,0.,0.])
    names=(tag+"flex",tag+"swing",tag+"bank")
    for j,(key,direction) in enumerate(zip(names,axes,strict=True)):
        ET.SubElement(body,"joint",name=key,type="slide" if j==0 else "hinge",
                      axis=cad.fmt(direction),pos=cad.fmt(location(side)),
                      limited="false",damping="0",armature="0",stiffness="0",frictionloss="0")
    for j,(u,k,b) in enumerate(zip(model.axis,model.stiffness,model.damping,strict=True)):
        elastic=ET.SubElement(tendons,"fixed",name=f"{tag}seat{j}",springlength="0",
                              limited="false",stiffness=f"{k:.16g}",damping=f"{b:.16g}")
        for name,coeff in zip(names,u*SCALE,strict=True):
            ET.SubElement(elastic,"joint",joint=name,coef=f"{coeff:.16g}")
    return body,model


def scene(side,C,zeta,hz):
    root=ET.Element("mujoco")
    ET.SubElement(root,"option",timestep=f"{1./hz:.16g}",integrator="implicitfast",gravity="0 0 0")
    world=ET.SubElement(root,"worldbody")
    tendons=ET.SubElement(root,"tendon")
    _,model=attach(world,tendons,"test",side,C,zeta)
    return ET.tostring(root,encoding="unicode"),model


def inspect(m,v,ref):
    """Compare passive and inertial forces with the intended linear model."""
    mj.mj_forward(m,v)
    result=np.zeros((3,3))
    mj.mj_fullM(m,result,v.qM)
    blocks=[result]
    for kind in ("qpos","qvel"):
        columns=[]
        for j in range(3):
            mj.mj_resetData(m,v)
            getattr(v,kind)[j]=1.e-5/SCALE[j]
            mj.mj_forward(m,v)
            columns.append(-v.qfrc_passive.copy()/(SCALE*1.e-5))
        blocks.append(np.stack(columns,axis=1))
    mj.mj_resetData(m,v)
    blocks[0]/=np.outer(SCALE,SCALE)
    return [np.linalg.norm(a-b)/np.linalg.norm(b) for a,b in zip(blocks,[ref.M,ref.K,ref.D],strict=True)]


def ramp(t):
    return 0. if t>=RELEASE-1.e-10 else .5-.5*cos(pi*min(1.,t/.020))


def envelope():
    """Max of first-order |Y| over the two projected shoe rectangles."""
    return np.array([point(x,j*z) for x,z in EXTREMA for j in (-1.,1.)])


def settle(times,u,target):
    """Last departure and confirmation delay for three different observables."""
    elapsed=times-RELEASE
    result={}
    for key,a in zip(("general","point","shoe"),
                     (u,(u@target)[:,None],u@envelope().T),strict=True):
        y=np.max(abs(a),axis=1)
        bad=np.flatnonzero(y>.01)
        first=1+bad[-1] if len(bad) else 0
        known=first<len(times) and times[first]+.005<=times[-1]+1.e-10
        result[key]=dict(settled_ms=1000.*elapsed[first] if known else None,
                         last_over_ms=1000.*elapsed[bad[-1]] if len(bad) else None,
                         peak_mm=np.max(y),short_mm=np.max(y[(elapsed>=.045-1.e-10)&
                                                            (elapsed<=.050+1.e-10)]),
                         residual_mm=np.max(y[times>=times[-1]-.005-1.e-10]))
    return result


def solve(c,row,capture=None):
    from .seat_data import FLEX
    side=c["side"]
    support=c["support"]
    hz=c["hz"]
    x,z,F=c["x_mm"],c["z_mm"],c["N"]
    if capture or hz not in CLOCKS or (x,z,F) not in CASES or c["zeta"] not in (.05,.20):
        raise ValueError("Unexpected bench condition")
    C=np.asarray(FLEX[support])
    xml,ref=scene(side,C,c["zeta"],hz)
    m=mj.MjModel.from_xml_string(xml)
    v=mj.MjData(m)
    row["assets_sha256"]=digest(xml.encode())
    err=inspect(m,v,ref)
    target=point(x,z)
    expected=C@target*F
    load=target*F*SCALE
    extend=c.get("decay",False)
    if not isinstance(extend,bool):
        raise ValueError("Unexpected duration selector")
    n=round((EXTENDED if extend else END)*hz)
    free=[]
    trace=[]
    events={}
    if max(err)>1.e-4:
        events["seat_parameters"]=0.
    peak=tip=angle=0.
    hold=[]
    final=[]
    release=[]
    for i in range(n):
        t=i/hz
        v.qfrc_applied[:]=load*ramp(t)
        mj.mj_step(m,v)
        time=(i+1)/hz
        u=v.qpos*SCALE*1000.
        if (not np.isfinite(u).all() or v.time<time-1.e-7 or np.any(v.warning.number)
                or np.max(np.abs(u))>10.):
            events["seat_instability"]=time
            break
        point_mm=target@u
        tip=max(tip,abs(point_mm))
        peak=max(peak,np.max(abs(u)))
        angle=max(angle,np.max(abs(v.qpos[1:])))
        if .035-1.e-10<=time<=RELEASE+1.e-10:
            hold.append(np.max(abs(u-expected)))
        if time>RELEASE+1.e-10:
            release.append(abs(point_mm))
            if extend:
                free.append(u)
        if END-.005-1.e-10<=time<=END+1.e-10:
            final.append(np.max(abs(u)))
        if (i+1)%(hz//4000 if .039-1.e-10<=time<=.046+1.e-10 else hz//1000)==0:
            trace.append([time,*u,point_mm])
    if "seat_instability" not in events:
        if max(hold)>.01:
            events["seat_static"]=RELEASE
        if max(final)>.01 and not extend:
            events["seat_ring"]=END
    metrics=dict(matrix_ppm=1.e6*np.array(err),mode_hz=ref.omega/(2.*pi),
                 expected_mm=expected,target_mm=target@expected,peak_point_mm=tip,
                 peak_general_mm=peak,peak_angle_deg=np.rad2deg(angle),time_s=time,
                 hold_error_mm=max(hold,default=None),residual_mm=max(final,default=None),
                 release_peak_mm=max(release,default=None),trace=trace)
    if extend and "seat_instability" not in events:
        decay=settle(np.arange(n-len(free)+1,n+1)/hz,np.stack(free),target)
        metrics.update(decay=decay,short_ring=max(final)>.01)
        for key,record in decay.items():
            if record["settled_ms"] is None:
                events["ring_"+key]=EXTENDED
    row.update(metrics=metrics,events=list(events),event_s=events,outcome="fail" if events else "pass",
               cause="simulation" if events else "none")
