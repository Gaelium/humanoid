"""Check whether narrow-phase contact depth exceeds a constructive separation."""
import math
import numpy as np
import mujoco as mj

OPTIONS=("original","tight","single","legacy","polygon")
SIDES=128


def configure(b,mode):
    if mode not in OPTIONS and mode not in ("strict","single_tight"):
        raise ValueError("Unknown narrow phase")
    if mode=="legacy":
        b.flags='<flag multiccd="enable" nativeccd="disable"/>'
    if mode in ("single","single_tight"):
        b.flags='<flag multiccd="disable"/>'


def options(xml,mode):
    if mode=="strict":
        return xml.replace("<option ",'<option ccd_tolerance="1e-11" ccd_iterations="100" ',1)
    if mode in ("tight","single_tight"):
        return xml.replace("<option ",'<option ccd_tolerance="1e-9" ccd_iterations="100" ',1)
    return xml


def polygon(b,c):
    """Return replacement geometry string and exact solid cylinder inertia."""
    r=c["radius"]
    half=c["thickness"]*.5
    mass=c["mass"]
    a=mass*(r*r/4.+half*half/3.)
    polar=mass*r*r*.5
    vertices=[]
    for sign in (-1.,1.):
        for i in range(SIDES):
            theta=math.tau*i/SIDES
            vertices.extend([r*math.cos(theta),r*math.sin(theta),sign*half])
    vertex=" ".join(f"{x:.15g}" for x in vertices)
    b.assets+=f'<mesh name="disc128" vertex="{vertex}"/>'
    geom='type="mesh" mesh="disc128"'
    inertial=f'<inertial pos="0 0 0" mass="{mass}" diaginertia="{a} {polar} {a}"/>'
    return geom,inertial


def support(shape,size,R,n):
    u=R.T@n
    if shape==int(mj.mjtGeom.mjGEOM_CYLINDER):
        return size[0]*math.hypot(u[0],u[1])+size[1]*abs(u[2])
    if shape==int(mj.mjtGeom.mjGEOM_BOX):
        return np.abs(u)@size
    if shape==int(mj.mjtGeom.mjGEOM_CAPSULE):
        return size[0]+size[1]*abs(u[2])
    raise ValueError("No analytic pad radius")


def hexes(values):
    return [float(x).hex() for x in np.ravel(values)]


class Witness:
    def __init__(self,m,v,c,checks):
        self.m,self.v=m,v
        self.plate=m.geom("ceramic").id
        self.normal=v.body("dish").xmat.reshape(3,3)[:,1]
        self.center=v.body("dish").xpos
        self.h=c["thickness"]*.5
        self.hands={j for j in range(m.ngeom) if m.geom(j).name[:2] in ("bl","br")
                    and m.geom(j).name[2:] in ("pad","strip","nose")}
        self.q=v.qpos.copy()
        self.wrench=np.zeros(6)
        checks["witness"]=self.out=dict(samples=0,max_depth_mm=0.,violation_mm=0.,worst=None)
        if c.get("check_brush"):
            self.rails={m.geom(k).id for k in ("rail1","rail-1")}
            self.hands.update(self.rails)
            checks["brush_event"]=self.strike=dict(peak_N=0.,q=None)

    def before(self):
        np.copyto(self.q,self.v.qpos)

    def brush(self,t,loads):
        if max(loads)<=self.strike["peak_N"]:
            return
        v=self.v
        hits=[]
        for j,(a,b) in enumerate(v.contact.geom):
            if b==self.plate:
                a,b=b,a
            if a!=self.plate or b not in self.rails:
                continue
            mj.mj_contactForce(self.m,v,j,self.wrench)
            axis=v.geom_xmat[b].reshape(3,3)[:,2]
            width=self.m.geom_size[b,0]+self.m.geom_size[b,1]*abs(axis@self.normal)
            gap=abs((v.geom_xpos[b]-self.center)@self.normal)-width-self.h
            hits.append(dict(t=t,rail=self.m.geom(b).name,force_N=self.wrench[0],
                         depth_um=-1.e6*v.contact.dist[j],bound_um=1.e6*gap,
                         normal=v.contact.frame[j,:3].copy(),point=v.contact.pos[j].copy()))
        self.strike.update(t=t,peak_N=max(loads),q=hexes(self.q),hits=hits)

    def observe(self,t,mon):
        m,v=self.m,self.v
        c=v.contact
        if not v.ncon or c.dist.min()>-.0002:
            return
        data=self.out
        for j in np.flatnonzero(c.dist<-.0002):
            a,b=c.geom[j]
            if b==self.plate:
                a,b=b,a
            if a!=self.plate or b not in self.hands:
                continue
            width=support(m.geom_type[b],m.geom_size[b],v.geom_xmat[b].reshape(3,3),self.normal)
            gap=abs((v.geom_xpos[b]-self.center)@self.normal)-width-self.h
            depth=-c.dist[j]
            error=1000*(gap+depth)
            data["samples"]+=1
            data["max_depth_mm"]=max(data["max_depth_mm"],1000*depth)
            data["violation_mm"]=max(data["violation_mm"],error)
            if data["worst"] is None or error>data["worst"]["delta_mm"]:
                mj.mj_contactForce(m,v,j,self.wrench)
                data["worst"]=dict(t=t,geom=m.geom(b).name,delta_mm=error,depth_mm=1000*depth,
                   gap_mm=1000*gap,force_N=self.wrench[0],normal=c.frame[j,:3].copy(),
                   point=c.pos[j].copy(),q=hexes(self.q),pad_pose=hexes(np.r_[v.geom_xpos[b],v.geom_xmat[b]]),
                   dish_pose=hexes(np.r_[self.center,self.normal]))
            if depth>.001 or error>.1:
                mon.events.setdefault("contact_geometry",t)


class Windows:
    """Signed extrema of secant speeds over fixed physical intervals."""
    def __init__(self,m,v,checks):
        self.dt=m.opt.timestep
        self.axes=[v.joint("b"+k).qpos for k in "lr"]
        self.count=[round(h/self.dt) for h in (.001,.005)]
        if any(abs(self.dt*x-h)>1.e-11 for x,h in zip(self.count,(.001,.005))):
            raise ValueError("Invalid window clock")
        self.buf=np.empty((self.count[-1]+1,2))
        self.i=0
        checks["window"]=self.out=dict(open_mm_s=np.zeros((2,2)),close_mm_s=np.zeros((2,2)),
                                      count=[0,0])

    def update(self,t,release):
        if not -.010-1.e-10<=t-release<=.240+1.e-10:
            return
        self.buf[self.i%len(self.buf)]=self.axes[0][0],self.axes[1][0]
        for j,n in enumerate(self.count):
            if self.i>=n:
                d=self.buf[self.i%len(self.buf)]-self.buf[(self.i-n)%len(self.buf)]
                diff=d*1000./(self.dt*n)
                self.out["count"][j]+=1
                for key,direction in (("open_mm_s",1.),("close_mm_s",-1.)):
                    row=self.out[key][j]
                    np.maximum(row,direction*diff,out=row)
        self.i+=1
