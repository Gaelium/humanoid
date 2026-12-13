"""An explicit MuJoCo–Warp exchange, with the same quadrature loads on both sides."""
import numpy as np
import warp as wp

from . import reduction
from .penetration import depth
from .sole import stepped,rounded,box,crosses_drum,inside_corner
from .traction import friction
from .quadrature import samples
from .shell import Operator


@wp.func
def shape_distance(p:wp.vec3,kind:int):
    if kind==0:
        a,b=stepped(p,wp.vec3(.008,.052,.029),.007,.032)
        return a,b
    # The 4 mm strip is offset toward the inner plane of the 16 mm heel.
    heel=p-wp.vec3(0.,0.,.007)
    tip=p-wp.vec3(.006*float(kind),0.,-.022)
    a,b=box(heel,wp.vec3(.008,.052,.022))
    d,e=rounded(tip,wp.vec3(.002,.032,.007))
    if a<d:
        return a,b
    return d,e


@wp.func
def entered(u:wp.vec3,v:wp.vec3,w:wp.vec3,kind:int,limit:float):
    root=wp.vec3(0.,0.,.007)
    if depth(u-root,v-root,w-root,wp.vec3(.008,.052,.022))>limit:
        return True
    r=wp.where(kind==0,.008,.002)
    # Extend the narrow strip into its heel to check the seam.
    center=wp.vec3(float(kind)*.006,0.,0.)
    nose=center+wp.vec3(0.,0.,r-.029)
    cap=wp.vec3(r-limit,.032-limit,r-limit)
    if crosses_drum(u-nose,v-nose,w-nose,cap):
        return True
    shift=center+wp.vec3(0.,0.,.5*(r-limit))
    if depth(u-shift,v-shift,w-shift,wp.vec3(r-limit,.032-limit,.029-.5*(r+limit)))>0.:
        return True
    # Re-entrant corners beside the shoulder on the broad end.
    if kind==0 and inside_corner(u,v,w,.008,.032,-.015,limit):
        return True
    return False


@wp.func
def to_local(packet:wp.array2d(dtype=wp.vec3d),k:int,delta:wp.vec3):
    return wp.vec3(wp.dot(delta,wp.vec3(packet[k,1])),wp.dot(delta,wp.vec3(packet[k,2])),
                   wp.dot(delta,wp.vec3(packet[k,3])))


@wp.func
def to_world(packet:wp.array2d(dtype=wp.vec3d),k:int,v:wp.vec3):
    return wp.vec3(packet[k,1])*v[0]+wp.vec3(packet[k,2])*v[1]+wp.vec3(packet[k,3])*v[2]


@wp.func
def local_point(packet:wp.array2d(dtype=wp.vec3d),k:int,p:wp.vec3,time:float):
    # Linearize the rigid twist over one arm step, including angular motion.
    arm=p-time*wp.vec3(packet[k,4])
    return to_local(packet,k,arm-time*wp.cross(wp.vec3(packet[k,5]),arm))


@wp.kernel
def check_faces(x:wp.array(dtype=wp.vec3d),faces:wp.array(dtype=wp.vec3i),
                packet:wp.array2d(dtype=wp.vec3d),shape:wp.array(dtype=int),time:float,
                high:wp.array(dtype=float)):
    i,k=wp.tid()
    tri=faces[i]
    a=wp.vec3(x[tri[0]]-packet[k,0])
    b=wp.vec3(x[tri[1]]-packet[k,0])
    c=wp.vec3(x[tri[2]]-packet[k,0])
    q=wp.max(wp.min(wp.min(a,b),c),-wp.max(wp.max(a,b),c))
    if wp.max(q[0],wp.max(q[1],q[2]))<.071:
        u=local_point(packet,k,a,time)
        v=local_point(packet,k,b,time)
        w=local_point(packet,k,c,time)
        if entered(u,v,w,shape[k],.0005):
            high[0]=1.


@wp.func
def rounded_sum(v:wp.vec3):
    q=wp.vec3(wp.round(v[0]*4294967296.),wp.round(v[1]*4294967296.),wp.round(v[2]*4294967296.))
    return wp.vec3d(q)/wp.float64(4294967296.)


@wp.kernel
def couple(x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),f:wp.array(dtype=wp.vec3l),
           points:wp.array(dtype=wp.vec3i),weights:wp.array(dtype=wp.vec3),area:wp.array(dtype=float),
           packet:wp.array2d(dtype=wp.vec3d),shape:wp.array(dtype=int),time:float,dt:float,
           law:wp.vec4,mu:float,materials:wp.array(dtype=wp.vec3),history:wp.array2d(dtype=wp.vec3),
           out:wp.array2d(dtype=wp.vec3d),high:wp.array(dtype=float),fault:wp.array(dtype=float)):
    i,k=wp.tid()
    tri=points[i]
    w=weights[i]
    a=tri[0]
    b=tri[1]
    c=tri[2]
    p=w[0]*wp.vec3(x[a]-packet[k,0])+w[1]*wp.vec3(x[b]-packet[k,0])+w[2]*wp.vec3(x[c]-packet[k,0])
    slip=wp.vec3()
    if wp.length_sq(p)<.071*.071:
        d,u=shape_distance(local_point(packet,k,p,time),shape[k])
        radius=law[0]
        rho=law[1]
        target=True
        if materials.shape[0]>1:
            radius=materials[a][0]
            rho=materials[a][1]
            target=materials[a][2]==0.
        if d<radius:
            n=to_world(packet,k,u)
            n=wp.normalize(n+time*wp.cross(wp.vec3(packet[k,5]),n))
            speed=wp.vec3(packet[k,4])+wp.cross(wp.vec3(packet[k,5]),p)
            relative=w[0]*v[a]+w[1]*v[b]+w[2]*v[c]-speed
            load,h=friction(n,relative,radius-d,rho*area[i],law[2]*area[i],law[3],mu,dt,history[i,k])
            slip=h
            reduction.add(f,a,w[0]*load,fault)
            if w[1]>0.:
                reduction.add(f,b,w[1]*load,fault)
            if w[2]>0.:
                reduction.add(f,c,w[2]*load,fault)
            # Moment about the rigid center *at the start* of this arm step.
            fn=wp.max(0.,wp.dot(n,load))
            wp.atomic_add(out,k,0,rounded_sum(-load))
            wp.atomic_add(out,k,1,rounded_sum(-wp.cross(p,load)))
            contact=wp.vec3(fn,0.,0.)
            if not target:
                contact=wp.vec3(0.,fn,0.)
            wp.atomic_add(out,k,2,rounded_sum(contact))
            wp.atomic_max(high,1,radius-d)
            if d<0.:
                high[3]=1.
            wp.atomic_max(high,2,fn/area[i])
    history[i,k]=slip


class Exchange(Operator):
    def __init__(self,c,s,arm):
        if not s.fixed:
            raise ValueError("This interface uses bounded fixed-point assembly")
        self.arm=arm
        self.period=c["substeps"]
        self.dt=self.period*s.dt
        if not (1<=self.period<=256):
            raise ValueError("Arm to cloth substep ratio outside tested bounds")
        n=arm.n
        ids,weights,area=samples(s.sheet,c["order"])
        reduction.check_terms(s.sheet,c,len(ids),n)
        self.ids=wp.array(ids,dtype=wp.vec3i)
        self.weights=wp.array(weights,dtype=wp.vec3)
        self.area=wp.array(area,dtype=float)
        self.law=wp.vec4(c["radius"],c["density"],c["stiffness"],c["damping"])
        self.mu=c["face_mu"]
        self.radius=c["radius"]
        self.pose=wp.zeros((n,6),dtype=wp.vec3d)
        self.output=wp.zeros((n,3),dtype=wp.vec3d)
        self.shape=wp.array(arm.profile,dtype=int)
        self.memory=wp.zeros((len(ids),n),dtype=wp.vec3)
        self.high=wp.zeros(4,dtype=float)
        self.normal=np.zeros(n)
        self.other=np.zeros(n)
        self.reset(s)

    def reset(self,s):
        for field in (self.high,self.output,self.memory):
            field.zero_()
        self.pose.assign(self.arm.packet)
        self.normal.fill(0.)
        self.other.fill(0.)
        self.max_force=self.max_torque=self.max_angle=self.max_step=0.

    def before(self,s,i):
        t=i*s.dt
        if i==0:
            self.output.zero_()
        wp.launch(check_faces,(len(s.faces),self.arm.n),inputs=[
            s.x,s.faces,self.pose,self.shape,t,self.high])
        wp.launch(couple,(len(self.ids),self.arm.n),inputs=[
            s.x,s.v,s.force,self.ids,self.weights,self.area,self.pose,self.shape,t,s.dt,self.law,self.mu,s.material,
            self.memory,self.output,self.high,s.high])

    def step(self,s,replay=None):
        pose=self.arm.measure()
        self.pose.assign(pose)
        self.max_step=max(self.max_step,self.dt*np.linalg.norm(pose[:,4],axis=1).max())
        self.max_angle=max(self.max_angle,self.dt*np.linalg.norm(pose[:,5],axis=1).max())
        if replay is None:
            s.tick()
            result=self.output.numpy()/self.period
        else:
            result=replay
        self.reduced=result
        if not np.isfinite(result).all():
            return False
        load=np.ascontiguousarray(result[:,:2])
        self.max_force=max(self.max_force,np.linalg.norm(load[:,0],axis=1).max())
        self.max_torque=max(self.max_torque,np.linalg.norm(load[:,1],axis=1).max())
        self.normal[:]=result[:,2,0]
        self.other[:]=result[:,2,1]
        self.arm.apply(load)
        return True

    def score(self,s,m,events):
        entered,indent,stress,inside=self.high.numpy()
        if entered:
            events.append("face_into_hand")
        if indent>self.radius or inside:
            events.append("finger_penetration")
        if self.max_angle>.01 or self.max_step>.0005:
            events.append("coupling_step")
        if self.arm.power_gap>1.e-7:
            events.append("work_residual")
        m.update(peak_finger_N=self.max_force,peak_finger_Nm=self.max_torque,
                 step_mm=self.max_step*1000,step_rad=self.max_angle,pressure_kPa=stress*.001,
                 jaw_indent_mm=indent*1000.,reaction_J=self.arm.applied,power_gap_uW=self.arm.power_gap*1.e6)
