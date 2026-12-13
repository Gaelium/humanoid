"""Two moving carriages per hand, with a guide on each axis and a finite drive."""
import numpy as np
from typing import Any
import warp as wp
from . import reduction, elastic, face_check
from .shell import Operator
from .sole import press,scan,about_z
from .quadrature import samples
from .fingers import schedule,tips,Timing


@wp.func
def cap(x:float,limit:float):
    return wp.clamp(x,-limit,limit)


@wp.kernel
def advance(clock:wp.array(dtype=int),dt:float,refs:wp.array2d(dtype=wp.vec3),
            rates:wp.array2d(dtype=wp.vec3),effort:wp.array2d(dtype=wp.vec2),
            centers:wp.array(dtype=wp.vec3d),vel:wp.array(dtype=wp.vec3),
            spin:wp.array(dtype=float),rotation:wp.array(dtype=float),drive:wp.array(dtype=int),
            angles:wp.array(dtype=wp.vec2),half:wp.array(dtype=wp.vec3),spring:wp.array(dtype=float),
            mu:wp.array(dtype=float),rig:wp.vec4,limit:wp.vec4,torque:float,stop:float,
            force:wp.array(dtype=Any),moment:wp.array(dtype=Any),
            peak:wp.array(dtype=float),high:wp.array(dtype=float),
            reflected:float,journal:wp.array2d(dtype=float),energy:wp.array(dtype=float),
            rack:elastic.Drive):
    pair=wp.tid()
    i=2*pair
    j=clock[0]
    yaw=angles[i][0]
    gap=about_z(wp.vec3(centers[i+1]-centers[i]),-yaw)[0]-half[i][0]-half[i+1][0]
    rate=about_z(vel[i+1]-vel[i],-yaw)[0]
    wp.atomic_max(high,10,.5*wp.abs(rate))
    if journal.shape[0]>1:
        journal[j,pair]=.5*rate
    # Shared compliant mechanical stop, acting on the carriers and not the sheet.
    repel=float(0.)
    if gap<stop:
        repel=wp.max(0.,(stop-gap)*100000.-95.*rate)
        wp.atomic_max(high,4,stop-gap)
    first=wp.vec3()
    second=wp.vec3()
    opening_force=float(0.)
    float_load=float(0.)
    palm_speed=float(0.)
    if rack.enabled!=0:
        separation=refs[j,i+1]-refs[j,i]-wp.vec3(centers[i+1]-centers[i])
        speed_error=rates[j,i+1]-rates[j,i]-(vel[i+1]-vel[i])
        request=.5*(effort[j,i+1][0]-effort[j,i][0])
        opening_force=elastic.axis(rack,pair,j,dt,gap,rate,.5*about_z(separation,-yaw),
                .5*about_z(speed_error,-yaw),request,rig,limit[0])
        error=about_z(refs[j,i+1]+refs[j,i]-wp.vec3(centers[i+1]+centers[i]),-yaw)
        float_load=.5*elastic.float_force(rack,pair,.5*error[0])
        palm_speed=.5*about_z(rates[j,i+1]+rates[j,i],-yaw)[0]
    for local in range(2):
        k=i+local
        side=wp.where(local==0,-1.,1.)
        delta=about_z(refs[j,k]-wp.vec3(centers[k]),-yaw)
        diff=about_z(rates[j,k]-vel[k],-yaw)
        mass=rig[0]
        command=effort[j,k]
        ax=cap(rig[1]*delta[0]+rig[2]*diff[0]-command[0],limit[0])
        if rack.enabled!=0:
            ax=float_load+side*opening_force
        ay=cap(5500.*delta[1]+44.*diff[1],limit[1])
        az=cap(spring[k]*delta[2]+1.65*wp.sqrt(spring[k]*mass)*diff[2],limit[2])
        # Slider gravity is compensated and included in the lift load.
        total=reduction.read(force,k)+about_z(wp.vec3(ax+side*repel,ay,az),yaw)
        contact=reduction.read(moment,k)
        clearance=float(centers[k][2])-half[k][2]
        omega=spin[k]
        axis=about_z(wp.vec3(0.,1.,0.),yaw)
        if clearance<0.:
            under=wp.vec3(0.,0.,-half[k][2])
            slip=vel[k]+wp.cross(axis*omega,under)
            normal=wp.max(0.,-100000.*clearance-140.*slip[2])
            rub=wp.vec3(slip[0],slip[1],0.)
            reaction=wp.vec3(0.,0.,normal)-mu[k]*normal*rub/wp.max(.001,wp.length(rub))
            total+=reaction
            contact+=wp.cross(under,reaction)
            wp.atomic_max(high,5,-clearance)
            wp.atomic_max(high,6,normal)
        wp.atomic_max(peak,0,wp.abs(ax))
        wp.atomic_max(peak,1,wp.abs(az))
        wp.atomic_max(peak,2,wp.length(contact))
        wp.atomic_max(peak,5,wp.abs(delta[2]))
        wp.atomic_max(peak,6,wp.abs(delta[0]))
        wp.atomic_max(peak,7,-vel[k][2])
        wp.atomic_max(peak,8,wp.abs(about_z(vel[k],-yaw)[0]))
        wp.atomic_max(high,7,wp.length(reduction.read(force,k)))
        wt=mass
        if rack.enabled!=0:
            wt+=.060
        wp.atomic_max(high,8,wp.abs(az+9.81*wt))
        if drive[k]>0:
            motor=cap(limit[3]*(command[1]-omega),torque)
            omega+=dt*(motor+wp.dot(axis,contact))/rig[3]
            spin[k]=omega
            rotation[k]+=dt*omega
            wp.atomic_max(peak,3,wp.abs(motor))
            wp.atomic_max(peak,4,wp.abs(omega))
            energy[k]+=dt*wp.abs(motor*omega)
        if local==0:
            first=total
        else:
            second=total
    # Reflect transmission inertia into opening only. Keep gravity, vertical
    # travel and common palm motion at the actual payload mass.
    change=wp.vec3()
    if reflected>0.:
        difference=about_z(second-first,-yaw)[0]
        correction=.5*reflected/(rig[0]+reflected)*difference
        change=about_z(wp.vec3(correction,0.,0.),yaw)
    common=wp.vec3()
    opening=float(0.)
    if rack.enabled!=0:
        common,opening=elastic.paired(rack,pair,dt,rig[0],palm_speed,rate,
            .5*about_z(vel[i]+vel[i+1],-yaw),about_z(first+second,-yaw),
            .5*about_z(second-first,-yaw)[0])
    for side_index in range(2):
        k=i+side_index
        net=wp.where(side_index==0,first+change,second-change)
        v=vel[k]+(dt/rig[0])*net
        if rack.enabled!=0:
            v=about_z(common+wp.vec3(wp.where(side_index==0,-opening,opening),0.,0.),yaw)
        omega=spin[k]
        if wp.isfinite(v) and wp.isfinite(omega) and wp.length(v)<1. and wp.abs(omega)<100.:
            vel[k]=v
            centers[k]+=wp.float64(dt)*wp.vec3d(v)
        else:
            peak[10]=1.
        reduction.clear(force,k)
        reduction.clear(moment,k)


class Guided(Operator):
    def __init__(self,c,s,n,command=None,claws=None,yaw=None):
        self.c=c
        self.phase_delay=Timing.plan(c).carry
        self.n=n
        self.tips=tips(c) if claws is None else claws
        count=len(self.tips)
        if c.get("face_trace"):
            if any(t.body not in ("round","roller","stepped","fillet","capsule") for t in self.tips):
                raise ValueError("Unsupported first crossing geometry")
            self.trace=face_check.allocate(len(s.faces),count)
        else:
            self.trace=face_check.allocate()
        if yaw is None:
            yaw=np.zeros(count)
        if count%2 or len(yaw)!=count or not np.allclose(yaw[::2],yaw[1::2]):
            raise ValueError("Two fingers on each carriage use the same axial frame")
        self.yaw=np.array(yaw)
        q,v=schedule(c) if command is None else command
        self.initial=q[0,:,:3].copy()
        self.rate=np.max(abs(v),axis=(0,1))
        self.refs=wp.array(q[:,:,:3].copy(),dtype=wp.vec3)
        self.rates=wp.array(v,dtype=wp.vec3)
        self.effort=wp.array(q[:,:,3:].copy(),dtype=wp.vec2)
        self.center=wp.array(self.initial,dtype=wp.vec3d)
        self.vel=wp.zeros(count,dtype=wp.vec3)
        self.spin=wp.zeros(count,dtype=float)
        self.rotation=wp.zeros(count,dtype=float)
        self.drive=wp.array([int(t.drive) for t in self.tips],dtype=int)
        self.angle=wp.array([[a,t.angle] for a,t in zip(yaw,self.tips)],dtype=wp.vec2)
        self.half=wp.array([t.half for t in self.tips],dtype=wp.vec3)
        ids={"box":0,"roller":1,"round":2,"stepped":3,"fillet":4,"capsule":4}
        self.shape=wp.array([ids[t.body] for t in self.tips],dtype=int)
        support=np.asarray([t.support for t in self.tips])
        self.rack=elastic.Rack(c,self.initial,support,self.yaw)
        self.hull=wp.array(support,dtype=wp.vec3)
        bound=support.copy()
        co,si=np.abs(np.cos(yaw)),np.abs(np.sin(yaw))
        bound[:,0]=co*support[:,0]+si*support[:,1]
        bound[:,1]=si*support[:,0]+co*support[:,1]
        self.bound=wp.array(bound,dtype=wp.vec3)
        self.spring=wp.array([t.kz for t in self.tips],dtype=float)
        self.mu=wp.array([t.mu for t in self.tips],dtype=float)
        self.rig=wp.vec4(self.rack.mass,c.get("axial_N_m",3000.),c.get("axial_damping",31.),
                          c.get("wheel_inertia",.000032))
        self.limit=wp.vec4(c.get("jaw_limit",8.),12.,5.,c.get("wheel_gain",.005))
        self.force=wp.zeros(count,dtype=s.force.dtype)
        self.moment=wp.zeros(count,dtype=s.force.dtype)
        self.peak=wp.zeros(11,dtype=float)
        self.energy=wp.zeros(count,dtype=float)
        self.high=wp.zeros(11,dtype=float)
        self.signals=wp.zeros((len(v),count*c.get("layers",1)),dtype=wp.float64 if s.fixed else float)
        ids,weights,area=samples(s.sheet,c.get("order",2))
        if s.fixed:
            reduction.check_terms(s.sheet,c,len(ids),count)
        self.ids=wp.array(ids,dtype=wp.vec3i)
        self.weights=wp.array(weights,dtype=wp.vec3)
        self.area=wp.array(area,dtype=float)
        self.slip=wp.zeros((len(ids),count),dtype=wp.vec3)
        self.log=wp.zeros(self.signals.shape if c.get("task")=="pinch" else (1,1),dtype=wp.vec4d if s.fixed else wp.vec4)
        self.journal=wp.zeros((len(v),count//2) if c.get("speed_trace") else (1,1),dtype=float)
        from .pad_shape import STEP,STRIP
        self.heel=.5*c.get("cutback",STEP)
        self.slim=.5*c.get("strip_span",STRIP)
        for tip in self.tips:
            if tip.body=="stepped" and (.5*getattr(tip,"strip_span",STRIP)!=self.slim
                    or .5*getattr(tip,"cutback",STEP)!=self.heel):
                raise ValueError("Conflicting step profiles")
        self.reflected=c.get("reflected_kg",0.)
        if self.reflected<0.:
            raise ValueError("Negative reflected mass")
        self.follow=wp.zeros((len(ids),count),dtype=float)

    def reset(self,s):
        face_check.reset(self.trace)
        self.rack.reset()
        self.center.assign(self.initial)
        for x in (self.vel,self.spin,self.rotation,self.force,self.moment,self.peak,self.high,self.signals,self.slip,self.log,self.follow,self.journal,self.energy):
            x.zero_()

    def before(self,s,i):
        c=self.c
        self.trace.step=s.clock
        wp.launch(scan,(len(s.faces),len(self.tips)),inputs=[s.x,s.faces,self.center,self.half,
                  self.shape,self.angle,self.bound,.0005,self.high,self.heel,self.slim,self.trace])
        wp.launch(press,(len(self.ids),len(self.tips)),inputs=[s.clock,s.x,s.v,s.force,self.n,self.ids,self.weights,
                  self.area,self.center,self.vel,self.spin,self.half,self.shape,self.angle,self.bound,self.mu,
                  c["radius"],c.get("rubber",c["stiffness"]),c["density"],c["damping"],s.dt,self.slip,
                  self.force,self.moment,self.signals,self.high,self.log,self.follow,self.heel,self.slim,s.high,self.phase_delay,self.trace])

    def after(self,s,i):
        wp.launch(advance,len(self.tips)//2,inputs=[s.clock,s.dt,self.refs,self.rates,self.effort,self.center,
                  self.vel,self.spin,self.rotation,self.drive,self.angle,self.hull,self.spring,self.mu,
                  self.rig,self.limit,self.c.get("torque",.024),self.c.get("stop",.0005),
                  self.force,self.moment,self.peak,self.high,self.reflected,self.journal,self.energy,self.rack.data])

    def poses(self):
        a=self.rotation.numpy().astype(float)*.5
        sy,cy=np.sin(self.yaw*.5),np.cos(self.yaw*.5)
        return np.column_stack((self.center.numpy(),-sy*np.sin(a),cy*np.sin(a),sy*np.cos(a),cy*np.cos(a)))

    def score(self,s,m,events):
        if s.c.get("task")=="pinch":
            journal=self.log.numpy()
            m.update(interface=interface(journal[:,-2:],s.dt,self.phase_delay))
            if journal.shape[1]>2:
                m.update(lower_interface=interface(journal[:,:-2],s.dt,self.phase_delay))
        if self.journal.shape[0]>1:
            j=self.journal.numpy()
            peak=np.max(abs(j),axis=0)
            m.update(jaw_peak_ms=np.argmax(abs(j),axis=0)*s.dt*1000,
                     peak_pair_mm_s=peak*1000,excess_ms=(abs(j)>.04).sum(axis=0)*s.dt*1000)
            if self.c.get("speed_gate") and np.any(peak>.040):
                events.append("jaw_speed")
        high=self.high.numpy()
        peak=self.peak.numpy()
        if high[3] or high[0]>self.c["radius"]+.0005:
            events.append("face_into_hand")
        if self.c.get("face_trace"):
            checks=face_check.results(self.trace,self.tips,s.dt,self.c.get("order",2))
            m.update(crossings=checks)
            assert bool(high[3])==any(c["faces"]>0 for c in checks)
        if high[4]>self.c.get("stop",.0005)+.0005 or high[5]>.0005:
            events.append("rigid_overlap")
        if peak[10] or not np.isfinite(high).all():
            events.append("carriage")
        self.rack.score(m,events)
        m.update(contact_samples=len(self.ids),jaw_indent_mm=1000*high[0],pressure_kPa=high[1]/1000,
                 box_inset_mm=1000*high[2],stop_deflection_mm=1000*high[4],plane_entry_mm=1000*high[5],
                 direct_plane_N=high[6],resultant_N=high[7],lift_drive_N=high[8],motor_abs_J=self.energy.numpy().sum(dtype=float),pair_speed_m_s=high[10])


def interface(signals,dt,delay=0.):
    """Separate measured surface speed from rigid displacement of a neighborhood."""
    normal,motion,saturation,retained=signals.transpose(2,0,1).astype(float)
    a=round((2.08+delay)/dt)
    b=round((3.05+delay)/dt)
    z=round((3.35+delay)/dt)
    force=normal[a:z]
    speed=motion[a:z]/np.maximum(force,1.e-12)
    include=force>=.05
    def ratio(x,y):
        return x.sum(axis=0)/np.maximum(y.sum(axis=0),1.e-12)
    return dict(path_mm=1000*dt*np.sum(speed*include,axis=0),
                loaded_ms=1000*dt*include.sum(axis=0),
                initial_load_fraction=ratio(retained[b:z],normal[b:z]),
                sliding_fraction=ratio(saturation[a:z],force),
                hold_normal_N=np.mean(normal[b:z],axis=0) if b<min(len(normal),z) else None)
