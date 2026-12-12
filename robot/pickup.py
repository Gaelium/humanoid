"""Free-finger Newton rig. Every cloth force comes from gravity, air or physical contact."""
import time
import math
from dataclasses import replace
import numpy as np
import warp as wp

from .ledger import digest,canonical
from .weave import World,device,timing
from .fingers import tips,fabric,schedule
from .motion_test import advance_time


@wp.func
def signed_limit(x:float,limit:float):
    return wp.clamp(x,-limit,limit)


@wp.kernel
def impedance(clock:wp.array(dtype=int),ref:wp.array2d(dtype=wp.vec3),vel:wp.array2d(dtype=wp.vec3),
              act:wp.array2d(dtype=wp.vec2),spring:wp.array(dtype=float),drive:wp.array(dtype=int),
              x:wp.array(dtype=wp.transform),v:wp.array(dtype=wp.spatial_vector),
              mass:wp.array(dtype=float),out:wp.array(dtype=wp.spatial_vector),
              torque_limit:float,peak:wp.array(dtype=float)):
    i=wp.tid()
    j=clock[0]
    pose=x[i]
    delta=ref[j,i]-wp.transform_get_translation(pose)
    q=wp.transform_get_rotation(pose)
    diff=vel[j,i]-wp.spatial_top(v[i])
    ang=wp.spatial_bottom(v[i])
    command=act[j,i]
    # Opposed actuators have a finite stall force. The vertical flexure carries each sole.
    ax=signed_limit(3000.*delta[0]+31.*diff[0]-command[0],8.)
    ay=signed_limit(5500.*delta[1]+44.*diff[1],12.)
    az=signed_limit(spring[i]*delta[2]+1.65*wp.sqrt(spring[i]*mass[i])*diff[2],5.)
    target=wp.vec3(ax,ay,az+mass[i]*9.81)
    rot=-16.*wp.sign(q[3])*wp.vec3(q[0],q[1],q[2])-.026*ang
    if drive[i]==1:
        # Only the wheel spins. Its shaft is aligned with the palm's y axis.
        axis=wp.quat_rotate(q,wp.vec3(0.,1.,0.))
        drag=ang-axis*wp.dot(axis,ang)
        motor=signed_limit(.005*(command[1]-wp.dot(axis,ang)),torque_limit)
        rot=8.*wp.cross(axis,wp.vec3(0.,1.,0.))-.026*drag+axis*motor
        wp.atomic_max(peak,3,wp.abs(motor))
        wp.atomic_max(peak,4,wp.abs(wp.dot(axis,ang)))
    if wp.length(rot)>.36:
        rot=wp.normalize(rot)*.36
    out[i]=wp.spatial_vector(target,rot)
    wp.atomic_max(peak,0,wp.abs(ax))
    wp.atomic_max(peak,1,wp.abs(az))
    wp.atomic_max(peak,2,wp.length(rot))
    wp.atomic_max(peak,5,wp.abs(delta[2]))
    wp.atomic_max(peak,6,wp.abs(delta[0]))
    wp.atomic_max(peak,7,-wp.spatial_top(v[i])[2])
    wp.atomic_max(peak,8,wp.abs(wp.spatial_top(v[i])[0]))


@wp.kernel
def tactile(clock:wp.array(dtype=int),count:wp.array(dtype=int),offset:int,
            shape:wp.array(dtype=int),body:wp.array(dtype=int),nodes:wp.array(dtype=wp.vec3i),
            wrench:wp.array(dtype=wp.spatial_vector),layer_size:int,njaw:int,signals:wp.array2d(dtype=float)):
    i=wp.tid()
    if i<count[0] and shape[i]>=0:
        link=body[shape[i]]
        if link>=0 and nodes[i][0]>=0:
            value=wp.length(wp.spatial_top(wrench[offset+i]))
            if value>0.:
                layer=nodes[i][0]//layer_size
                wp.atomic_add(signals,clock[0],link+layer*njaw,value)


@wp.kernel
def watch(clock:wp.array(dtype=int),residual:wp.array(dtype=float),
          count:wp.array(dtype=int),limit:int,peak:wp.array(dtype=float)):
    wp.atomic_max(peak,9,residual[0])
    if not wp.isfinite(residual[0]) or count[0]>limit:
        peak[10]=1.


class Hand:
    def __init__(self,c,n):
        self.c=c
        self.tips=tips(c)
        self.n=n
        self.clock=wp.zeros(1,dtype=int)
        self.peak=wp.zeros(11,dtype=float)
        q,v=schedule(c)
        self.command=q
        self.ref=wp.array(q[:,:,:3].copy(),dtype=wp.vec3)
        self.vel=wp.array(v.copy(),dtype=wp.vec3)
        self.act=wp.array(q[:,:,3:].copy(),dtype=wp.vec2)
        self.kz=wp.array([tip.kz for tip in self.tips],dtype=float)
        self.drive=wp.array([int(tip.drive) for tip in self.tips],dtype=int)
        self.signals=wp.zeros((len(v),len(self.tips)*c.get("layers",1)),dtype=float)
        self.rate=np.max(abs(v),axis=(0,1))

    def build(self,b):
        for i,tip in enumerate(self.tips):
            pose=wp.transform(wp.vec3(*self.command[0,i,:3]),wp.quat_identity())
            # Includes a reflected guide inertia. Every dynamic finger can deflect in 6 DOF.
            inertia=wp.mat33(.00011,0.,0.,0.,.000032,0.,0.,0.,.00011)
            idx=b.add_body(xform=pose,mass=.109,inertia=inertia,lock_inertia=True)
            assert idx==i
            cfg=replace(b.default_shape_cfg,density=0.,mu=tip.mu**2/self.c["friction"])
            x,y,z=tip.half
            if tip.body=="roller":
                xf=wp.transform(wp.vec3(),wp.quat_from_axis_angle(wp.vec3(1.,0.,0.),float(-math.pi/2)))
                b.add_shape_cylinder(idx,radius=x,half_height=y,xform=xf,cfg=cfg)
            else:
                xf=wp.transform(wp.vec3(),wp.quat_from_axis_angle(wp.vec3(0.,1.,0.),tip.angle))
                b.add_shape_box(idx,hx=x,hy=y,hz=z,xform=xf,cfg=cfg)

    def reset(self,w):
        self.clock.zero_()
        self.peak.zero_()
        self.signals.zero_()

    def before(self,w,a,b):
        wp.launch(impedance,len(self.tips),inputs=[self.clock,self.ref,self.vel,self.act,self.kz,self.drive,
                  a.body_q,a.body_qd,w.m.body_mass,a.body_f,self.c.get("torque",.024),self.peak])

    def after(self,w,a,b):
        ct=w.solver.contacts
        wp.launch(tactile,ct.soft_contact_max,inputs=[self.clock,ct.soft_contact_count,ct.rigid_contact_max,
                  ct.soft_contact_shape,w.m.shape_body,ct.soft_contact_indices,w.obs.contact_f,self.n,
                  len(self.tips),self.signals])
        wp.launch(watch,1,inputs=[self.clock,w.obs.solver_residual,ct.rigid_contact_count,ct.rigid_contact_max,self.peak])
        wp.launch(advance_time,1,inputs=[self.clock])


def solve(c,row,capture=None):
    from .fingers import Score
    sheet,x,n=fabric(c)
    surfaces=[(0.,0.,-.020,.5,.4,.020)]
    if not c.get("inspect_faces") or not c.get("feedback") or not c.get("self_collision"):
        raise ValueError("Measure the material and both contact surfaces")
    step=c["dt"]
    group=round(.01/step)
    steps=round(c.get("duration",5.6)/step)
    if group%2 or abs(group*step-.01)>1e-8 or steps%group:
        raise ValueError("Expected 100 Hz observation points")
    setup=time.perf_counter()
    with device(c,1060+len(x)//4) as meter:
        hand=Hand(c,n)
        geometry=[sheet.hash(),surfaces,[tip.__dict__ for tip in hand.tips],x[::n].tolist()]
        row["assets_sha256"]=digest(canonical(geometry).encode())
        world=World(c,sheet,x,boxes=surfaces,moving=hand)
        world.prepare(group)
        np.testing.assert_allclose(world.a.body_q.numpy()[:,:3],hand.command[0,:,:3],atol=1e-7)
        scoreboard=Score(c,sheet,x,n)
        perf=dict(setup_s=time.perf_counter()-setup)
        if capture:
            from .handview import Gallery
            gallery=Gallery(capture,world,hand)
            perf["renderer"]=capture.renderer
        with timing(meter,perf):
            for j in range(steps//group):
                if capture and j%5==0:
                    gallery.frame(j*.01,scoreboard)
                world.tick()
                current=world.positions()
                bodies=world.a.body_q.numpy().astype(float)
                if not np.isfinite(bodies).all() or not np.isfinite(current).all():
                    row.update(outcome="fail",events=["solver"],cause="simulation",metrics=dict(stop_s=(j+1)/100))
                    return
                scoreboard.sample((j+1)*.01,current,bodies)
                if meter and j%5==4:
                    meter.check()
        if hand.clock.numpy()[0]!=steps:
            raise ValueError("Missing steps")
        metrics,events=world.scores()
        perf.update(steps_s=steps/perf["wall_s"],sim_s_per_s=steps*step/perf["wall_s"])
        if "solver" not in events:
            scoreboard.result(hand.signals.numpy(),hand.peak.numpy(),metrics,events)
            metrics.update(command_peak=hand.rate)
        numeric=any(f in events for f in ("solver","strain","overflow","contact_solver",
                        "support_penetration","face_penetration","finger_penetration"))
        row.update(metrics=metrics,performance=perf,events=events,outcome="fail" if events else "pass",
                   cause="simulation" if numeric else "mechanical" if events else "none")
