"""Newton VBD cloth, an independent deformable solver on Warp CPU or CUDA.

Public API names and collision buffer layouts here apply to the accelerated lock.
A graph contains an even number of steps, ending in the same state allocation.
"""
from contextlib import contextmanager
import time

import newton as nt
import numpy as np
import warp as wp

from .telemetry import Meter


@wp.kernel
def observe(x:wp.array(dtype=wp.vec3),v:wp.array(dtype=wp.vec3),
            edges:wp.array(dtype=wp.vec2i),rest:wp.array(dtype=float),
            limits:wp.array(dtype=float)):
    i=wp.tid()
    if i<x.shape[0]:
        if not wp.isfinite(x[i]) or not wp.isfinite(v[i]):
            wp.atomic_max(limits,0,1.0)
        wp.atomic_max(limits,1,wp.length(v[i]))
    if i<edges.shape[0]:
        e=edges[i]
        strain=wp.length(x[e[1]]-x[e[0]])/rest[i]-1.0
        wp.atomic_max(limits,2,wp.abs(strain))


@wp.kernel
def capacity(count:wp.array(dtype=int),size:wp.array(dtype=int),dist:wp.array(dtype=float),
             high:wp.array(dtype=float),slot:int):
    i=wp.tid()
    if count[i]>size[i]:
        wp.atomic_max(high,3,1.0)
    if count[i]>0:
        wp.atomic_max(high,slot,float(count[i]))
        wp.atomic_min(high,7,dist[i])


@wp.kernel
def support(x:wp.array(dtype=wp.vec3),
            centers:wp.array(dtype=wp.vec3),half:wp.array(dtype=wp.vec3),
            total:wp.array(dtype=int),bound:int,high:wp.array(dtype=float)):
    i,j=wp.tid()
    q=wp.abs(x[i]-centers[j])-half[j]
    s=wp.length(wp.max(q,wp.vec3(0.0)))+wp.min(wp.max(q[0],wp.max(q[1],q[2])),0.0)
    wp.atomic_min(high,8,s)
    if i==0 and j==0:
        wp.atomic_max(high,9,float(total[0]))
        if total[0]>bound:
            wp.atomic_max(high,3,1.0)


@wp.kernel
def wind(x:wp.array(dtype=wp.vec3),v:wp.array(dtype=wp.vec3),idx:wp.array(dtype=wp.vec3i),
         pressure:float,drag:float,f:wp.array(dtype=wp.vec3)):
    # Surface-normal pressure drag and low-speed viscous air resistance.
    t=idx[wp.tid()]
    area=0.5*wp.cross(x[t[1]]-x[t[0]],x[t[2]]-x[t[0]])
    n=wp.normalize(area)
    speed=wp.dot(n,(v[t[0]]+v[t[1]]+v[t[2]])/3.0)
    load=-(pressure*wp.abs(speed)+drag)*speed*area/3.0
    wp.atomic_add(f,t[0],load)
    wp.atomic_add(f,t[1],load)
    wp.atomic_add(f,t[2],load)


@contextmanager
def device(c,estimate):
    if c["device"]=="cuda:0":
        guard=Meter(estimate)
        try:
            with wp.ScopedDevice(guard.dev):
                yield guard
        finally:
            guard.close()
    elif c["device"]=="cpu":
        with wp.ScopedDevice("cpu"):
            yield None
    else:
        raise ValueError("Select a device explicitly")


@contextmanager
def timing(guard,record):
    if guard:
        with guard.measure(record):
            yield
    else:
        start=time.perf_counter()
        yield
        record.update(device="CPU",wall_s=time.perf_counter()-start)


class World:
    def __init__(self,c,sheet,pose,*,boxes=(),pins=(),moving=None):
        self.c=c
        self.sheet=sheet
        self.dev=wp.get_device()
        self.boxes=boxes
        if str(self.dev)!=c["device"]:
            raise RuntimeError("Wrong device")
        self.particle_count=len(sheet.vertices)
        self.dt=c["dt"]
        self.h=sheet.h
        b=nt.ModelBuilder(gravity=c.get("gravity",(0.,0.,-9.81)))
        b.default_shape_cfg.ke=c["contact_ke"]
        b.default_shape_cfg.kd=c.get("contact_kd",1.)
        b.default_shape_cfg.mu=c["friction"]
        for x,y,z,hx,hy,hz in boxes:
            b.add_shape_box(body=-1,xform=wp.transform(wp.vec3(x,y,z),wp.quat_identity()),
                            hx=hx,hy=hy,hz=hz)
        if moving is not None:
            moving.build(b)
        self.moving=moving
        # Plane stress. The bending kernel multiplies edge_ke by hinge length.
        # On a regular grid a bend of curvature k changes hinge angle by ~k*h.
        nu=c.get("nu",.25)
        shear=c["modulus"]/(2*(1+nu))
        area=2*shear*nu/(1-nu)
        bend=c["bend"]/sheet.h
        b.add_cloth_mesh(pos=wp.vec3(),rot=wp.quat_identity(),scale=1.,vel=wp.vec3(),
                         vertices=sheet.vertices.tolist(),indices=sheet.triangles.ravel(),
                         density=c["density"],particle_radius=c["radius"],
                         tri_ke=shear,tri_ka=area,tri_kd=c.get("membrane_time",.0001),
                         edge_ke=bend,edge_kd=bend*c.get("bend_time",.005))
        for i in pins:
            b.particle_flags[i] |= int(nt.ParticleFlags.KINEMATIC)
        b.color(include_bending=True)
        m=b.finalize(device=self.dev)
        self.mass=float(m.particle_mass.numpy().sum())
        np.testing.assert_allclose(self.mass,sheet.area*c["density"],rtol=2e-5)
        m.soft_contact_ke=c["contact_ke"]
        m.soft_contact_kd=c.get("contact_kd",1.)
        m.soft_contact_mu=c["friction"]
        self.m=m
        order=wp.DeterministicMode.RUN_TO_RUN if c.get("ordered",False) else None
        self.pipe=nt.CollisionPipeline(m,broad_phase="nxn",soft_contact_gap=c.get("gap",.004),
                                        enable_rigid_soft_full_surface_contact=c.get("surface",False),
                                        deterministic=order)
        self.solver=nt.solvers.SolverVBD(m,iterations=c["iterations"],friction_epsilon=c.get("epsilon",.003),
               particle_enable_self_contact=c["self_collision"],
               particle_self_contact_margin=2*c["radius"],particle_self_contact_gap=c.get("gap",.004),
               particle_vertex_contact_buffer_size=c.get("vb",48),particle_edge_contact_buffer_size=c.get("eb",96),
               particle_topological_contact_filter_threshold=c.get("rings",2),
               particle_rest_shape_contact_exclusion_radius=c.get("exclusion",0.),
               rigid_body_particle_contact_buffer_size=c.get("rb",512),
               collision_pipeline=self.pipe,deterministic=order)
        self.obs=None
        if c.get("feedback"):
            self.obs=self.solver.observables({"contact_f","solver_residual"},contacts=self.solver.contacts)
        self.pairs=[]
        if c["self_collision"]:
            info=self.solver.trimesh_collision_info
            for tag in ("vertex_colliding_triangles","triangle_colliding_vertices","edge_colliding_edges"):
                self.pairs.append([getattr(info,tag+"_"+s) for s in ("count","buffer_sizes","min_dist")])
        self.a,self.b=m.state(),m.state()
        self.control=m.control()
        self.origin=np.asarray(pose,np.float32)
        self.edges=wp.array(sheet.edges,dtype=wp.vec2i)
        self.faces=wp.array(sheet.triangles,dtype=wp.vec3i)
        self.rest=wp.array(sheet.rest,dtype=float)
        self.high=wp.zeros(10,dtype=float)
        if boxes:
            self.centers=wp.array(np.asarray(boxes)[:,:3],dtype=wp.vec3)
            self.half=wp.array(np.asarray(boxes)[:,3:],dtype=wp.vec3)
        self.scan=None
        if c.get("inspect_faces"):
            from .penetration import Scan
            self.scan=Scan(self)
        self.reset()

    def reset(self):
        for state in (self.a,self.b):
            if self.m.body_count:
                self.solver.reset(state)
            state.particle_q.assign(self.origin)
            state.particle_qd.zero_()
            state.clear_forces()
        self.high.assign(np.array([0.]*7+[1.,1.,0.],np.float32))
        if self.scan is not None:
            self.scan.reset()
        if self.moving:
            self.moving.reset(self)

    def advance(self,a,b):
        a.clear_forces()
        c=self.c
        if c.get("pressure") or c.get("air"):
            wp.launch(wind,len(self.faces),inputs=[a.particle_q,a.particle_qd,self.faces,
                      c.get("pressure",0.),c.get("air",0.),a.particle_f])
        if self.moving:
            self.moving.before(self,a,b)
        self.solver.step(a,b,self.control,None,self.dt,observables=self.obs)
        if self.moving:
            self.moving.after(self,a,b)
        wp.launch(observe,max(len(self.edges),self.particle_count),
                  inputs=[b.particle_q,b.particle_qd,self.edges,self.rest,self.high])
        for i,arrays in enumerate(self.pairs):
            # The standard pipeline generates directed vertex/triangle pairs only.
            if i==1 and arrays[0] is None:
                continue
            wp.launch(capacity,len(arrays[0]),inputs=[*arrays,self.high,4+i])
        if self.scan is not None:
            self.scan.sample(b.particle_q)
        if self.boxes:
            contacts=self.solver.contacts
            wp.launch(support,(self.particle_count,len(self.boxes)),
                      inputs=[b.particle_q,self.centers,self.half,contacts.soft_contact_count,
                              contacts.soft_contact_max,self.high])

    def prepare(self,steps):
        if steps%2 or steps<2:
            raise ValueError("Even steps required")
        def group():
            for _ in range(steps//2):
                self.advance(self.a,self.b)
                self.advance(self.b,self.a)
        # Warm real dependencies and reset state before graph capture.
        self.advance(self.a,self.b)
        wp.synchronize_device(self.dev)
        self.reset()
        if self.dev.is_cuda:
            with wp.ScopedCapture() as capture:
                group()
            self.graph=capture.graph
            self.tick=lambda graph=self.graph:wp.capture_launch(graph)
        else:
            self.tick=group
        if self.a.particle_q.device!=self.dev:
            raise RuntimeError("Device state misplaced")

    def positions(self):
        return self.a.particle_q.numpy().astype(float)

    def scores(self):
        h=self.high.numpy()
        end=self.positions()
        speed=np.linalg.norm(self.a.particle_qd.numpy(),axis=1)
        events=[]
        if h[0] or not np.isfinite(end).all() or not np.isfinite(speed).all():
            return dict(nonfinite=True),["solver"]
        if h[2]>.25:
            events.append("strain")
        if h[3]:
            events.append("overflow")
        if h[8]<-.0005:
            events.append("support_penetration")
        metrics=dict(mass_g=1000*self.mass, strain=h[2],p95_strain=np.percentile(abs(self.sheet.strain(end)),95),
                    speed_m_s=h[1],end_speed95_m_s=np.percentile(speed,95),
                    vertex_pairs=int(h[4]),face_pairs=(int(h[5]) if self.pairs and self.pairs[1][0] is not None else None),edge_pairs=int(h[6]),
                    closest_mm=h[7]*1000 if h[7]<1 else None,
                    support_mm=h[8]*1000 if self.boxes else None,
                    support_pairs=int(h[9]),vertices=self.particle_count,
                    triangles=len(self.sheet.triangles),spacing_mm=self.h*1000)
        if self.scan is not None:
            self.scan.score(metrics,events)
        return metrics,events
