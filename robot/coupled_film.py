"""Continuous display of the actual rigid transforms and deforming shell triangles."""
import numpy as np
import mujoco as mj

from .sheetfilm import Studio,triangles,block,camera


def radial(radius,length,color,round_end,steps=32):
    levels=[(-length,radius),(length,radius)]
    if round_end:
        levels=[(-length+radius*np.sin(a),radius*np.cos(a))
                for a in np.linspace(-np.pi/2,0.,8)] + [
                    (length+radius*np.sin(a),radius*np.cos(a)) for a in np.linspace(0.,np.pi/2,8)]
        if length==0:
            levels.pop(7)
    else:
        levels=[(-length,0.),*levels,(length,0.)]
    theta=np.arange(steps)*(2*np.pi/steps)
    vertex=np.vstack([np.stack([r*np.cos(theta),r*np.sin(theta),np.full_like(theta,z)],axis=1)
                      for z,r in levels])
    faces=[]
    for h in range(len(levels)-1):
        for i in range(steps):
            a,b=h*steps+i,h*steps+(i+1)%steps
            if h:
                faces.append((a,b,a+steps))
            if h+2<len(levels):
                faces.append((b,b+steps,a+steps))
    return triangles(vertex,faces,color)


def model_parts(m):
    kinds=mj.mjtGeom
    parts=[]
    for i in range(m.ngeom):
        kind=int(m.geom_type[i])
        a,b,c=m.geom_size[i]
        shade=np.asarray(m.geom_rgba[i,:3],float)**1.7
        if kind==kinds.mjGEOM_PLANE:
            mesh=block((0.,0.,-.02,2.6,2.6,.02),(.41,.40,.34))
        elif kind==kinds.mjGEOM_MESH:
            # MuJoCo compiles scale and centering into the asset. Faces index
            # its own vertices. The compiled geom transform supplies world pose.
            idx=int(m.geom_dataid[i])
            if not 0<=idx<m.nmesh:
                raise ValueError("Missing compiled mesh")
            v,f=m.mesh_vertadr[idx],m.mesh_faceadr[idx]
            xyz=m.mesh_vert[v:v+m.mesh_vertnum[idx]]
            faces=m.mesh_face[f:f+m.mesh_facenum[idx]]
            if not len(faces) or faces.min()<0 or faces.max()>=len(xyz):
                raise ValueError("Inconsistent compiled mesh")
            mesh=triangles(xyz,faces,shade)
        elif kind==kinds.mjGEOM_BOX:
            mesh=block((0.,0.,0.,a,b,c),shade)
        elif kind in (kinds.mjGEOM_CAPSULE,kinds.mjGEOM_CYLINDER,kinds.mjGEOM_SPHERE):
            mesh=radial(a,0. if kind==kinds.mjGEOM_SPHERE else b,shade,kind!=kinds.mjGEOM_CYLINDER)
        else:
            raise ValueError(f"Unknown rigid primitive {kind}")
        parts.append(mesh)
    return parts


def moving(parts,v):
    for i,original in enumerate(parts):
        R=v.geom_xmat[i].reshape(3,3)
        out=original.copy()
        out[:,:3]=original[:,:3]@R.T+v.geom_xpos[i]
        out[:,3:6]=original[:,3:6]@R.T
        yield out


class Gallery:
    def __init__(self,recorder,world,task):
        self.capture=recorder
        self.task=task
        world.boxes=[]
        self.renderer=Studio(recorder,world)
        self.parts=model_parts(task.mon.m)
        self.sock=task.z["task"] in ("sock","pile")
        self.aim=task.origin+[-.5*task.z["room"]["dims"][0]+.016,0.,.045]
        if task.z["task"]=="pile":
            from .laundry_room import pieces
            cuff=pieces(task.z["room"])[-1]
            u=-.5*cuff.size[0]+.016
            self.aim=task.origin+[u*np.cos(cuff.yaw),u*np.sin(cuff.yaw),.05]

    def show(self,t,phase,stats):
        v=self.task.mon.v
        focus=self.task.origin
        near=self.aim.copy()
        if not self.sock:
            near[1]+=.085
        views=[camera([.43,0.,.695],-124,21,1.72),
               camera(near,-96,21,.142 if self.sock else .19)]
        images=self.renderer.render(self.task.x,views,list(moving(self.parts,v)),.20)
        values=dict(**stats,cuff_x=self.task.x[0,0],top_z=self.task.x[:,2].max()-focus[2],
                    peak_slip_mm=self.task.slip*1000.,raised_pct=stats["raised"]*100.)
        self.capture.composite(images,t,values,[("Lift","lift","mm",None),("Area raised","raised_pct","%",None),
                               ("Least load","load","N",None),("Tip margin","tip","mm",-30)],phase)
