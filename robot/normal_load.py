"""Read-only live direction and recontact diagnostics on a wet transfer."""
import numpy as np
import mujoco as mj
from .brush_contact import oriented,radial,RAILS
from .witness import hexes


def face(offset,n,radius,h):
    """Inward plate normal at unambiguous flat-face points, otherwise unknown."""
    z=offset@n
    if abs(abs(z)-h)>.001 or offset@offset-z*z>(radius-.001)**2:
        return None
    return -n if z>0. else n


class Directions:
    def __init__(self,m,v,observer,checks):
        self.m=m
        self.v=v
        self.observer=observer
        self.plate=v.geom("ceramic")
        if m.geom("ceramic").type[0]!=int(mj.mjtGeom.mjGEOM_CYLINDER):
            raise ValueError("Only circular cylinders")
        self.axis=self.plate.xmat.reshape(3,3)[:,2]
        self.radius,self.h,_=m.geom("ceramic").size
        self.rails={v.geom(k).id:v.geom(k) for k in RAILS}
        self.wrench=np.empty(6)
        checks["directions"]=self.out={k:dict(samples=0,uncertain=0,reversed=0,oblique=0,worst=None,
                minimum=1.,maximum_bad_N=0.) for k in ("brush","pad")}

    def observe(self,t,mon):
        plate=self.plate.id
        v=self.v
        for j,(a,b) in enumerate(v.contact.geom):
            if a==plate:
                other=b
            elif b==plate:
                other=a
            else:
                continue
            if other not in self.observer.hands:
                continue
            z=v.contact[j]
            direction=oriented(z,other)
            rail=self.rails.get(other)
            item=self.out["brush" if rail is not None else "pad"]
            item["samples"]+=1
            inward=face(z.pos-self.plate.xpos,self.axis,self.radius,self.h)
            if inward is None:
                item["uncertain"]+=1
            axial=None if inward is None else float(inward@direction)
            cosine=1. if axial is None else axial
            capsule=None
            if rail is not None:
                normal=radial(z.pos,rail.xpos,rail.xmat.reshape(3,3)[:,2],self.m.geom_size[other,1])
                capsule=float(normal@direction)
                cosine=min(cosine,capsule)
            elif axial is None:
                continue
            if not np.isfinite(cosine) or (capsule is not None and not np.isfinite(capsule)):
                raise ArithmeticError("Nonfinite direction")
            if cosine<.99 or cosine<item["minimum"] or item["worst"] is None:
                mj.mj_contactForce(self.m,v,j,self.wrench)
                if cosine<.99:
                    mon.events.setdefault("wrong_normal",t)
                    item["oblique"]+=1
                    item["reversed"]+=int(cosine<0.)
                    item["maximum_bad_N"]=max(item["maximum_bad_N"],float(self.wrench[0]))
                if cosine<item["minimum"] or item["worst"] is None:
                    item.update(minimum=cosine,worst=dict(t=t,geom=self.m.geom(other).name,
                        force_N=self.wrench[0],depth_um=-1.e6*z.dist,normal=direction.copy(),
                        axial=axial,capsule=capsule,point=z.pos.copy(),q=hexes(self.observer.q)))


class Clearance:
    """Contiguous clearance after the first unloaded sample in the observed window."""
    def __init__(self,checks):
        checks["recontact"]=self.out=dict(first_ms=None,clear_ms=None,returns=0,
                                          maximum_N=0.,loaded_ms=0.,last_sample_ms=None)

    def observe(self,ms,force,dt):
        load=max(force)
        result=self.out
        result["last_sample_ms"]=ms
        if load<.05:
            if result["first_ms"] is None:
                result["first_ms"]=ms
            if result["clear_ms"] is None:
                result["clear_ms"]=ms
        elif result["first_ms"] is not None:
            if result["clear_ms"] is not None:
                result["returns"]+=1
            result["clear_ms"]=None
            result["loaded_ms"]+=1000*dt
            result["maximum_N"]=max(load,result["maximum_N"])
