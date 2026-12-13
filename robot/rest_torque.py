"""F26g. Add k θ_rest ∇θ to the existing flat bending force for a signed reference."""
import numpy as np
import warp as wp

from . import reduction
from .rest_angle import rest
from .shell import Operator


@wp.kernel
def correction(x:wp.array(dtype=wp.vec3d),f:wp.array(dtype=wp.vec3l),
               idx:wp.array(dtype=wp.vec4i),bend:wp.array(dtype=float),phi:wp.array(dtype=float),
               high:wp.array(dtype=float)):
    i=wp.tid()
    h=idx[i]
    j=h[0]
    k=h[1]
    l=h[2]
    r=h[3]
    e=wp.vec3(x[k]-x[j])
    f1=wp.vec3(x[l]-x[j])
    f2=wp.vec3(x[r]-x[j])
    axis=wp.normalize(e)
    a=wp.cross(axis,f1)
    b=wp.cross(f2,axis)
    gl=-a/wp.max(wp.length_sq(a),1.e-15)
    gr=-b/wp.max(wp.length_sq(b),1.e-15)
    gk=-(wp.dot(e,f1)*gl+wp.dot(e,f2)*gr)/wp.max(wp.length_sq(e),1.e-15)
    gj=-(gl+gr+gk)
    load=bend[i]*phi[i]
    reduction.add(f,j,load*gj,high)
    reduction.add(f,k,load*gk,high)
    reduction.add(f,l,load*gl,high)
    reduction.add(f,r,load*gr,high)


class Rest(Operator):
    def __init__(self,world,first):
        c=world.c
        if not world.fixed or c.get("model")!="driven_sheet":
            raise ValueError("Rest check requires fixed force accumulation on a driven sheet")
        phi,meta=rest(world.sheet,first,c["mesh"],c["rest_sign"])
        # The original conservative term count already includes one weight per node.
        terms=reduction.check_terms(world.sheet,c)+4*len(phi)
        if terms>=reduction.MAX_TERMS:
            raise ValueError("Too many torque terms")
        self.meta=dict(meta,max_terms=terms)
        self.phi=wp.array(phi,dtype=float)
        assert len(self.phi)==len(world.hinges)

    def before(self,s,i):
        wp.launch(correction,len(s.hinges),inputs=[s.x,s.force,s.hinges,s.weight,self.phi,s.high])

    def score(self,s,m,events):
        # Even with the chosen rest angle the signed branch must have room.
        if m["hinge_rad"]+self.meta["peak_rad"]>=np.pi:
            events.append("angle_branch")
        m["curvature"]=self.meta
