"""Recover sub-marker slack from frame zero only. Free motion never calls the fitter."""
import numpy as np

from .constitutive import hinges,membrane,modulus,energy


class Elastic:
    """Analytic SI gradient of the physical strain and signed hinge potentials."""
    def __init__(self,sheet,c):
        self.n=len(sheet.vertices)
        self.faces=sheet.triangles
        inv,self.area=membrane(sheet)
        self.inv=inv.reshape(-1,2,2)
        self.e,self.f,self.g,self.h=modulus(c)
        self.ids,weight=hinges(sheet)
        self.k=c["bend"]*weight
        self.joints=np.r_[self.faces.T.ravel(),self.ids.T.ravel()]

    def value_grad(self,x):
        abc=x[self.faces]
        jac=(abc[:,1:]-abc[:,:1]).transpose(0,2,1)@self.inv
        u,v=jac.transpose(2,0,1)
        du,dv=np.linalg.norm(jac,axis=1).T
        a,b=du-1.,dv-1.
        shear=(u*v).sum(axis=1)
        w=self.h*shear
        p=self.e*a+self.g*b
        q=self.f*b+self.g*a
        total=.5*self.area@(p*a+q*b+w*shear)
        pu=u*(p/du)[:,None]+v*w[:,None]
        pv=v*(q/dv)[:,None]+u*w[:,None]
        stress=np.stack((pu,pv),axis=2)*self.area[:,None,None]
        gb,gc=(stress@self.inv.transpose(0,2,1)).transpose(2,0,1)
        j,k,l,r=x[self.ids].transpose(1,0,2)
        e=k-j
        ll=l-j
        rr=r-j
        norm2=(e*e).sum(axis=1)
        axis=e/np.sqrt(norm2)[:,None]
        nl,nr=np.cross(axis,ll),np.cross(rr,axis)
        angle=np.arctan2((axis*np.cross(nl,nr)).sum(axis=1),(nl*nr).sum(axis=1))
        torque=self.k*angle
        total+=.5*torque@angle
        gl=-nl*(torque/(nl*nl).sum(axis=1))[:,None]
        gr=-nr*(torque/(nr*nr).sum(axis=1))[:,None]
        gk=-(((e*ll).sum(axis=1)/norm2)[:,None]*gl+((e*rr).sum(axis=1)/norm2)[:,None]*gr)
        grads=np.concatenate((-(gb+gc),gb,gc,-(gl+gr+gk),gk,gl,gr))
        grad=np.column_stack([np.bincount(self.joints,weights=v,minlength=self.n) for v in grads.T])
        return total,grad


def inspect(sheet,x,anchors):
    """Check the orientation of every triangle against a single marker plane."""
    mid=anchors.mean(axis=0)
    normal=np.linalg.svd(anchors-mid,full_matrices=False)[2][-1]
    face=x[sheet.triangles]
    cross=np.cross(face[:,1]-face[:,0],face[:,2]-face[:,0])
    unit=cross/np.linalg.norm(cross,axis=1)[:,None]
    sign=np.sign(cross.sum(axis=0)@normal)
    projection=(unit@normal*sign).min()
    h,_=hinges(sheet)
    j,k,l,r=x[h].transpose(1,0,2)
    a,b=np.cross(k-j,l-j),np.cross(r-j,k-j)
    angle=(a*b).sum(axis=1)/(np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1))
    return float(projection),float(angle.min())


def prepare(sheet,start,ids,c):
    indices=ids.ravel()
    if len(np.unique(indices))!=indices.size or np.any(indices<0) or np.any(indices>=len(start)):
        raise ValueError("Invalid initial marker index")
    free=np.ones(len(start),dtype=bool)
    free[indices]=False
    anchors=start[indices]
    mode=c["initial_state"]
    model=Elastic(sheet,c)
    x=start.copy()
    first=energy(sheet,x,c)
    initial,grad=model.value_grad(x)
    np.testing.assert_allclose(initial,sum(first),atol=1.e-11,rtol=1.e-8)
    original=np.linalg.norm(grad[free],axis=1).max()
    iterations=0
    status=None
    extra={}
    if mode=="patch":
        from .marker_patch import Footprints
        observations=Footprints(sheet,ids,c["sigma_mm"],c["bound_mm"])
        x,iterations,status,extra=observations.fit(model,start)
    elif mode=="fit":
        from scipy.optimize import minimize
        def objective(z):
            x[free]=z.reshape(-1,3)
            value,g=model.value_grad(x)
            return value,g[free].ravel()
        result=minimize(objective,x[free].ravel(),method="L-BFGS-B",jac=True,
                        options=dict(maxiter=1500,gtol=1.e-5,ftol=1.e-13,maxls=32))
        iterations=result.nit
        status=int(result.status)
        x[free]=result.x.reshape(-1,3)
    elif mode!="bilinear":
        raise ValueError("Unknown initial marker interpolation")
    final,grad=model.value_grad(x)
    last=energy(sheet,x,c)
    np.testing.assert_allclose(final,sum(last),atol=1.e-11,rtol=1.e-8)
    residual=np.linalg.norm(grad[free],axis=1).max()
    alignment,opposition=inspect(sheet,x,anchors)
    error=np.linalg.norm(x[indices]-anchors,axis=1).max()
    checks=dict(mode=mode,iterations=iterations,status=status,
                initial_mJ=1000*initial,final_mJ=1000*final,membrane_mJ=1000*last[0],
                hinge_mJ=1000*last[1],initial_N=original,residual_N=residual,
                anchor_um=1.e6*error,projection=alignment,adjacent=opposition,
                shift_mm=1000*np.linalg.norm(x-start,axis=1).max())
    checks.update(extra)
    matched=extra.get("observed_ok",error<=1.e-6)
    checks["valid"]=bool(final<=initial+1.e-11 and matched and alignment>0 and opposition>0
                         and np.isfinite(x).all() and status in (None,0,1))
    return x,checks
