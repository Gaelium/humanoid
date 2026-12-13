"""Initial displacement constraints for uncertain textile landmarks.

Reflect into coordinates where one scalar per axis gives the area average
in each disjoint patch. This keeps the optimizer's metric orthonormal.
These coordinates are discarded before dynamics.
"""
import numpy as np


class Footprints:
    def __init__(self,sheet,ids,sigma_mm,bound_mm):
        if sigma_mm not in (0,9) or bound_mm not in (0,.25,1.,2.):
            raise ValueError("Unknown observation sensitivity")
        if ids.ndim!=2 or min(ids.shape)<2:
            raise ValueError("Need a grid of marker indices")
        self.sigma=sigma_mm*.001
        self.radius=bound_mm*.001
        self.fixed=ids[0,[0,-1]]
        self.centers=np.setdiff1d(ids,self.fixed)
        if (not len(self.centers) or len(np.unique(ids))!=ids.size or
                ids.min()<0 or ids.max()>=len(sheet.vertices)):
            raise ValueError("Invalid observation grid")
        self.n=len(sheet.vertices)
        self.groups=[]
        used=set(self.fixed)
        for center in self.centers:
            d=np.linalg.norm(sheet.vertices-sheet.vertices[center],axis=1)
            nodes=np.flatnonzero(d<=2.5*self.sigma)
            if used.intersection(nodes):
                raise ValueError("Overlapping observation regions")
            used.update(nodes)
            w=sheet.mass_fraction[nodes].copy()
            if self.sigma:
                w*=np.exp(-.5*(d[nodes]/self.sigma)**2)
            w/=w.sum()
            # Householder maps the center basis vector to the normalized
            # averaging vector. Transform of a gradient is the same map.
            v=-w/np.linalg.norm(w)
            v[nodes==center]+=1.
            if len(nodes)>1:
                v/=np.linalg.norm(v)
            else:
                v[:]=0.
            self.groups.append((nodes,w,v))
        self.norm=np.array([np.linalg.norm(w) for _,w,_ in self.groups])
        self.bound=self.radius/(np.sqrt(3.)*self.norm)
        self.variable=np.ones(self.n,bool)
        self.variable[self.fixed]=False
        if not self.radius:
            self.variable[self.centers]=False
        upper=np.full((self.n,3),np.inf)
        upper[self.centers]=self.bound[:,None]
        self.limit=upper[self.variable].ravel()

    def reflect(self,data):
        result=data.copy()
        if self.sigma:
            for ix,_,v in self.groups:
                result[ix]-=2.*v[:,None]*(v@data[ix])
        return result

    def observe(self,displacement):
        return np.array([w@displacement[ix] for ix,w,_ in self.groups])

    def coordinates(self,z):
        y=np.zeros((self.n,3))
        y[self.variable]=z.reshape(-1,3)
        return self.reflect(y)

    def gradient(self,grad):
        return self.reflect(grad)[self.variable].ravel()

    def fit(self,model,start):
        from scipy.optimize import minimize,Bounds
        def objective(z):
            value,g=model.value_grad(start+self.coordinates(z))
            return value,self.gradient(g)
        bounds=Bounds(-self.limit,self.limit) if self.radius else None
        result=minimize(objective,np.zeros(len(self.limit)),jac=True,method="L-BFGS-B",
                        bounds=bounds,options=dict(maxiter=1500,gtol=1.e-5,ftol=1.e-13,maxls=32))
        delta=self.coordinates(result.x)
        observed=self.observe(delta)
        support=np.linalg.norm(delta[self.fixed],axis=1).max()
        position=np.linalg.norm(observed,axis=1).max()
        component=np.abs(observed).max()
        sizes=[len(ix) for ix,_,_ in self.groups]
        grad=result.jac.copy()
        # KKT residual. Discard only outward descent at an active bound.
        active=np.abs(result.x)>=self.limit-1.e-12
        grad[active & (grad*result.x<0.)]=0.
        extra=dict(patch_min=min(sizes),patch_max=max(sizes),
            corner_um=1.e6*support,observation_um=1.e6*position,component_um=1.e6*component,
            projected_N=np.abs(grad).max(),active_axes=int(active.sum()),
            observed_ok=bool(support<=1.e-6 and position<=self.radius+1.e-6 and
                             component<=self.radius/np.sqrt(3.)+1.e-6))
        return start+delta,result.nit,int(result.status),extra
