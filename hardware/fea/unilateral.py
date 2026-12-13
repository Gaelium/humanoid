"""F45c. Compression-only support against elastic tensile anchors, N and mm."""
from itertools import product

import numpy as np
from scipy.optimize import linprog,minimize

from . import seat_balance as eq

NOMINAL=(500.,5000.,0.)
SETTINGS=tuple(product((500.,50.),(5000.,500.),(0.,.020)))
POINTS=((130.,0.),(155.,0.),(170.,0.),(184.,0.),(155.,-25.),(155.,25.),
        (155.,-52.),(155.,52.),(184.,-32.),(184.,32.))


def basis(x,z):
    return np.array([np.ones_like(x),(np.asarray(x)-155.)/25.,np.asarray(z)/25.])


def interior(A):
    # Self-stress for a strictly positive feasible start, independent of external load.
    p=linprog(np.ones(A.shape[1]),A_eq=A,b_eq=np.zeros(3),bounds=(1.,None),method="highs")
    if not p.success:
        raise ValueError("Pilot center outside compressed patches")
    assert np.linalg.norm(A@p.x)<1.e-8 and p.x.min()>.99
    return p.x


def feasible(A,b,positive):
    y=A.T@np.linalg.solve(A@A.T,b)
    x=y+max(0.,.01-np.min(y/positive))*positive
    assert min(x)>0. and max(abs(A@x-b))<1.e-7
    return x


def unconstrained(H,g,A,b,mask):
    """Equality-constrained stationary point on a specified free face."""
    active=A[:,mask]
    m=np.count_nonzero(mask)
    M=np.empty((m+3,m+3))
    M[:m,:m]=H[np.ix_(mask,mask)]
    M[:m,m:]=-active.T
    M[m:,:m]=active
    M[m:,m:]=0.
    y=np.linalg.solve(M,np.r_[-g[mask],b])
    f=np.zeros(len(g))
    f[mask]=y[:m]
    return f,y[m:]


def solve(H,g,A,b,positive,quick=True):
    # Try simultaneous face changes. Return ONLY after verifying all KKT conditions.
    if quick:
        free=np.ones(len(g),bool)
        visited=set()
        for k in range(32):
            code=free.tobytes()
            if code in visited or np.linalg.matrix_rank(A[:,free])<3:
                break
            visited.add(code)
            f,t=unconstrained(H,g,A,b,free)
            grad=H@f+g-A.T@t
            if min(f)>-1.e-9 and min(grad)>-1.e-11:
                return f,t,k+1,False
            free=(free&(f>=-1.e-9))|(~free&(grad<-1.e-11))
    # Feasible primal fallback. Remove at most one blocking coordinate per pivot.
    x=feasible(A,b,positive)
    free=np.ones(len(g),bool)
    for k in range(10*len(g)+10):
        f,t=unconstrained(H,g,A,b,free)
        block=np.flatnonzero(f<-1.e-9)
        if len(block):
            ratio=x[block]/(x[block]-f[block])
            i=np.argmin(ratio)
            x+=np.clip(ratio[i],0.,1.)*(f-x)
            x[block[i]]=0.
            free[block[i]]=False
            continue
        x=f
        grad=H@x+g-A.T@t
        if min(grad)>-1.e-10:
            return x,t,k+1,True
        free[grad.argmin()]=True
    raise ArithmeticError("Contact active set failed to converge")


def alternate(H,g,A,b,positive):
    # Different algorithm and initial forces. Balance in scaled moment units.
    scale=100.
    x=feasible(A,b,positive)
    result=minimize(lambda f:scale*(.5*(f@H@f)+f@g),x,jac=lambda f:scale*(H@f+g),
                    constraints=dict(type="eq",fun=lambda f:A@f-b,jac=lambda f:A),
                    bounds=[(0.,None)]*len(x),method="SLSQP",options=dict(ftol=1.e-11,maxiter=600))
    if not result.success:
        raise ArithmeticError(result.message)
    return result.x


class Joint:
    def __init__(self,key,group):
        self.key=key
        self.G=group["G"]
        self.center=group["center"][:-1]
        self.areas=group["areas"]
        self.n=len(self.areas)
        self.sign=group["sign"][:-1]
        assert min(self.areas)>0. and np.max(abs(group["sign"][-1]+1.))<1.e-8
        np.testing.assert_allclose(self.sign,np.r_[np.ones(self.n),-np.ones(len(self.sign)-self.n)])
        self.lever=basis(self.center[:,0],self.center[:,2])
        self.A=self.lever*self.sign
        self.positive=interior(self.A)
        self.map=basis(np.array([126,126,170,170,170,170,184,184]),
                       np.array([-52,52,-52,52,-32,32,-32,32]))

    def reaction(self,point,F,setting=NOMINAL,other=False,quick=True):
        if F<0.:
            raise ValueError("Only normal compression cases")
        kc,kt,offset=setting
        if kc<=0. or kt<=0. or offset<0.:
            raise ValueError("Invalid interface")
        target=basis(*point)
        b=F*target
        compliance=np.where(self.sign>0.,1./kc,1./kt)
        compliance[:self.n]/=self.areas
        # On each anchor, a positive imposed extension promotes tensile force.
        gap=np.where(self.sign<0.,-offset,0.)
        H=self.G[:-1,:-1]+np.diag(compliance)
        g=self.G[:-1,-1]*F+gap
        f,t,steps,slow=solve(H,g,self.A,b,self.positive,quick)
        signed=self.sign*f
        resultant=self.A@f-b
        force_err=abs(resultant[0])
        moment=max(abs(resultant[1:]))*25.
        difference=None
        if other:
            x=alternate(H,g,self.A,b,self.positive)
            difference=np.max(abs(f-x))
            if difference>.01:
                raise ArithmeticError(f"Independent optimization differs by {difference} N")
        # Generalized surface displacement includes the signs of the unit forces.
        applied=np.r_[f,F]
        u=self.G@applied
        rack=-u[-1]
        separation=self.sign*u[:-1]-self.lever.T@t
        # Positive separation means the core leaves the unloaded bearing surface.
        dual=self.sign*separation+gap+compliance*f
        violation=max(max(abs(dual[f>1.e-7]),default=0.),-min(dual),0.)
        tension=-signed[self.n:].sum()
        stored=applied@u+(f*compliance)@f
        supplied=b@t-rack*F-gap@f
        work=abs(stored-supplied)/max(1.e-10,abs(stored))
        lower=eq.lower(self.key,*point,F,True) if F else 0.
        if (moment>=1.e-4 or force_err>=1.e-6 or min(f)<-1.e-6 or violation>=1.e-6 or
                work>=1.e-6 or not np.isfinite(f).all() or tension<lower-1.e-6):
            raise ArithmeticError((moment,force_err,min(f),violation,work,tension,lower))
        pressure=f[:self.n]/self.areas
        active=f[:self.n]>1.e-7
        return dict(force=f,displacement=t,rack=rack,gaps=separation[:self.n],pressure=pressure,
                    point=point,F=F,setting=setting,force_err=force_err,moment_err=moment,violation=violation,
                    negative=max(0.,-min(f)),work_err=work,tension=tension,peak=max(f[self.n:]),
                    lower=lower,mean_stress=max(pressure),active_mm2=self.areas[active].sum(),
                    peak_gap=max(0.,max(separation[:self.n])),steps=steps,fallback=slow,alternate=difference)

    def compare(self,result,reference):
        q=result
        target=basis(*q["point"])
        travel=q["displacement"]-reference["displacement"]
        rack=q["rack"]-reference["rack"]
        tip=travel@target
        offset=tip-rack
        rotation=float(np.linalg.norm(travel[1:])/25.)
        edge=max(abs(travel@self.map-rack))
        return dict(x_mm=q["point"][0],z_mm=q["point"][1],F_N=q["F"],k_area=q["setting"][0],
                    k_anchor=q["setting"][1],extension_mm=q["setting"][2],tension_N=q["tension"],
                    initial_N=reference["tension"],lower_N=q["lower"],peak_N=q["peak"],
                    peak_MPa=q["mean_stress"],closed_mm2=q["active_mm2"],travel_mm=offset,core_mm=tip,rack_mm=rack,
                    rotation_rad=rotation,edge_mm=edge,opening_mm=q["peak_gap"],initial_gap_mm=reference["peak_gap"],
                    small_rotation=rotation<=.02,small_travel=edge<=1.,gap_screen=q["peak_gap"]<=.1,
                    datum_screen=abs(offset)<=.10)
