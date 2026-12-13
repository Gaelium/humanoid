"""Distributed, compliant joins between two free material boundaries."""
from itertools import product
from typing import Any
import time

import numpy as np
import warp as wp
from . import garment_pattern as pattern, reduction
from .shell import Operator
from .ledger import digest,canonical
from .weave import device,timing


@wp.kernel
def sew(x:wp.array(dtype=wp.vec3d),v:wp.array(dtype=wp.vec3),force:wp.array(dtype=Any),
        ends:wp.array(dtype=wp.vec2i),spring:wp.array(dtype=float),free:float,tau:float,
        high:wp.array(dtype=float),guard:wp.array(dtype=float)):
    i=wp.tid()
    a=ends[i][0]
    b=ends[i][1]
    d=wp.vec3(x[b]-x[a])
    l=wp.length(d)
    if l>free:
        unit=d/l
        speed=wp.dot(unit,v[b]-v[a])
        demand=wp.max(0.,(l-free)+tau*speed)*spring[i]
        reduction.add(force,a,unit*demand,guard)
        reduction.add(force,b,-unit*demand,guard)
        wp.atomic_max(high,0,l-free)
        wp.atomic_max(high,1,demand)


class Seams(Operator):
    def __init__(self,c,p,s,hand):
        if c["seam_k"] not in (40000.,80000.,160000.) or c["seam_tau"]!=.00004:
            raise ValueError("Unsupported seam response")
        ends,k=pattern.links(p,c["seam_k"])
        if len(s.x)!=2*p.n or not s.fixed:
            raise ValueError("Two panels and fixed reductions required")
        terms=reduction.check_terms(s.sheet,c,len(hand.ids),len(hand.tips))
        if terms+2*len(k)>=reduction.MAX_TERMS:
            raise ValueError("Insufficient fixed reduction budget with seam")
        self.ends=wp.array(ends,dtype=wp.vec2i)
        self.spring=wp.array(k,dtype=float)
        self.free=2*c["radius"]
        self.tau=c["seam_tau"]
        self.high=wp.zeros(2,dtype=float)

    def reset(self,s):
        self.high.zero_()

    def before(self,s,i):
        wp.launch(sew,len(self.ends),inputs=[s.x,s.v,s.force,self.ends,self.spring,
                  self.free,self.tau,self.high,s.high])

    def score(self,s,m,events):
        gap,peak=self.high.numpy().astype(float)
        m.update(ties=len(self.ends),extension_mm=gap*1000.,link_N=peak)
        if gap>.0015:
            events.append("seam_gap")


def trials():
    for k,d,u,axis in product((40000.,80000.,160000.),(-.25,0.,.25,.5,1.,2.),(-.4,0.,.4),
                             ((0.,0.,1.),(.36,.48,.8))):
        if d==0. and u!=0.:
            continue
        yield k,d,u,axis


def solve(c,row,capture=None):
    """Prescribed unit loads on real seam coordinates. No simulated robot task."""
    if c.get("task")!="link" or capture:
        raise ValueError("Use the seam calibration inputs without capture")
    start=time.perf_counter()
    p=pattern.cut(c["item"],c["pitch"],c["diagonal"])
    free=2*c["radius"]
    tau=c["seam_tau"]
    nodes,lengths=p.seam
    z=p.panel.vertices[nodes]
    n=len(z)
    tests=list(trials())
    ends=np.arange(2*n,dtype=np.int32).reshape(2,n).T.copy()
    x=np.vstack([z,z])
    v=np.zeros_like(x)
    result=[]
    row["assets_sha256"]=digest(canonical([p.identity(),tests]).encode())
    with device(c,450) as meter:
        xx=wp.array(x,dtype=wp.vec3d)
        vv=wp.array(v,dtype=wp.vec3)
        links=wp.array(ends,dtype=wp.vec2i)
        scale=wp.zeros(n,dtype=float)
        high=wp.zeros(2,dtype=float)
        flags=wp.zeros(10,dtype=float)
        out=wp.zeros(2*n,dtype=wp.vec3l)
        assert all(str(q.device)==c["device"] for q in (xx,vv,links,scale,high,flags,out))
        def run():
            out.zero_()
            high.zero_()
            wp.launch(sew,n,inputs=[xx,vv,out,links,scale,free,tau,high,flags])
        run()
        wp.synchronize_device()
        perf=dict(setup_s=time.perf_counter()-start)
        errors=set()
        with timing(meter,perf):
            for j,(k,extension,speed,direction) in enumerate(tests):
                unit=np.asarray(direction)
                x[n:]=z+unit*(free+.001*extension)
                v[n:]=speed*unit
                xx.assign(x)
                vv.assign(v.astype(np.float32))
                scale.assign((k*lengths).astype(np.float32))
                run()
                f=out.numpy().astype(float)/reduction.SCALE
                gap,peak=high.numpy().astype(float)
                # Evaluate from prescribed lengths. Do not infer the expected
                # extension from rounded device outputs.
                scalar=k*max(0.,extension*.001+tau*speed) if extension>0. else 0.
                target=lengths[:,None]*unit*scalar
                delta=f[:n]-target
                rel=np.linalg.norm(delta)/max(np.linalg.norm(target),1.e-3)
                norm=np.linalg.norm(f.sum(axis=0))
                torque=np.linalg.norm(np.cross(x,f).sum(axis=0))
                measured=np.sum(f[:n]@unit)/lengths.sum()
                if rel>=1.e-4 or norm>=1.e-5 or torque>=1.e-6:
                    errors.add("balance")
                if (gap>.0015)!=(extension>1.5):
                    errors.add("rejection")
                if extension<=0. and np.max(np.abs(f))>1.e-6:
                    errors.add("preload")
                result.append([j,scalar,measured,1.e6*rel,1.e6*norm,1.e6*torque,1000*gap,peak])
                if meter and j%24==23:
                    meter.check()
        if np.any(flags.numpy()):
            errors.add("overflow")
        metrics=dict(ties=n,seam_m=lengths.sum(),features=p.lengths(),panel_m2=p.panel.area,
                     panel_nodes=p.n,joins=p.assembly(True),apart=p.assembly(False),loads=result)
        row.update(events=sorted(errors),metrics=metrics,performance=perf,
                   outcome="fail" if errors else "pass",cause="simulation" if errors else "none")
