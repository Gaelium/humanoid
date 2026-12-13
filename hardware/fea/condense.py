"""F45c. Exact static condensation onto normal support and drive loads."""
import argparse
from datetime import datetime,timezone
import json
from pathlib import Path
import resource
from time import perf_counter

import numpy as np
from scipy.sparse.linalg import splu

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from hardware.cad import seated_check as cad
from . import bearing,ordered,bracket as b,solid

OUT=ordered.OUT.parent/"joint"
PUBLIC=b.HERE/"bearing"
PITCH=(1.10,.80,.64,.58)


def source():
    return [Path(__file__),Path(bearing.__file__),Path(ordered.__file__),Path(b.__file__),
            Path(solid.__file__),Path(cad.__file__),Path(bearing.eq.__file__),b.HERE/"order.lock"]


def geometry(key,h):
    metadata=json.loads((cad.OUT/(key+"-0.json")).read_text())
    meta=metadata["files"]["stem"]["step"]
    path=ROOT/meta["path"]
    assert hash_file(path)==meta["sha256"]
    x,tri,tet,v=b.mesh(path,h)
    assert len(x)<130000 and len(tet)<750000
    geometry=b.digest(x,tri,tet)
    if key=="short":
        prior=json.loads((ordered.OUT/(b.label("tab",h)+".json")).read_text())
        assert geometry==prior["geometry_sha256"]
    k,vol,g,d=solid.build(x,tet,b.E,b.NU)
    delta=vol.sum()/v-1.
    assert abs(delta)<.012
    cases=dict(seat=key,pitch_mm=h,geometry_sha256=geometry,step_sha256=meta["sha256"],nodes=len(x),
               elements=len(tet),volume_mm3=v,volume_error=delta)
    return cases,(x,tri,tet),(k,vol,g,d)


def obtain(mesh,matrices,B,lock):
    x,_,tet=mesh
    k,volume,g,d=matrices
    assert not B[:,lock].nnz
    idx=ordered.order(tet,lock)
    system=k[idx,:][:,idx].tocsc()
    lu=splu(system,permc_spec="NATURAL",diag_pivot_thresh=0.,options={"SymmetricMode":True})
    del system
    # Scatter the normal forces directly into the permuted free system.
    iy=np.flatnonzero((idx%3)==1)
    cols=idx[iy]//3
    channels=B[:,cols].tocsr()
    n=B.shape[0]
    F=np.zeros((n,n))
    u=np.zeros((len(x),3))
    work=np.zeros_like(u)
    # Fixed independent virtual loading with nonzero contributions from every row.
    trial=np.cos(np.arange(n)*1.75)/np.sqrt(n)
    trial[-1]=-1.
    maxforce=moment=free=0.
    for j in range(0,n,6):
        ids=slice(j,min(j+6,n))
        m=min(j+6,n)-j
        rhs=np.zeros((len(idx),m),order="F")
        rhs[iy]=channels[ids].toarray().T
        q=lu.solve(rhs)
        F[:,ids]=channels@q[iy]
        for e in range(m):
            u.reshape(-1)[idx]=q[:,e]
            work+=u*trial[j+e]
            r=(k@u.ravel()).reshape(u.shape)
            r[:,1]-=B[j+e].toarray().ravel()
            free=max(free,np.abs(r[~lock]).max())
            r[~lock]=0.
            r[:,1]+=B[j+e].toarray().ravel()
            maxforce=max(maxforce,float(np.linalg.norm(r.sum(axis=0))))
            moment=max(moment,float(np.linalg.norm(np.cross(x,r).sum(axis=0))))
        if not np.isfinite(q).all() or max(maxforce,free)>=1.e-6 or moment>=1.e-4:
            raise ArithmeticError((maxforce,free,moment))
    symmetry=np.abs(F-F.T).max()
    G=.5*(F+F.T)
    _,_,energy,_=solid.field(g,d,tet,work)
    cross=trial@G@trial
    err=abs(2.*(volume@energy)/cross-1.)
    eigen=np.linalg.eigvalsh(G)
    if err>=1.e-6 or symmetry>=1.e-7 or cross<=0. or eigen[0]<-1.e-12:
        raise ArithmeticError((err,symmetry,cross,eigen[0]))
    return G,dict(free_dof=len(idx),free_residual_N=free,reaction_N=maxforce,reaction_Nmm=moment,
                  virtual_work_rel=err,symmetry=symmetry,work=cross,minimum_eigen=eigen[0],
                  factor_nnz=int(lu.nnz),permutation_sha256=b.digest(idx))


def evaluate(key,h,which):
    info,mesh,matrices=geometry(key,h)
    x,tri,tet=mesh
    B,fields,area=bearing.reactions(key,x,tri)
    # Only the two clamp selections are reused. Recompute the shoe loads above.
    mask=b.fixture(x,tri)[1][b.SUPPORT.index(which)]
    G,audit=obtain(mesh,matrices,B,mask)
    n=len(G)
    info.update(**area,**audit,clamp=which,E=b.E,nu=b.NU,seed=ordered.SEED,patch_N=solid.patch(),
                channels=n,gmsh=b.gmsh.__version__,scipy=b.scipy.__version__,numpy=np.__version__,
                pymetis=ordered.pymetis.version,loads_sha256=b.digest(B.indptr,B.indices,B.data),
                source={str(p.relative_to(ROOT)):hash_file(p) for p in source()})
    return info,dict(**fields,G=G),dict(x=x,tet=tet,tri=tri,mask=mask)


def run(key,h,which):
    stamp=datetime.now(timezone.utc).isoformat()
    start=perf_counter()
    with Budget().reserve(240_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        name=b.label(key,h)+"-"+which
        public=OUT/(name+".json")
        cache=OUT/(name+".npz")
        meta,data,solid_data=evaluate(key,h,which)
        values={**solid_data,**data}
        if cache.exists():
            with np.load(cache) as a:
                for k,v in values.items():
                    np.testing.assert_array_equal(v,a[k])
        else:
            tmp=cache.with_suffix(".part")
            with tmp.open("wb") as fp:
                np.savez_compressed(fp,**values)
            tmp.rename(cache)
        G=data.pop("G")
        numeric={k:v.tolist() for k,v in data.items()}
        numeric["upper"]=G[np.triu_indices(len(G))].tolist()
        row=dict(meta=meta,arrays=numeric,archive_sha256=hash_file(cache),
                 archive_bytes=cache.stat().st_size)
        payload=json.dumps(row,sort_keys=True,separators=(",",":"),allow_nan=False)+"\n"
        if public.exists() and public.read_text()!=payload:
            atomic(public.with_suffix(".review.json"),payload)
            raise ValueError("Repeat differs")
        usage=dict(utc=stamp,seconds=perf_counter()-start,peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        if not public.exists():
            atomic(public.with_suffix(".cost"),json.dumps(usage,sort_keys=True)+"\n")
            atomic(public,payload)
        print(name,len(payload),len(G),meta["nodes"],meta["elements"],meta["virtual_work_rel"],usage,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("seat",choices=("short","long"))
    parser.add_argument("pitch",type=float,choices=PITCH)
    parser.add_argument("clamp",choices=b.SUPPORT)
    a=parser.parse_args()
    run(a.seat,a.pitch,a.clamp)
