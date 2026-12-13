"""F40j. Apply a node permutation to the same small-strain direct system."""
import argparse
from datetime import datetime,timezone
import json
from pathlib import Path
import resource
from time import perf_counter

import numpy as np
import pymetis
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from . import bracket as b,solid

NEW=b.FIT.with_name("stiffen.json")
OUT=b.OUT.parent/"ordered"
NAMES=("tab","web","both")
SEED=137
PITCH=(1.1,.8,.64,.58)


def order(tet,lock):
    # Build on vertex adjacency and carry each node's three translations together.
    left,right=np.triu_indices(4,1)
    i,j=tet[:,left].ravel(),tet[:,right].ravel()
    n=len(lock)
    half=coo_matrix((np.ones(len(i)),(i,j)),shape=(n,n)).tocsr()
    graph=(half+half.T)[~lock,:][:,~lock].tocsr()
    graph.sort_indices()
    assert len(graph.indices) and np.min(np.diff(graph.indptr))>=1
    dtype=pymetis.zero_copy_dtype()
    adjacent=pymetis.CSRAdjacency(graph.indptr.astype(dtype),graph.indices.astype(dtype))
    perm,inverse=pymetis.nested_dissection(adjacent,options=pymetis.Options(seed=SEED))
    ids=np.asarray(perm,dtype=np.int64)
    np.testing.assert_array_equal(np.asarray(inverse)[ids],np.arange(len(ids)))
    free=np.flatnonzero(~lock)[ids]
    return (3*free[:,None]+np.arange(3)).ravel()


def solve(matrix,loads,lock,tet):
    if not lock.any() or lock.all() or loads.shape[1:]!=(len(lock),3):
        raise ValueError("Invalid load or support")
    idx=order(tet,lock)
    forces=loads.reshape(len(loads),-1)
    k=matrix[idx,:][:,idx].tocsc()
    lu=splu(k,permc_spec="NATURAL",diag_pivot_thresh=0.,options={"SymmetricMode":True})
    u=np.zeros_like(forces)
    u[:,idx]=lu.solve(forces[:,idx].T).T
    diff=(matrix@u.T).T-forces
    err=np.max(np.abs(diff[:,idx]))
    if not np.isfinite(err) or err>1.e-6:
        raise ValueError("Free-node residual too large")
    diff[:,idx]=0.
    stats=dict(free=int(len(idx)),factor_nnz=int(lu.nnz),residual_N=err,
               permutation_sha256=b.digest(idx))
    return u.reshape(loads.shape),diff.reshape(loads.shape),stats


def profile(x,tet,matrices,fixture,kind):
    k,v,g,d=matrices
    loads,masks,rack,pad,far,_=fixture
    lock=masks[b.SUPPORT.index(kind)]
    u,reactions,stats=solve(k,loads,lock,tet)
    center=x[tet].mean(axis=1)
    inside=(x[:,0]>=107.8-b.PRECISION)&(x[:,0]<=121.4+b.PRECISION)&(x[:,2]<-21.2+b.PRECISION)
    neck=(center[:,0]>=104.4)&(center[:,0]<=118.4)&(center[:,2]<-21.2)
    assert inside.any() and neck.any()
    rows=[]
    for tag,f,w,reaction in zip(b.LOADS,loads,u,reactions,strict=True):
        eps,sigma,e,vm=solid.field(g,d,tet,w)
        resultant=f+reaction
        force=np.linalg.norm(resultant.sum(axis=0))
        moment=np.linalg.norm(np.cross(x,resultant).sum(axis=0))
        energy=float(e@v)
        work=float((w*f).sum())
        err=abs(2.*energy-work)/work
        if min(energy,work)<=0. or err>1.e-7 or moment>1.e-4 or force>1.e-6:
            raise ArithmeticError((kind,tag,err,force,moment))
        movement=np.linalg.norm(w,axis=1)
        drive=abs(rack@w[:,1])
        outer=movement[inside].max()
        rows.append(dict(load=tag,restraint=kind,n_fixed=int(lock.sum()),drive_mm=drive,
                  outer_norm_mm=outer,outer_z_mm=np.max(abs(w[inside,2])),inward_margin_mm=.2-outer,
                  shoe_mm=pad@w[:,1],equiv_mm=far@w[:,1],stroke_mm=work/b.FORCE,
                  max_mm=movement.max(),max_at_mm=x[movement.argmax()].tolist(),
                  modulus_MPa=b.E*max(drive/.1,outer/.2),von_mises_MPa=vm.max(),
                  peak_at_mm=center[vm.argmax()].tolist(),vm99_MPa=b.quantile(vm,v,.99),
                  neck99_MPa=b.quantile(vm[neck],v[neck],.99),
                  max_strain_component=abs(eps).max(),elastic_mJ=energy,work_mJ=work,
                  unbalanced_N=force,unbalanced_Nmm=moment,energy_error=err))
    return rows,u,stats


def evaluate(key,h):
    name=b.label(key,h)
    prior=key in b.KEYS
    cad=b.FIT if prior else NEW
    dependency=json.loads(cad.read_text())
    record=dependency["files" if prior else "cases"][key]["step"]
    path=ROOT/record["path"]
    assert hash_file(path)==record["sha256"]
    x,tri,tet,volume=b.mesh(path,h)
    assert len(x)<80000
    print(name,len(x),len(tet),flush=True)
    matrices=solid.build(x,tet,b.E,b.NU)
    mesh=matrices[1].sum()
    assert abs(mesh/volume-1.)<.012
    fixture=b.fixture(x,tri)
    fields=dict(x=x,tri=tri,tet=tet,loads=fixture[0],support=fixture[1])
    solvers={}
    tests=[]
    for kind in b.SUPPORT:
        rows,u,stats=profile(x,tet,matrices,fixture,kind)
        fields[kind]=u
        solvers[kind]=stats
        tests.extend(rows)
    geometry=b.digest(x,tri,tet)
    loading=b.digest(*fixture[:2])
    baseline=None
    if prior:
        old=b.OUT/(name+".json")
        if old.exists():
            a=json.loads(old.read_text())
            assert geometry==a["geometry_sha256"] and loading==a["loading_sha256"]
            with np.load(old.with_suffix(".npz")) as archive:
                delta=max(float(np.max(abs(archive[k]-fields[k]))) for k in b.SUPPORT)
            assert delta<=1.e-6
            baseline=dict(max_delta_mm=delta,original_sha256=hash_file(old))
        elif h!=.58:
            raise ValueError("Missing control")
    archive=OUT/(name+".npz")
    if archive.exists():
        with np.load(archive) as saved:
            for k,r in fields.items():
                np.testing.assert_allclose(r,saved[k],rtol=1.e-8,atol=1.e-9)
    else:
        with archive.with_suffix(".tmp").open("wb") as stream:
            np.savez_compressed(stream,**fields)
        archive.with_suffix(".tmp").rename(archive)
    src=[Path(__file__),Path(b.__file__),Path(solid.__file__),cad,b.HERE/"order.lock"]
    return dict(key=key,mm=h,case=name,n=len(x),elements=len(tet),solid_mm3=volume,
                mesh_mm3=mesh,volume_error=mesh/volume-1.,patch_N=solid.patch(),
                modulus_MPa=b.E,nu=b.NU,force_N=b.FORCE,tests=tests,geometry_sha256=geometry,
                loading_sha256=loading,archive_sha256=hash_file(archive),
                **fixture[-1],step_sha256=hash_file(path),gmsh=b.gmsh.__version__,
                numpy=np.__version__,scipy=b.scipy.__version__,pymetis=pymetis.version,
                seed=SEED,solvers=solvers,baseline=baseline,
                source={str(p.relative_to(ROOT)):hash_file(p) for p in src})


def execute(key,h):
    with Budget().reserve(280_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        timestamp=datetime.now(timezone.utc).isoformat()
        start=perf_counter()
        result=evaluate(key,h)
        timing=dict(utc=timestamp,seconds=perf_counter()-start,
                    peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        out=OUT/(result["case"]+".json")
        text=json.dumps(result,indent=2,sort_keys=True,allow_nan=False)+"\n"
        if out.exists() and out.read_text()!=text:
            atomic(out.with_suffix(".recheck.json"),text)
            raise ValueError("Recheck differs")
        if not out.exists():
            atomic(out.with_suffix(".cost"),json.dumps(timing,sort_keys=True)+"\n")
            atomic(out,text)
        print(timing,result["baseline"],flush=True)
        print(result["case"],[(r["restraint"],round(float(r["drive_mm"]),6),
                               round(float(r["outer_norm_mm"]),6))
                              for r in result["tests"] if r["load"]=="working"],flush=True)


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("key",choices=(*b.KEYS,*NAMES))
    arg.add_argument("h",type=float,choices=PITCH)
    c=arg.parse_args()
    execute(c.key,c.h)
