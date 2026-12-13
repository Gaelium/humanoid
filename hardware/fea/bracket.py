"""F40f. Reproducible elastic response of the two exported bracket solids."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import resource
from time import perf_counter

import gmsh
import numpy as np
import scipy

from . import solid
from robot.ledger import hash_file,ROOT,atomic
from robot.storage import Budget

HERE=Path(__file__).parent
FIT=HERE.parent/"cad"/"relief.json"
OUT=ROOT/".local/fit/elastic"
PITCH=(2.,1.5,1.1,.80)
FORCE=36.
E=2000.
NU=.35
KEYS=("original","taper")
LOADS=("drive","near","working")
SUPPORT=("land","holes")
PRECISION=1.e-6


def mesh(path,h):
    gmsh.initialize(readConfigFiles=False)
    try:
        for key,value in {"General.Terminal":0,"General.NumThreads":1,"Mesh.MaxNumThreads3D":1,
                          "Mesh.MeshSizeMin":h,"Mesh.MeshSizeMax":h,
                          "Mesh.Algorithm3D":1,"Mesh.Optimize":1,"Mesh.ElementOrder":1}.items():
            gmsh.option.setNumber(key,value)
        gmsh.model.add("unpowered")
        solids=gmsh.model.occ.importShapes(str(path))
        assert len(solids)==1 and solids[0][0]==3
        volume=gmsh.model.occ.getMass(*solids[0])
        gmsh.model.occ.synchronize()
        gmsh.model.mesh.generate(3)
        nodes,x,_=gmsh.model.mesh.getNodes()
        ids=np.argsort(nodes)
        tags=nodes[ids]
        x=x.reshape(-1,3)[ids]
        def cells(kind,width):
            _,t=gmsh.model.mesh.getElementsByType(kind)
            idx=np.searchsorted(tags,t)
            assert np.array_equal(tags[idx],t)
            return idx.reshape(-1,width).astype(np.int32)
        tri=cells(2,3)
        tet=cells(4,4)
        assert np.array_equal(np.unique(tet),np.arange(len(x)))
        return x,tri,tet,float(volume)
    finally:
        gmsh.finalize()


def fixture(x,tri):
    # Force applied to rack on flat tab and reacted by a separate pad seat.
    drive=solid.surface(x,tri,[(0,96.1,103.4)],2,-21.2)
    shoe=solid.surface(x,tri,[(0,126.,134.)],1,5.)
    mount=solid.surface(x,tri,[(2,-20.5,-.5)],0,118.4)
    land=(mount>0)&(x[:,2]>=-20.5-PRECISION)&(x[:,2]<=-.5+PRECISION)
    holes=np.zeros(len(x),bool)
    for y in (-10.,6.):
        for z in (-18.,-3.):
            near=land&(np.hypot(x[:,1]-y,x[:,2]-z)<=3.5+PRECISION)
            assert near.sum()>=3
            holes|=near
    supports=np.array([land,holes])
    rack=solid.distribution(x,drive,(99.65,-21.2))
    near=solid.distribution(x,shoe,(130.,0.))
    far=solid.distribution(x,shoe,(155.,0.))
    loads=np.zeros((3,len(x),3))
    loads[:,:,1]=FORCE*np.stack((rack,rack-near,rack-far))
    for i in range(3):
        torque=np.cross(x,loads[i]).sum(axis=0)
        predicted=[21.2*FORCE,0.,(99.65-(0.,130.,155.)[i])*FORCE]
        np.testing.assert_allclose(torque,predicted,atol=1.e-7)
        np.testing.assert_allclose(loads[i].sum(axis=0),[0.,FORCE if i==0 else 0.,0.],atol=1.e-7)
    return loads,supports,rack,near,far,dict(drive_mm2=float(drive.sum()),seat_mm2=float(shoe.sum()),
                    working_positive_N=float(FORCE*np.maximum(far,0.).sum()),
                    working_negative_N=float(FORCE*np.minimum(far,0.).sum()))


def digest(*items):
    h=sha256()
    for a in items:
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def quantile(a,w,q):
    order=np.argsort(a)
    return float(a[order[np.searchsorted(np.cumsum(w[order]),q*w.sum())]])


def profile(x,tet,tensors,name,values):
    stiffness,volume,g,d=tensors
    loads,clamps,drive,near,far,_=values
    lock=clamps[SUPPORT.index(name)]
    u,reaction=solid.solve(stiffness,loads,lock)
    outer=(x[:,0]>=107.8-PRECISION)&(x[:,0]<=121.4+PRECISION)&(x[:,2]<-21.2+PRECISION)
    root=x[tet].mean(axis=1)
    neck=(root[:,0]>=104.4)&(root[:,0]<=118.4)&(root[:,2]<-21.2)
    assert np.any(outer) and neck.any()
    tests=[]
    for label,f,y,r in zip(LOADS,loads,u,reaction,strict=True):
        eps,sig,energy,vm=solid.field(g,d,tet,y)
        res=np.linalg.norm((f+r).sum(axis=0))
        mom=np.linalg.norm(np.cross(x,f+r).sum(axis=0))
        work=np.sum(f*y)
        self_error=abs(2.*(volume@energy)-work)/abs(work)
        if res>1.e-6 or mom>1.e-4 or self_error>1.e-7 or work<=0.:
            raise ValueError(f"Balance failed on {name} {label}: {res} {mom} {self_error}")
        q=float(abs(drive@y[:,1]))
        travel=np.linalg.norm(y,axis=1)
        required=E*max(q/.10,float(travel[outer].max())/.20)
        tests.append(dict(restraint=name,load=label,n_fixed=int(lock.sum()),drive_mm=q,
                          shoe_mm=near@y[:,1],equiv_mm=far@y[:,1],stroke_mm=work/FORCE,
                          outer_norm_mm=travel[outer].max(),outer_z_mm=np.abs(y[outer,2]).max(),
                          inward_margin_mm=.20-travel[outer].max(),max_mm=travel.max(),
                          max_at_mm=x[travel.argmax()].tolist(),modulus_MPa=required,
                          von_mises_MPa=vm.max(),peak_at_mm=root[vm.argmax()].tolist(),
                          vm99_MPa=quantile(vm,volume,.99),neck99_MPa=quantile(vm[neck],volume[neck],.99),
                          max_strain_component=abs(eps).max(),elastic_mJ=volume@energy,work_mJ=work,
                          unbalanced_N=res,unbalanced_Nmm=mom,energy_error=self_error))
    return tests,u


def label(key,h):
    return f"{key}-{round(h*1000):04d}"


def test(key,h):
    patch_N=solid.patch()
    revision=json.loads(FIT.read_text())
    asset=revision["files"][key]["step"]
    path=ROOT/asset["path"]
    assert hash_file(path)==asset["sha256"]
    x,tri,tet,cad=mesh(path,h)
    assert len(x)<60000
    print(key,h,len(x),len(tet),flush=True)
    matrices=solid.build(x,tet,E,NU)
    volume=matrices[1].sum()
    assert abs(volume/cad-1.)<.012
    values=fixture(x,tri)
    tests=[]
    results={}
    for name in SUPPORT:
        rows,u=profile(x,tet,matrices,name,values)
        tests.extend(rows)
        results[name]=u
    fields=dict(x=x,tri=tri,tet=tet,loads=values[0],support=values[1],**results)
    archive=OUT/(label(key,h)+".npz")
    if archive.exists():
        with np.load(archive) as src:
            for k,opt in fields.items():
                np.testing.assert_allclose(opt,src[k],rtol=1.e-8,atol=1.e-9)
    else:
        with archive.with_suffix(".tmp").open("wb") as f:
            np.savez_compressed(f,**fields)
        archive.with_suffix(".tmp").rename(archive)
    return dict(key=key,mm=h,case=label(key,h),n=len(x),elements=len(tet),solid_mm3=cad,
                mesh_mm3=volume,volume_error=volume/cad-1.,patch_N=patch_N,modulus_MPa=E,nu=NU,
                force_N=FORCE,tests=tests,geometry_sha256=digest(x,tri,tet),
                loading_sha256=digest(*values[:2]),archive_sha256=hash_file(archive),
                **values[-1],step_sha256=asset["sha256"],gmsh=gmsh.__version__,numpy=np.__version__,
                scipy=scipy.__version__,source={str(p.relative_to(ROOT)):hash_file(p) for p in
                         (HERE/"requirements.lock",Path(__file__),Path(solid.__file__),FIT)})


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("key",choices=KEYS)
    cli.add_argument("h",type=float,choices=PITCH)
    args=cli.parse_args()
    with Budget().reserve(280_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        start=perf_counter()
        record=test(args.key,args.h)
        out=OUT/(record["case"]+".json")
        value=json.dumps(record,indent=2,sort_keys=True,allow_nan=False)+"\n"
        if out.exists() and value!=out.read_text():
            atomic(out.with_suffix(".recheck.json"),value)
            raise SystemExit("Rebuild differs")
        if not out.exists():
            atomic(out,value)
        print(round(perf_counter()-start,2),"s,",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,"kiB")
        print([(r["restraint"],r["load"],round(r["drive_mm"],5),round(r["outer_norm_mm"],5))
               for r in record["tests"]])
