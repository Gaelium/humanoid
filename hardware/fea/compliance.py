"""F40l. Static flexibility of the tab-driven shoe at two resolutions."""
from pathlib import Path
import json

import numpy as np
from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from . import ordered,solid,bracket

OUT=ordered.OUT.parent/"shoe"
PUBLIC=Path(__file__).with_name("flex.json")


def loads(x,tri,fixture):
    _,_,rack,near,far,_=fixture
    a=solid.surface(x,tri,[(0,126.,134.)],1,5.)
    up=solid.distribution(x,a,(130.,25.))
    f=np.zeros((3,len(x),3))
    f[:,:,1]=np.stack([near-rack,far-near,up-near])
    np.testing.assert_allclose(f.sum(axis=1),0.,atol=1.e-8)
    np.testing.assert_allclose(np.cross(x,f).sum(axis=1),
                               [[-21.2,0.,30.35],[0.,0.,25.],[-25.,0.,0.]],atol=1.e-7)
    return f


def response(x,tet,matrices,fixture,vectors,key):
    k,v,g,d=matrices
    lock=fixture[1][bracket.SUPPORT.index(key)]
    f=bracket.FORCE*vectors
    y,reaction,info=ordered.solve(k,f,lock,tet)
    C=np.einsum("ijk,ljk->il",vectors,y)/bracket.FORCE
    skew=np.max(abs(C-C.T))
    assert skew<1.e-6
    C=(C+C.T)*.5
    assert np.linalg.eigvalsh(C).min()>0.
    residuals=[]
    for u,a,r in zip(y,f,reaction,strict=True):
        energy=solid.field(g,d,tet,u)[2]@v
        work=np.sum(a*u)
        nr=np.linalg.norm((a+r).sum(axis=0))
        nm=np.linalg.norm(np.cross(x,a+r).sum(axis=0))
        ne=abs(work-2.*energy)/work
        assert nr<1.e-6 and nm<1.e-4 and work>0. and ne<1.e-7
        residuals.append([nr,nm,ne])
    return y,dict(C_mm_N=C.tolist(),asymmetry_mm_N=skew,eigen_mm_N=np.linalg.eigvalsh(C).tolist(),
                  residuals=residuals,**info)


def run(h):
    name=bracket.label("tab",h)
    reference=ordered.OUT/(name+".json")
    raw=reference.with_suffix(".npz")
    meta=json.loads(reference.read_text())
    for fn,sha in meta["source"].items():
        assert hash_file(ROOT/fn)==sha
    assert meta["archive_sha256"]==hash_file(raw) and meta["mm"]==h
    with np.load(raw) as prior:
        x,tri,tet=prior["x"],prior["tri"],prior["tet"]
        assert bracket.digest(x,tri,tet)==meta["geometry_sha256"]
        print(name,len(x),flush=True)
        fixture=bracket.fixture(x,tri)
        assert bracket.digest(*fixture[:2])==meta["loading_sha256"]
        vectors=loads(x,tri,fixture)
        matrices=solid.build(x,tet,bracket.E,bracket.NU)
        out={}
        fields=dict(G=vectors)
        for key in bracket.SUPPORT:
            y,a=response(x,tet,matrices,fixture,vectors,key)
            old=prior[key]
            error=max(np.max(abs(old[1]+y[0])),np.max(abs(old[2]+y[0]+y[1])))
            assert error<1.e-6
            a["max_discrepancy_mm"]=error
            out[key]=a
            fields[key]=y
            print(key,round(error,12),np.round(np.asarray(a["C_mm_N"]).ravel()*1000.,5),flush=True)
    path=OUT/(name+".npz")
    if path.exists():
        with np.load(path) as a:
            for k,u in fields.items():
                np.testing.assert_allclose(a[k],u,atol=1.e-8,rtol=1.e-9)
    else:
        with path.with_suffix(".tmp").open("wb") as file:
            np.savez_compressed(file,**fields)
        path.with_suffix(".tmp").rename(path)
    result=dict(key=name,pitch_mm=h,reference_sha256=hash_file(reference),
                archive_sha256=hash_file(path),solver=out,
                source_sha256=hash_file(Path(__file__)),basis_sha256=bracket.digest(vectors))
    return result


def freeze(p,data):
    text=json.dumps(data,indent=2,sort_keys=True,allow_nan=False)+"\n"
    if p.exists() and p.read_text()!=text:
        atomic(OUT/(p.stem+".review.json"),text)
        raise FileExistsError(p.name)
    if not p.exists():
        atomic(p,text)


if __name__=="__main__":
    records=[]
    with Budget().reserve(180_000_000):
        OUT.mkdir(parents=True,exist_ok=True)
        for h in (.64,.58):
            p=OUT/(bracket.label("tab",h)+".json")
            if not p.exists():
                freeze(p,run(h))
            record=json.loads(p.read_text())
            assert record["source_sha256"]==hash_file(Path(__file__))
            assert record["archive_sha256"]==hash_file(p.with_suffix(".npz"))
            records.append(record)
        freeze(PUBLIC,records)
        print(hash_file(PUBLIC))
