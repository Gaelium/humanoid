"""F39w. Independent polyhedral inertia check in the base Python environment."""
import json
from pathlib import Path
import numpy as np
from robot.ledger import ROOT,hash_file

from . import stl_check

SOURCE=Path(__file__).with_name("pad64.json")
METHODS=("solid","wrap")


def triangles(path,base,mass):
    """Signed tetrahedra with local origin. Inputs and output in g and mm."""
    with path.open("rb") as f:
        f.seek(84)
        faces=np.fromfile(f,dtype=stl_check.FACET,count=-1)
    v=faces["vertices"].astype(float)
    a,b,c=v.transpose(1,0,2)
    volumes=np.einsum("ij,ij->i",a,np.cross(b,c))/6.
    total=volumes.sum()
    assert total>0.
    weights=mass*volumes/total
    sums=v.sum(axis=1)
    first=np.einsum("i,ij->j",weights,sums)*.25
    # The integral over a simplex of each squared barycentric coordinate
    # is twice the integral of each product of distinct coordinates.
    raw=(np.einsum("i,ij,ik->jk",weights,sums,sums)+np.einsum("i,imj,imk->jk",weights,v,v))*.05
    cov=raw-np.outer(first,first)/mass
    return mass,first/mass+np.array(base),np.eye(3)*np.trace(cov)-cov


def reconstruct(method,d):
    components=[]
    for key,part in d["files"].items():
        for record in (part["stl"],part["step"]):
            path=ROOT/record["path"]
            assert path.stat().st_size==record["bytes"] and hash_file(path)==record["sha256"]
        path=ROOT/part["stl"]["path"]
        assert all(part["check"][k]==v for k,v in stl_check.inspect(path).items())
        m=d["target"]["polymer_g" if key=="core" else "silicone_g"]
        components.append(triangles(path,part["base"],m))
    for z in (-11.,11.):
        y=7.5 if method=="wrap" else 8.
        components.append((2.,np.array([130.,y,z]),np.zeros((3,3))))
    center=sum(m*x for m,x,_ in components)/65.
    inertia=np.zeros((3,3))
    for m,r,j in components:
        h=r-center
        inertia+=j+m*((h@h)*np.eye(3)-np.outer(h,h))
    reference=d["bodies"]["tip0"]
    return dict(center_error_mm=float(np.linalg.norm(center-reference["mm"])),
                relative_tensor=float(np.linalg.norm(inertia-reference["g_mm2"])/
                                      np.linalg.norm(reference["g_mm2"])))


def check(local=False):
    data=json.loads(SOURCE.read_text())
    for path,digest in data["sha256"].items():
        assert hash_file(ROOT/path)==digest,path
    assert data["width_mm"]==64. and data["threshold_mm3"]==.001 and data["passed"]
    assert data["cadquery"]=="2.6.1" and set(data["concepts"])==set(METHODS)
    for name,d in data["concepts"].items():
        w=d["target"]
        assert 0.<w["fraction"]<1.
        np.testing.assert_allclose([w["core_cc"]*1.25*w["fraction"],w["skin_cc"]*1.18,w["hardware_g"]],
                                   [w["polymer_g"],w["silicone_g"],4.])
        assert abs(w["polymer_g"]+w["silicone_g"]-61.)<1.e-8
        b=d["bodies"]
        assert len(b["unknown"])==11
        flip=np.diag([1.,-1.,-1.])
        left,right=b["tip0"],b["tip1"]
        assert left["g"]==right["g"]==65.
        np.testing.assert_allclose(flip@left["mm"],right["mm"],atol=1.e-5)
        np.testing.assert_allclose(flip@left["g_mm2"]@flip,right["g_mm2"],atol=.001)
        for body in ("tip0","tip1","slide0","slide1","fixed"):
            j=np.array(b[body]["g_mm2"])
            np.testing.assert_allclose(j,j.T,atol=.00002)
            u=np.linalg.eigvalsh(j)
            assert u[0]>0 and u[0]+u[1]>u[2]
        assert [(r["half_gap_mm"],r["twist_rad"],r["float_mm"]) for r in d["poses"]]==[
            (0.,0.,0.),(18.,-.13,0.),(0.,.30,3.5),(54.,-.30,-3.5)]
        for r in d["poses"]:
            assert not r["overlap_mm3"] and r["pairs"]==820 and 0<r["intersection_calls"]<=820
            for i,s in enumerate((1,-1)):
                p=r["parts"][f"{i}_skin"]
                lo=np.asarray(p["bounds_mm"])
                np.testing.assert_allclose(lo[:,[0,2]],[[126.,-52.],[184.,52.]],atol=.0001)
                assert abs(lo[i,1]-r["float_mm"]-s*r["half_gap_mm"])<.0001
        for p in d["files"].values():
            z=p["check"]
            assert z["relative_error"]<.002 and z["bound_error_mm"]<.025
            assert p["stl"]["bytes"]==84+50*z["facets"]
        if local:
            error=reconstruct(name,d)
            assert error["center_error_mm"]<.01 and error["relative_tensor"]<.001,error
    return data


if __name__=="__main__":
    data=check(local=True)
    for k,d in data["concepts"].items():
        print(k,reconstruct(k,d))
